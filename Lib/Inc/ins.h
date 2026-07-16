/**
 * @file    ins.h
 * @brief   简易惯性导航系统 — 融合编码器里程计和六轴IMU (6轴模式)
 *
 * ── 坐标系 ──
 *
 *   "上电坐标系" (启动时小车位置为原点):
 *     原点:  上电时两轮连线中心点 (x=0, y=0)
 *     Yaw:   0° = 上电时车头朝向, 90° = 左转90°, 范围 [0°, 360°)
 *
 *   这是相对坐标系 — 没有绝对地理参考。
 *
 * ── 融合策略 (6轴IMU) ──
 *
 *   6 轴 IMU 没有磁力计, Yaw 是陀螺仪积分结果, 不提供绝对航向。
 *   因此不能使用互补滤波 (用陀螺仪修正陀螺仪没意义)。
 *
 *   核心思路: 陀螺仪提供高频角速度, 编码器提供校准参考。
 *
 *   1. 航向角 (Yaw):
 *      - 主力: 陀螺仪 gz 积分 → 响应快, 但会漂移
 *      - 校准: 编码器 dtheta → 静/低速时不漂移, 但高速时易打滑
 *      - 策略:
 *        a) 用编码器角速度在线估计陀螺仪零偏 (低通滤波)
 *        b) 补偿后的陀螺仪积分 → 融合航向
 *
 *   2. X/Y 位置:
 *      - 里程计增量投影: dx = ds × cos(yaw), dy = ds × sin(yaw)
 *
 *   3. 速度:
 *      - 线速度 = 编码器
 *      - 角速度 = 补偿后的陀螺仪 gz
 *
 * ── 陀螺仪零偏在线估计 ──
 *
 *   观测: 当编码器显示几乎静止 (|enc_w| < 阈值) 时,
 *         gyro_gz ≈ 零偏 (因为真角速度 ≈ 0)
 *
 *   估计: bias = lowpass(bias, gyro_gz, tau_bias)
 *         tau_bias ≈ 10s (时间常数, 收敛慢但稳定)
 *
 *   补偿: gz_compensated = gyro_gz − bias
 *
 * ── 使用流程 ──
 *
 *   INS_Init(&ins);
 *
 *   // 等几秒让零偏估计稳定...
 *
 *   // 每个 10ms:
 *   Odometry_Update(&odom, enc_left, enc_right);
 *   INS_Predict(&ins, &odom);
 *
 *   // IMU 数据到达时:
 *   INS_UpdateIMU(&ins, &imu_data);
 */

#ifndef __INS_H__
#define __INS_H__

#include "odometry.h"
#include "imu.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── 配置 ──────────────────────────────────────────────────────────────── */

/** 陀螺仪零偏估计时间常数 (秒), 越大收敛越慢但越平滑 */
#define INS_GYRO_BIAS_TAU     10.0f

/** 静止判定: 编码器角速度绝对值小于此值 (rad/s), 认为是静止 */
#define INS_STATIC_THRESHOLD   0.05f     /* ≈ 2.9 °/s */

/** 最大允许的零偏值 (rad/s), 防止异常数据导致零偏跑飞 */
#define INS_MAX_BIAS           0.05f     /* ≈ 2.9 °/s */

/** 陀螺仪低通滤波系数 (0~1, 越大越平滑但延迟越大) */
#define INS_GYRO_LPF_ALPHA     0.8f

/* ── 数据结构 ──────────────────────────────────────────────────────────── */

typedef struct {
    float x;            /**< X 坐标 (m)                     */
    float y;            /**< Y 坐标 (m)                     */
    float yaw;          /**< 航向角 (rad), 0=初始朝向       */
} INS_Pose;

typedef struct {
    /* ── 输出: 融合后的位姿 ── */
    INS_Pose pose;

    /* ── 输出: 速度 ── */
    float linear_vel;           /**< 线速度 (m/s)            */
    float angular_vel;          /**< 角速度 (rad/s, 陀螺仪)  */

    /* ── 陀螺仪零偏估计 ── */
    float gyro_bias_z;          /**< Z轴零偏估计 (rad/s)     */
    float gyro_filtered;        /**< 低通滤波后的gz (rad/s)  */
    float yaw_enc;              /**< 编码器累积航向 (rad)    */

    /* ── IMU 缓存 ── */
    float imu_gz_raw;           /**< IMU 原始 gz (°/s)      */
    float imu_gyro_x;           /**< IMU gx (°/s)            */
    float imu_gyro_y;           /**< IMU gy (°/s)            */
    float imu_accel_x;          /**< IMU ax (m/s²)           */
    float imu_accel_y;          /**< IMU ay (m/s²)           */
    float imu_accel_z;          /**< IMU az (m/s²)           */

    /* ── 统计 ── */
    uint32_t update_count;
    uint32_t imu_update_count;
} INS;

/* ── API ──────────────────────────────────────────────────────────────── */

void INS_Init(INS *ins);

/**
 * @brief 预测步骤 — 用里程计增量更新位置和航向
 *
 * 航线推演:
 *   1. yaw += odom->delta.dtheta                                   (航向更新)
 *   2. x += odom->delta.ds × cos(yaw), y += ds × sin(yaw)        (位置投影)
 *
 * @param ins   INS 句柄
 * @param odom  里程计句柄 (Odometry_Update 已调用过)
 *
 * 调用频率: 10ms
 */
void INS_Predict(INS *ins, const Odometry *odom);

/**
 * @brief IMU 数据更新 — 陀螺仪零偏估计 + 角速度更新
 *
 * 1. 低通滤波陀螺仪 gz
 * 2. 如果编码器显示静止, 用当前陀螺仪 gz 缓慢更新零偏估计
 * 3. 计算补偿后的角速度
 *
 * @param ins  INS 句柄
 * @param imu  IMU 数据
 *
 * 调用频率: IMU 数据到达时 (≈100Hz)
 */
void INS_UpdateIMU(INS *ins, const IMU_Data *imu);

const INS_Pose* INS_GetPose(const INS *ins);
float INS_GetYawDeg(const INS *ins);
float INS_GetLinearVel(const INS *ins);
float INS_GetAngularVel(const INS *ins);
float INS_GetGyroBias(const INS *ins);
void INS_Reset(INS *ins);

#ifdef __cplusplus
}
#endif

#endif /* __INS_H__ */

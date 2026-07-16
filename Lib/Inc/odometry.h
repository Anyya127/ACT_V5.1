/**
 * @file    odometry.h
 * @brief   编码器里程计 — 从双编码器脉冲推算轮速和运动增量
 *
 * 坐标系 (小车体坐标系 / body frame):
 *   - 原点: 两轮连线中心点
 *   - X_b: 小车前进方向
 *   - Y_b: 小车左侧方向
 *
 * 本模块只负责从编码器脉冲计算瞬时运动增量 (ds, dtheta)。
 * 全局位姿融合由 INS 模块负责。
 *
 * 运动学模型 (差速驱动):
 *   轮径: 48mm, 周长 = π×0.048 = 0.15080m
 *   轮距: 130mm (两轮间距)
 *   编码器: 13线×4倍频×20减速比 = 1040 脉冲/轮转
 *   每脉冲移动: 0.15080 / 1040 = 0.000145 m
 *
 *   线速度: v = (vR + vL) / 2
 *   角速度: ω = (vR − vL) / L
 */

#ifndef __ODOMETRY_H__
#define __ODOMETRY_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── 物理参数 ──────────────────────────────────────────────────────────── */

#define WHEEL_DIAMETER       0.048f              /**< 轮子直径 (m)              */
#define WHEEL_CIRCUMFERENCE  (WHEEL_DIAMETER * 3.14159265f)  /**< 周长 (m)   */
#define WHEEL_BASE           0.13f               /**< 轮距 (两轮间距, m)        */

#define ENC_LINES            13                  /**< 编码器物理线数             */
#define ENC_PPR              (ENC_LINES * 4)     /**< 4倍频脉冲/转              */
#define GEAR_RATIO           20.0f               /**< 减速比                    */
/** 每轮转的总脉冲数 */
#define ENC_PULSES_PER_WHEEL_REV  ((float)ENC_PPR * GEAR_RATIO)
/** 每个编码器脉冲对应的轮子移动距离 (m/pulse) */
#define ODOM_PULSE_DIST      (WHEEL_CIRCUMFERENCE / ENC_PULSES_PER_WHEEL_REV)

#define ODOM_UPDATE_PERIOD_MS  10               /**< 更新周期 (ms, 与TIM4一致)  */

/* ── 数据结构 ──────────────────────────────────────────────────────────── */

/**
 * @brief 运动增量 (一个采样周期的位移)
 *
 * ds:    中心点移动距离 (m), 正值=前进
 * dtheta: 航向角变化 (rad), 正值=左转(逆时针)
 */
typedef struct {
    float ds;           /**< 中心移动距离 (m)          */
    float dtheta;       /**< 航向变化 (rad)            */
} Odometry_Delta;

/**
 * @brief 轮速
 */
typedef struct {
    float linear_x;     /**< 线速度 (m/s)              */
    float angular_z;    /**< 角速度 (rad/s)            */
    float left_wheel;   /**< 左轮线速度 (m/s)          */
    float right_wheel;  /**< 右轮线速度 (m/s)          */
} Odometry_Velocity;

/**
 * @brief 里程计句柄
 */
typedef struct {
    Odometry_Delta    delta;              /**< 最近一次运动增量        */
    Odometry_Velocity velocity;           /**< 当前瞬时速度            */

    int32_t   last_left_count;            /**< 上次左轮累计脉冲        */
    int32_t   last_right_count;           /**< 上次右轮累计脉冲        */

    float     total_distance;             /**< 累计行驶距离 (m)        */
    uint32_t  update_count;               /**< 更新计数                */
} Odometry;

/* ── API ──────────────────────────────────────────────────────────────── */

void Odometry_Init(Odometry *odom);

/**
 * @brief 里程计更新 (每个控制周期 10ms 调用一次)
 * @param odom         里程计句柄
 * @param left_count   左轮编码器累计脉冲数
 * @param right_count  右轮编码器累计脉冲数
 *
 * 计算编码器脉冲增量 → 轮子移动距离 → 运动增量 + 瞬时速度。
 * 调用频率需与 ODOM_UPDATE_PERIOD_MS 一致。
 */
void Odometry_Update(Odometry *odom, int32_t left_count, int32_t right_count);

void Odometry_Reset(Odometry *odom);

const Odometry_Delta*   Odometry_GetDelta(const Odometry *odom);
const Odometry_Velocity* Odometry_GetVelocity(const Odometry *odom);
float Odometry_GetTotalDistance(const Odometry *odom);

#ifdef __cplusplus
}
#endif

#endif /* __ODOMETRY_H__ */

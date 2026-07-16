/**
 * @file    ins.c
 * @brief   简易惯性导航系统 实现 (6轴IMU模式)
 *
 * ── 核心问题 ──
 *
 *   6轴IMU没有磁力计, 其Yaw角是陀螺仪积分 → 不能用于绝对航向修正。
 *   陀螺仪有零偏 (bias), 积分会导致航向持续漂移。
 *
 *   编码器的 dtheta 没有漂移, 但存在轮子打滑、路面不平等误差,
 *   且10ms更新一次分辨率有限。
 *
 * ── 解决方案: 陀螺仪零偏在线估计 ──
 *
 *   观测方程:
 *     编码器静止 (|enc_w| < 阈值) →
 *       真角速度 ≈ 0
 *       陀螺仪读数 ≈ 零偏 + 噪声
 *
 *   估计 (一阶低通):
 *       bias += (gyro_z − bias) × dt / tau
 *
 *   tau = INS_GYRO_BIAS_TAU = 10s
 *     含义: 零偏估计的 63% 响应时间 ≈ 10s
 *     这样上电后约 30 秒收敛到真实零偏。
 *
 *   补偿:
 *       gz_compensated = gyro_raw − bias
 *
 * ── 航向更新 ──
 *
 *   主力: yaw += gz_compensated × dt  (INS_UpdateIMU 中, 高频率)
 *   辅助: yaw += odom->dtheta          (INS_Predict 中, 每10ms)
 *
 *   注意: 两者不能重复累加!
 *   策略: INS_UpdateIMU 只估计零偏 + 保存角速度,
 *         INS_Predict 统一使用补偿后的角速度做积分。
 *         这样编码器 dtheta 和陀螺仪 gz 互不冲突。
 *
 *   实际上:
 *     - INS_Predict 使用最新的 gz_compensated 做积分
 *     - 如果编码器稳定, 也可以在 INS_Predict 中混合两者
 */

#include "ins.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define DEG2RAD(d)  ((d) * (M_PI / 180.0f))
#define RAD2DEG(r)  ((r) * (180.0f / M_PI))

/* ── 内部辅助 ─────────────────────────────────────────────────────────── */

static inline float wrap_pi(float rad) {
    while (rad >  M_PI) rad -= 2.0f * M_PI;
    while (rad < -M_PI) rad += 2.0f * M_PI;
    return rad;
}

static inline float wrap_2pi(float rad) {
    while (rad <  0.0f)       rad += 2.0f * M_PI;
    while (rad >= 2.0f * M_PI) rad -= 2.0f * M_PI;
    return rad;
}

/* ── 初始化 ────────────────────────────────────────────────────────────── */

void INS_Init(INS *ins) {
    if (ins == NULL) return;
    memset(ins, 0, sizeof(INS));
}

/* ── 预测 (航位推算) ──────────────────────────────────────────────────── */

void INS_Predict(INS *ins, const Odometry *odom) {
    if (ins == NULL || odom == NULL) return;

    const Odometry_Delta *d = &odom->delta;

    /*
     * ── 策略选择: 陀螺仪为主, 编码器为辅 ──
     *
     * 陀螺仪高频响应好, 但零偏会漂。
     * 编码器不漂, 但 10ms 分辨率粗 (微小转动检测不到)。
     *
     * 方案: 两者同时积分, 编码器做锚点。
     *   1. yaw 主力: 陀螺仪积分 (每 10ms)
     *   2. yaw 锚点: yaw_enc += dtheta (纯编码器, 不漂)
     *   3. yaw 校正: 向 yaw_enc 缓慢拉回 (时间常数 ~2s)
     *
     * 这样:
     *   - 短期: 陀螺仪响应快 → 小角度转动也能检测
     *   - 长期: 编码器无漂移 → yaw 不会无限漂
     */

    float dt = ODOM_UPDATE_PERIOD_MS / 1000.0f;     /* 0.01s */

    /* 陀螺仪积分 (补偿后的 gz) */
    float gz_compensated = ins->gyro_filtered - ins->gyro_bias_z;
    float yaw_gyro = wrap_pi(ins->pose.yaw + gz_compensated * dt);

    /* 编码器积分 (纯里程计, 无漂移) */
    ins->yaw_enc = wrap_pi(ins->yaw_enc + d->dtheta);

    /*
     * 混合:
     *   yaw = gyro_yaw + 0.005 × (enc_yaw − gyro_yaw)
     *
     * 时间常数: τ = dt / 0.005 = 0.01 / 0.005 = 2s
     * 即 yaw 会在约 2s 内收敛到编码器的航向。
     * 编码器不漂 → yaw 不漂。
     */
    ins->pose.yaw = wrap_2pi(yaw_gyro + 0.005f * wrap_pi(ins->yaw_enc - yaw_gyro));

    ins->angular_vel = gz_compensated;

    /* 位置投影 */
    float cos_yaw = cosf(ins->pose.yaw);
    float sin_yaw = sinf(ins->pose.yaw);

    ins->pose.x    += d->ds * cos_yaw;
    ins->pose.y    += d->ds * sin_yaw;

    ins->linear_vel = odom->velocity.linear_x;
    ins->update_count++;
}

/* ── IMU 更新 (零偏估计 + 低通滤波) ────────────────────────────────────── */

void INS_UpdateIMU(INS *ins, const IMU_Data *imu) {
    if (ins == NULL || imu == NULL) return;

    /* 保存 IMU 原始数据 */
    ins->imu_gz_raw  = imu->gyro.gz;
    ins->imu_gyro_x  = imu->gyro.gx;
    ins->imu_gyro_y  = imu->gyro.gy;
    ins->imu_accel_x = imu->accel.ax;
    ins->imu_accel_y = imu->accel.ay;
    ins->imu_accel_z = imu->accel.az;

    float gz_rad = DEG2RAD(imu->gyro.gz);   /* 当前陀螺仪读数 (rad/s) */

    /*
     * ── 第1步: 低通滤波陀螺仪读数 ──
     *
     * 原始 gyro.gz 噪声较大 (±0.2°/s 左右),
     * 低通滤波后再用可以减少零偏估计的震荡。
     */
    if (ins->imu_update_count == 0) {
        /* 第一次直接初始化, 避免从 0 开始收敛 */
        ins->gyro_filtered = gz_rad;
    } else {
        ins->gyro_filtered = INS_GYRO_LPF_ALPHA * ins->gyro_filtered
                           + (1.0f - INS_GYRO_LPF_ALPHA) * gz_rad;
    }

    /*
     * ── 第2步: 零偏在线估计 ──
     *
     * 零偏估计的条件:
     *   - 编码器角速度很小 (小车静止或几乎不转)
     *   - 此时陀螺仪读数 ≈ 零偏
     *
     * 使用一阶低通滤波器平滑更新:
     *   bias += (measurement − bias) × dt / tau
     *
     * dt = 0.01s, tau = 10s → 每帧修正 0.1%
     * 需要约 30 秒收敛到稳定值。
     *
     * 注意: 这个估计假设静止时真角速度为 0。
     *       如果一直运动, 零偏不会更新 — 这是合理的,
     *       因为零偏在短时间内不会显著变化 (温漂很慢)。
     */

    /*
     * 静止判定: 用加速度变化量判断
     *
     * 静止时加速度测量值 ≈ 重力矢量 (大小 ≈ 9.8 m/s²),
     * 总加速度变化量很小。
     *
     * 计算 jerk (加加速度): |accel_magnitude − 9.81|
     */
    float accel_mag = sqrtf(imu->accel.ax*imu->accel.ax
                          + imu->accel.ay*imu->accel.ay
                          + imu->accel.az*imu->accel.az);
    float accel_diff = fabsf(accel_mag - 9.81f);

    /* 同时编码器角速度也要小 (双重确认) */
    float abs_enc_w = fabsf(ins->angular_vel);

    if (accel_diff < 0.3f && abs_enc_w < INS_STATIC_THRESHOLD) {
        /*
         * 小车近似静止 → 用当前陀螺仪读数更新零偏估计
         *
         * bias += (gyro − bias) × dt / tau
         *
         * tau = INS_GYRO_BIAS_TAU → 收敛速度
         */
        float dt  = 0.01f;
        float tau = INS_GYRO_BIAS_TAU;

        ins->gyro_bias_z += (ins->gyro_filtered - ins->gyro_bias_z) * dt / tau;

        /* 钳位保护: 零偏不应该太大 */
        if (ins->gyro_bias_z >  INS_MAX_BIAS) ins->gyro_bias_z =  INS_MAX_BIAS;
        if (ins->gyro_bias_z < -INS_MAX_BIAS) ins->gyro_bias_z = -INS_MAX_BIAS;
    }
    /* 如果小车在运动, 不更新零偏 — 保留上次估计值 */

    ins->imu_update_count++;
}

/* ── 查询 ──────────────────────────────────────────────────────────────── */

const INS_Pose* INS_GetPose(const INS *ins) {
    return (ins != NULL) ? &ins->pose : NULL;
}

float INS_GetYawDeg(const INS *ins) {
    if (ins == NULL) return 0.0f;
    return RAD2DEG(ins->pose.yaw);
}

float INS_GetLinearVel(const INS *ins) {
    return (ins != NULL) ? ins->linear_vel : 0.0f;
}

float INS_GetAngularVel(const INS *ins) {
    return (ins != NULL) ? ins->angular_vel : 0.0f;
}

float INS_GetGyroBias(const INS *ins) {
    return (ins != NULL) ? ins->gyro_bias_z : 0.0f;
}

void INS_Reset(INS *ins) {
    if (ins == NULL) return;
    INS_Init(ins);
}

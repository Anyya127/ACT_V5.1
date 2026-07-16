/**
 * @file    odometry.c
 * @brief   编码器里程计 实现 — 仅计算运动增量, 不维护全局位姿
 */

#include "odometry.h"
#include <math.h>
#include <string.h>

/* ── 初始化 ────────────────────────────────────────────────────────────── */

void Odometry_Init(Odometry *odom) {
    if (odom == NULL) return;
    memset(odom, 0, sizeof(Odometry));
}

/* ── 里程计更新 ────────────────────────────────────────────────────────── */

void Odometry_Update(Odometry *odom, int32_t left_count, int32_t right_count) {
    if (odom == NULL) return;

    /* ── 计算编码器脉冲增量 ── */
    int32_t delta_left  = left_count  - odom->last_left_count;
    int32_t delta_right = right_count - odom->last_right_count;

    odom->last_left_count  = left_count;
    odom->last_right_count = right_count;

    /* ── 脉冲增量 → 轮子移动距离 (m) ── */
    float dist_left  = (float)delta_left  * ODOM_PULSE_DIST;
    float dist_right = (float)delta_right * ODOM_PULSE_DIST;

    /* ── 差速运动学: 小车体坐标系下的增量 ──
     *
     *   ds      = (dist_right + dist_left) / 2      中心点移动距离
     *   dtheta  = (dist_right - dist_left) / L      航向变化 (左转为正)
     */
    odom->delta.ds     = (dist_right + dist_left) / 2.0f;
    odom->delta.dtheta = (dist_right - dist_left) / WHEEL_BASE;

    /* ── 瞬时速度 ── */
    float dt = (float)ODOM_UPDATE_PERIOD_MS / 1000.0f;   /* 0.01s */
    odom->velocity.linear_x    = odom->delta.ds     / dt;
    odom->velocity.angular_z   = odom->delta.dtheta / dt;
    odom->velocity.left_wheel  = dist_left  / dt;
    odom->velocity.right_wheel = dist_right / dt;

    /* ── 累计总里程 ── */
    odom->total_distance += fabsf(odom->delta.ds);
    odom->update_count++;
}

/* ── 查询 / 重置 ────────────────────────────────────────────────────────── */

void Odometry_Reset(Odometry *odom) {
    if (odom == NULL) return;
    Odometry_Init(odom);
}

const Odometry_Delta* Odometry_GetDelta(const Odometry *odom) {
    return (odom != NULL) ? &odom->delta : NULL;
}

const Odometry_Velocity* Odometry_GetVelocity(const Odometry *odom) {
    return (odom != NULL) ? &odom->velocity : NULL;
}

float Odometry_GetTotalDistance(const Odometry *odom) {
    return (odom != NULL) ? odom->total_distance : 0.0f;
}

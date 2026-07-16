/**
 * @file    chassis.h
 * @brief   底盘控制层：命令分发 + 运动规划 + PID 速度环
 *
 * 职责:
 *   1. 接收来自通信层的解析指令 (Protocol_Packet)
 *   2. 运动规划: MOVE_FORWARD / TURN 命令自动完成并反馈
 *   3. PID 速度环控制
 *   4. 安全机制: 通信看门狗、紧急停止
 */

#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#include "protocol.h"
#include "tb6612.h"
#include "encoder.h"
#include "pid.h"
#include "odometry.h"
#include "ins.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── 配置宏 ──────────────────────────────────────────────────────────── */

#define CHASSIS_COMM_TIMEOUT_MS  500     /**< 通信超时自动停车         */
#define CHASSIS_MAX_RPM          500     /**< 最大 RPM                 */
#define CHASSIS_DEADZONE_RPM     5       /**< 零速死区                 */

/* 运动规划默认参数 */
#define CHASSIS_DEFAULT_SPEED    100     /**< 默认移动速度 (RPM)       */
#define CHASSIS_TURN_SPEED       80      /**< 默认旋转速度 (RPM)       */
#define CHASSIS_MOVE_TIMEOUT_MS  30000   /**< 运动超时 (ms), 30s      */
#define CHASSIS_DIST_TOLERANCE   5.0f    /**< 距离容差 (mm)            */
#define CHASSIS_ANGLE_TOLERANCE  3.0f    /**< 角度容差 (度)            */

/* ── 运动规划状态 ────────────────────────────────────────────────────── */

typedef enum {
    MOVE_IDLE       = 0,  /**< 空闲, 无运动任务                    */
    MOVE_LINEAR     = 1,  /**< 直线运动中 (前进/后退)              */
    MOVE_TURNING    = 2,  /**< 原地旋转中                          */
} Move_State;

/* ── 底盘控制句柄 ────────────────────────────────────────────────────── */

typedef struct {
    /* ── 硬件句柄 ── */
    TB6612_HandleTypeDef   *htb;
    Encoder_HandleTypeDef  *enc_left;
    Encoder_HandleTypeDef  *enc_right;
    PID_Controller         *pid_left;
    PID_Controller         *pid_right;

    /* ── 外部传感器句柄 (里程计 + INS, 运动规划用) ── */
    const Odometry         *odom;          /**< 里程计 (只读)        */
    const INS              *ins;           /**< INS (只读)           */

    /* ── 目标状态 ── */
    int16_t  target_left_rpm;
    int16_t  target_right_rpm;

    /* ── 当前状态 (供查询用) ── */
    int16_t  current_left_rpm;
    int16_t  current_right_rpm;
    float    pid_out_left;
    float    pid_out_right;

    /* ── 运动规划 ── */
    Move_State  move_state;                /**< 当前运动状态        */
    Protocol_Cmd active_move_cmd;          /**< 当前运动指令码      */
    float    move_target;                  /**< 目标: 距离(mm)/角度(0.1°) */
    float    move_start_odom;              /**< 起始累计距离 (m)    */
    float    move_start_yaw;               /**< 起始航向 (度)       */
    uint32_t move_start_tick;              /**< 运动开始 tick       */
    uint32_t move_deadline;                /**< 运动超时 tick       */
    int16_t  move_speed;                   /**< 运动速度 (RPM)      */
    uint8_t  move_done_pending;            /**< 待发送完成通知      */

    /* ── 控制标志 ── */
    uint8_t  enabled;
    uint8_t  emergency_stopped;

    /* ── 看门狗 ── */
    uint32_t last_speed_cmd_tick;
    uint16_t comm_timeout_ms;
} Chassis_HandleTypeDef;

/* ── 回调 ────────────────────────────────────────────────────────────── */

typedef void (*Chassis_SendCallback)(const uint8_t *data, uint16_t length);

/* ── API ──────────────────────────────────────────────────────────────── */

void Chassis_Init(Chassis_HandleTypeDef *ch,
                  TB6612_HandleTypeDef *htb,
                  Encoder_HandleTypeDef *enc_l,
                  Encoder_HandleTypeDef *enc_r,
                  PID_Controller *pid_l,
                  PID_Controller *pid_r);

/** 绑定外部传感器句柄 (运动规划需要) */
void Chassis_BindSensors(Chassis_HandleTypeDef *ch,
                         const Odometry *odom,
                         const INS *ins);

void Chassis_Enable(Chassis_HandleTypeDef *ch);
void Chassis_Disable(Chassis_HandleTypeDef *ch);

void Chassis_ProcessCommand(Chassis_HandleTypeDef *ch,
                            const Protocol_Packet *packet,
                            Chassis_SendCallback send_cb);

/**
 * @brief PID 控制 + 运动规划更新 (每 10ms)
 *
 * 除 PID 速度环外, 还检查运动规划是否完成。
 * 如果运动完成, 自动停车并设置 move_done_pending 标志。
 */
void Chassis_ControlUpdate(Chassis_HandleTypeDef *ch);

/**
 * @brief 发送待发的完成通知 (在主循环中调用)
 *
 * 如果上一轮 Chassis_ControlUpdate 检测到运动完成,
 * 此函数通过 send_cb 发送 MOVE_DONE 帧。
 */
void Chassis_SendPendingNotification(Chassis_HandleTypeDef *ch,
                                     Chassis_SendCallback send_cb);

void Chassis_WatchdogCheck(Chassis_HandleTypeDef *ch, uint32_t current_tick);
void Chassis_EmergencyStop(Chassis_HandleTypeDef *ch);

#ifdef __cplusplus
}
#endif

#endif /* __CHASSIS_H__ */

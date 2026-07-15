/**
 * @file    chassis.h
 * @brief   底盘控制层：命令分发 + 底盘行为控制
 *
 * 职责:
 *   1. 接收来自通信层的解析指令 (Protocol_Packet)
 *   2. 执行底盘行为: 速度控制、紧急停止、PID参数调整等
 *   3. 管理运动安全: 超时停止、通信看门狗
 *   4. 生成应答帧并通过UART发送
 *
 * 使用流程:
 *   1. Chassis_Init() — 初始化底盘控制状态并关联硬件句柄
 *   2. Chassis_ProcessCommand() — 在主循环中处理解析后的指令
 *   3. Chassis_Update() — 在主循环每个周期调用 (检查看门狗等)
 *   4. Chassis_Enable() / Chassis_Disable() — 使能/失能底盘
 *
 * 安全机制:
 *   - 通信看门狗: 超过 COMM_TIMEOUT_MS 未收到速度指令 → 自动停车
 *   - 速度指令限幅: 防止异常RPM值
 */

#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#include "protocol.h"
#include "tb6612.h"
#include "encoder.h"
#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── 配置宏 ──────────────────────────────────────────────────────────── */

/** 通信超时 (ms): 超过此时间未收到速度指令则自动停车。0 = 禁用看门狗 */
#define CHASSIS_COMM_TIMEOUT_MS  500

/** 速度指令最大 RPM (绝对值) */
#define CHASSIS_MAX_RPM  500

/** 速度指令最小 RPM (绝对值，低于此值视为停止) */
#define CHASSIS_DEADZONE_RPM  5

/* ── 底盘控制句柄 ───────────────────────────────────────────────────── */

typedef struct {
    /* ── 硬件句柄 ── */
    TB6612_HandleTypeDef   *htb;               /**< 电机驱动句柄        */
    Encoder_HandleTypeDef  *enc_left;           /**< 左轮编码器句柄      */
    Encoder_HandleTypeDef  *enc_right;          /**< 右轮编码器句柄      */
    PID_Controller         *pid_left;           /**< 左轮PID控制器句柄   */
    PID_Controller         *pid_right;          /**< 右轮PID控制器句柄   */

    /* ── 目标状态 ── */
    int16_t  target_left_rpm;     /**< 左轮目标转速 (RPM)              */
    int16_t  target_right_rpm;    /**< 右轮目标转速 (RPM)              */

    /* ── 当前状态 (供查询用) ── */
    int16_t  current_left_rpm;    /**< 左轮当前转速 (RPM)              */
    int16_t  current_right_rpm;   /**< 右轮当前转速 (RPM)              */
    float    pid_out_left;        /**< PID左轮输出                     */
    float    pid_out_right;       /**< PID右轮输出                     */

    /* ── 控制标志 ── */
    uint8_t  enabled;             /**< 底盘使能标志: 1=使能, 0=失能   */
    uint8_t  emergency_stopped;   /**< 紧急停止标志: 1=已触发急停      */

    /* ── 看门狗 ── */
    uint32_t last_speed_cmd_tick; /**< 最后一次收到速度指令的tick       */
    uint16_t comm_timeout_ms;     /**< 通信超时 (ms), 0=禁用           */
} Chassis_HandleTypeDef;

/* ── 回调类型定义 ───────────────────────────────────────────────────── */

/**
 * @brief 发送应答帧的回调函数类型
 * @param data   要发送的数据指针
 * @param length 数据长度
 *
 * 用户需实现此回调，用于通过UART发送应答帧。
 * 典型实现: HAL_UART_Transmit_DMA(&huart2, data, length);
 */
typedef void (*Chassis_SendCallback)(const uint8_t *data, uint16_t length);

/* ── API ────────────────────────────────────────────────────────────── */

/**
 * @brief 初始化底盘控制句柄
 * @param ch       底盘控制句柄指针
 * @param htb      电机驱动句柄
 * @param enc_l    左轮编码器句柄
 * @param enc_r    右轮编码器句柄
 * @param pid_l    左轮PID控制器句柄
 * @param pid_r    右轮PID控制器句柄
 */
void Chassis_Init(Chassis_HandleTypeDef *ch,
                  TB6612_HandleTypeDef *htb,
                  Encoder_HandleTypeDef *enc_l,
                  Encoder_HandleTypeDef *enc_r,
                  PID_Controller *pid_l,
                  PID_Controller *pid_r);

/**
 * @brief 使能底盘控制 (允许电机运转)
 * @param ch 底盘控制句柄指针
 */
void Chassis_Enable(Chassis_HandleTypeDef *ch);

/**
 * @brief 失能底盘控制 (停止电机并冻结)
 * @param ch 底盘控制句柄指针
 */
void Chassis_Disable(Chassis_HandleTypeDef *ch);

/**
 * @brief 处理一条解析后的指令
 * @param ch       底盘控制句柄指针
 * @param packet   解析后的指令包
 * @param send_cb  发送回调函数 (用于发送ACK/NACK/STATUS)
 *
 * @note 此函数在主循环中调用。
 */
void Chassis_ProcessCommand(Chassis_HandleTypeDef *ch,
                            const Protocol_Packet *packet,
                            Chassis_SendCallback send_cb);

/**
 * @brief 执行一轮PID控制计算并更新电机
 * @param ch 底盘控制句柄指针
 *
 * @note 在PID定时周期中调用 (当前在 TIM4 中断中触发标志位，主循环执行)。
 */
void Chassis_ControlUpdate(Chassis_HandleTypeDef *ch);

/**
 * @brief 底盘看门狗检查 (在主循环中调用)
 * @param ch           底盘控制句柄指针
 * @param current_tick 当前系统tick (HAL_GetTick())
 *
 * @note 超时自动停车。
 */
void Chassis_WatchdogCheck(Chassis_HandleTypeDef *ch, uint32_t current_tick);

/**
 * @brief 紧急停止 (立即制动，需重新使能才能恢复)
 * @param ch 底盘控制句柄指针
 */
void Chassis_EmergencyStop(Chassis_HandleTypeDef *ch);

#ifdef __cplusplus
}
#endif

#endif /* __CHASSIS_H__ */

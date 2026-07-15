/**
 * @file    chassis.c
 * @brief   底盘控制层 实现
 */

#include "chassis.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════════════════════
 * 内部辅助
 * ═══════════════════════════════════════════════════════════════════════ */

/** 值限幅 */
#define CLAMP(x, lo, hi)  ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

/**
 * @brief 限幅 RPM 值到安全范围
 */
static inline int16_t clamp_rpm(int16_t rpm) {
    return (int16_t)CLAMP((int32_t)rpm, -CHASSIS_MAX_RPM, CHASSIS_MAX_RPM);
}

/**
 * @brief 判断 RPM 是否在死区内
 */
static inline int is_deadzone(int16_t rpm) {
    return (rpm >= -CHASSIS_DEADZONE_RPM) && (rpm <= CHASSIS_DEADZONE_RPM);
}

/**
 * @brief 发送响应帧 (通过回调)
 */
static void send_response(Chassis_SendCallback cb, const uint8_t *data, uint16_t len) {
    if (cb != NULL && data != NULL && len > 0) {
        cb(data, len);
    }
}

/* ═══════════════════════════════════════════════════════════════════════
 * 初始化和控制
 * ═══════════════════════════════════════════════════════════════════════ */

void Chassis_Init(Chassis_HandleTypeDef *ch,
                  TB6612_HandleTypeDef *htb,
                  Encoder_HandleTypeDef *enc_l,
                  Encoder_HandleTypeDef *enc_r,
                  PID_Controller *pid_l,
                  PID_Controller *pid_r) {
    if (ch == NULL) return;

    ch->htb       = htb;
    ch->enc_left  = enc_l;
    ch->enc_right = enc_r;
    ch->pid_left  = pid_l;
    ch->pid_right = pid_r;

    ch->target_left_rpm    = 0;
    ch->target_right_rpm   = 0;
    ch->current_left_rpm   = 0;
    ch->current_right_rpm  = 0;
    ch->pid_out_left       = 0.0f;
    ch->pid_out_right      = 0.0f;

    ch->enabled            = 0;
    ch->emergency_stopped  = 0;
    ch->last_speed_cmd_tick = 0;
    ch->comm_timeout_ms    = CHASSIS_COMM_TIMEOUT_MS;
}

void Chassis_Enable(Chassis_HandleTypeDef *ch) {
    if (ch == NULL) return;
    ch->enabled           = 1;
    ch->emergency_stopped = 0;
    ch->target_left_rpm   = 0;
    ch->target_right_rpm  = 0;
    ch->last_speed_cmd_tick = HAL_GetTick();

    /* 复位PID积分防止冷启动冲击 */
    PID_Reset(ch->pid_left);
    PID_Reset(ch->pid_right);
}

void Chassis_Disable(Chassis_HandleTypeDef *ch) {
    if (ch == NULL) return;
    ch->enabled = 0;

    /* 滑行停车 */
    if (ch->htb != NULL) {
        TB6612_SetMotorA(ch->htb, TB6612_DIR_STOP, 0.0f);
        TB6612_SetMotorB(ch->htb, TB6612_DIR_STOP, 0.0f);
    }

    ch->target_left_rpm  = 0;
    ch->target_right_rpm = 0;
}

/* ═══════════════════════════════════════════════════════════════════════
 * 指令处理
 * ═══════════════════════════════════════════════════════════════════════ */

void Chassis_ProcessCommand(Chassis_HandleTypeDef *ch,
                            const Protocol_Packet *packet,
                            Chassis_SendCallback send_cb) {
    if (ch == NULL || packet == NULL) return;

    uint8_t resp_buf[PROTOCOL_RESPONSE_MAX_LEN];
    uint16_t resp_len;

    switch (packet->cmd) {

    /* ── 速度控制 ── */
    case CMD_SPEED_CTRL: {
        if (!ch->enabled || ch->emergency_stopped) {
            /* 底盘未使能或处于急停状态，发送NACK */
            resp_len = Protocol_EncodeNack(CMD_SPEED_CTRL, ERR_INTERNAL,
                                           resp_buf, sizeof(resp_buf));
            send_response(send_cb, resp_buf, resp_len);
            break;
        }

        /* 限幅并保存目标速度 */
        int16_t left  = clamp_rpm(packet->data.speed.left_rpm);
        int16_t right = clamp_rpm(packet->data.speed.right_rpm);

        ch->target_left_rpm  = left;
        ch->target_right_rpm = right;
        ch->last_speed_cmd_tick = HAL_GetTick();

        /* 设置PID目标值: 速度目标(RPM) → PID输入 */
        /* PID 跟踪速度环: target = 目标RPM, measurement = 实际RPM */
        PID_SetTarget(ch->pid_left,  (float)left);
        PID_SetTarget(ch->pid_right, (float)right);

        /* 如果两个目标都在死区，直接停转 (PID不接管零速附近振荡) */
        if (is_deadzone(left) && is_deadzone(right)) {
            TB6612_SetMotorA(ch->htb, TB6612_DIR_STOP, 0.0f);
            TB6612_SetMotorB(ch->htb, TB6612_DIR_STOP, 0.0f);
            PID_Reset(ch->pid_left);
            PID_Reset(ch->pid_right);
        }

        /* ACK */
        resp_len = Protocol_EncodeAck(CMD_SPEED_CTRL, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 紧急停止 ── */
    case CMD_EMERGENCY_STOP: {
        Chassis_EmergencyStop(ch);
        resp_len = Protocol_EncodeAck(CMD_EMERGENCY_STOP, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 恢复使能 (从急停状态恢复) ── */
    case CMD_RECOVER: {
        Chassis_Enable(ch);
        resp_len = Protocol_EncodeAck(CMD_RECOVER, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 设置 PID Kp ── */
    case CMD_SET_KP: {
        PID_SetGains(ch->pid_left,
                     packet->data.pid_gain.left,
                     ch->pid_left->Ki,
                     ch->pid_left->Kd);
        PID_SetGains(ch->pid_right,
                     packet->data.pid_gain.right,
                     ch->pid_right->Ki,
                     ch->pid_right->Kd);
        resp_len = Protocol_EncodeAck(CMD_SET_KP, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 设置 PID Ki ── */
    case CMD_SET_KI: {
        PID_SetGains(ch->pid_left,
                     ch->pid_left->Kp,
                     packet->data.pid_gain.left,
                     ch->pid_left->Kd);
        PID_SetGains(ch->pid_right,
                     ch->pid_right->Kp,
                     packet->data.pid_gain.right,
                     ch->pid_right->Kd);
        resp_len = Protocol_EncodeAck(CMD_SET_KI, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 设置 PID Kd ── */
    case CMD_SET_KD: {
        PID_SetGains(ch->pid_left,
                     ch->pid_left->Kp,
                     ch->pid_left->Ki,
                     packet->data.pid_gain.left);
        PID_SetGains(ch->pid_right,
                     ch->pid_right->Kp,
                     ch->pid_right->Ki,
                     packet->data.pid_gain.right);
        resp_len = Protocol_EncodeAck(CMD_SET_KD, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 查询状态 ── */
    case CMD_QUERY_STATUS: {
        resp_len = Protocol_EncodeStatus(ch->current_left_rpm,
                                         ch->current_right_rpm,
                                         ch->pid_out_left,
                                         ch->pid_out_right,
                                         resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 复位编码器 ── */
    case CMD_RESET_ENCODER: {
        Encoder_Reset(ch->enc_left);
        Encoder_Reset(ch->enc_right);
        PID_Reset(ch->pid_left);
        PID_Reset(ch->pid_right);
        ch->target_left_rpm  = 0;
        ch->target_right_rpm = 0;
        resp_len = Protocol_EncodeAck(CMD_RESET_ENCODER, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 未知指令 ── */
    default: {
        resp_len = Protocol_EncodeNack(packet->cmd, ERR_UNKNOWN_CMD,
                                       resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }
    }
}

/* ═══════════════════════════════════════════════════════════════════════
 * PID控制更新 (定时调用)
 * ═══════════════════════════════════════════════════════════════════════ */

void Chassis_ControlUpdate(Chassis_HandleTypeDef *ch) {
    if (ch == NULL || !ch->enabled || ch->emergency_stopped) return;

    /* 读取实际速度 */
    ch->current_left_rpm  = Encoder_GetSpeedRPM(ch->enc_left);
    ch->current_right_rpm = Encoder_GetSpeedRPM(ch->enc_right);

    /*
     * 死区判断: 目标在死区内 → 停止输出，避免零速振荡
     * 此外，防止积分在零速附近累积
     */
    if (is_deadzone(ch->target_left_rpm) && is_deadzone(ch->target_right_rpm)) {
        TB6612_SetMotorA(ch->htb, TB6612_DIR_STOP, 0.0f);
        TB6612_SetMotorB(ch->htb, TB6612_DIR_STOP, 0.0f);
        ch->pid_out_left  = 0.0f;
        ch->pid_out_right = 0.0f;
        return;
    }

    /* PID 计算 */
    float out_l = PID_Calculate(ch->pid_left,  (float)ch->current_left_rpm);
    float out_r = PID_Calculate(ch->pid_right, (float)ch->current_right_rpm);

    /* 限幅到 [-100, 100] (PWM占空比) */
    out_l = CLAMP(out_l, -100.0f, 100.0f);
    out_r = CLAMP(out_r, -100.0f, 100.0f);

    ch->pid_out_left  = out_l;
    ch->pid_out_right = out_r;

    /* 驱动电机 */
    TB6612_DriveMotorA(ch->htb, out_l);
    TB6612_DriveMotorB(ch->htb, out_r);
}

/* ═══════════════════════════════════════════════════════════════════════
 * 通信看门狗
 * ═══════════════════════════════════════════════════════════════════════ */

void Chassis_WatchdogCheck(Chassis_HandleTypeDef *ch, uint32_t current_tick) {
    if (ch == NULL || !ch->enabled || ch->emergency_stopped) return;
    if (ch->comm_timeout_ms == 0) return;  /* 看门狗禁用 */

    uint32_t elapsed = current_tick - ch->last_speed_cmd_tick;

    if (elapsed >= ch->comm_timeout_ms) {
        /* 超时 → 自动停车 */
        ch->target_left_rpm  = 0;
        ch->target_right_rpm = 0;

        PID_SetTarget(ch->pid_left,  0.0f);
        PID_SetTarget(ch->pid_right, 0.0f);
        PID_Reset(ch->pid_left);
        PID_Reset(ch->pid_right);

        TB6612_SetMotorA(ch->htb, TB6612_DIR_STOP, 0.0f);
        TB6612_SetMotorB(ch->htb, TB6612_DIR_STOP, 0.0f);
    }
}

/* ═══════════════════════════════════════════════════════════════════════
 * 紧急停止
 * ═══════════════════════════════════════════════════════════════════════ */

void Chassis_EmergencyStop(Chassis_HandleTypeDef *ch) {
    if (ch == NULL) return;

    ch->emergency_stopped = 1;
    ch->target_left_rpm   = 0;
    ch->target_right_rpm  = 0;

    /* 立即制动 */
    if (ch->htb != NULL) {
        TB6612_BrakeAll(ch->htb);
    }

    /* 复位PID */
    PID_Reset(ch->pid_left);
    PID_Reset(ch->pid_right);
}

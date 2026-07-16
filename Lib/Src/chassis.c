/**
 * @file    chassis.c
 * @brief   底盘控制层 实现 — 含运动规划器
 */

#include "chassis.h"
#include "ins.h"
#include <math.h>
#include <stdlib.h>

#define CLAMP(x, lo, hi)  ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

/* ═══════════════════════════════════════════════════════════════════════
 * 内部辅助
 * ═══════════════════════════════════════════════════════════════════════ */

static inline int16_t clamp_rpm(int16_t rpm) {
    return (int16_t)CLAMP((int32_t)rpm, -CHASSIS_MAX_RPM, CHASSIS_MAX_RPM);
}

static inline int is_deadzone(int16_t rpm) {
    return (rpm >= -CHASSIS_DEADZONE_RPM) && (rpm <= CHASSIS_DEADZONE_RPM);
}

static void send_response(Chassis_SendCallback cb, const uint8_t *data, uint16_t len) {
    if (cb != NULL && data != NULL && len > 0) cb(data, len);
}

/* ═══════════════════════════════════════════════════════════════════════
 * 运动规划: 内部
 * ═══════════════════════════════════════════════════════════════════════ */

/**
 * @brief 启动直线运动
 */
static void move_linear_start(Chassis_HandleTypeDef *ch, int16_t distance_mm, int16_t speed) {
    if (ch == NULL || ch->odom == NULL) return;

    ch->move_state       = MOVE_LINEAR;
    ch->active_move_cmd  = CMD_MOVE_FORWARD;
    ch->move_target      = (float)distance_mm;
    ch->move_start_odom  = ch->odom->total_distance;
    ch->move_start_tick  = HAL_GetTick();
    ch->move_deadline    = ch->move_start_tick + CHASSIS_MOVE_TIMEOUT_MS;
    ch->move_done_pending = 0;

    /* 确定方向和速度: 正值=前进, 负值=后退 */
    int16_t rpm;
    if (speed != 0) {
        rpm = clamp_rpm(speed);
    } else {
        rpm = CHASSIS_DEFAULT_SPEED;
    }

    if (distance_mm < 0) {
        rpm = -rpm;  /* 后退 */
    }

    ch->move_speed        = rpm;
    ch->target_left_rpm   = rpm;
    ch->target_right_rpm  = rpm;

    PID_SetTarget(ch->pid_left,  (float)rpm);
    PID_SetTarget(ch->pid_right, (float)rpm);
    ch->last_speed_cmd_tick = HAL_GetTick();
}

/**
 * @brief 启动原地旋转
 */
static void move_turn_start(Chassis_HandleTypeDef *ch, int16_t angle_decideg, int16_t speed) {
    if (ch == NULL || ch->ins == NULL) return;

    ch->move_state       = MOVE_TURNING;
    ch->active_move_cmd  = CMD_TURN;
    ch->move_target      = (float)angle_decideg / 10.0f;  /* 0.1° → ° */
    ch->move_start_yaw   = INS_GetYawDeg(ch->ins);
    ch->move_start_tick  = HAL_GetTick();
    ch->move_deadline    = ch->move_start_tick + CHASSIS_MOVE_TIMEOUT_MS;
    ch->move_done_pending = 0;

    /* 确定旋转方向: 正值=左转(CCW), 负值=右转(CW) */
    int16_t rpm;
    if (speed != 0) {
        rpm = clamp_rpm((int16_t)(abs(speed)));
    } else {
        rpm = CHASSIS_TURN_SPEED;
    }

    if (angle_decideg > 0) {
        /* 左转: 左轮后退, 右轮前进 */
        ch->move_speed        = rpm;
        ch->target_left_rpm   = -rpm;
        ch->target_right_rpm  =  rpm;
    } else {
        /* 右转: 左轮前进, 右轮后退 */
        ch->move_speed        = rpm;
        ch->target_left_rpm   =  rpm;
        ch->target_right_rpm  = -rpm;
    }

    PID_SetTarget(ch->pid_left,  (float)ch->target_left_rpm);
    PID_SetTarget(ch->pid_right, (float)ch->target_right_rpm);
    ch->last_speed_cmd_tick = HAL_GetTick();
}

/**
 * @brief 中止当前运动 (不发送完成通知)
 */
static void move_abort(Chassis_HandleTypeDef *ch) {
    ch->move_state        = MOVE_IDLE;
    ch->target_left_rpm   = 0;
    ch->target_right_rpm  = 0;
    ch->move_done_pending = 0;

    PID_SetTarget(ch->pid_left,  0.0f);
    PID_SetTarget(ch->pid_right, 0.0f);
    PID_Reset(ch->pid_left);
    PID_Reset(ch->pid_right);

    TB6612_SetMotorA(ch->htb, TB6612_DIR_STOP, 0.0f);
    TB6612_SetMotorB(ch->htb, TB6612_DIR_STOP, 0.0f);
}

/**
 * @brief 检查运动是否完成 (在 Chassis_ControlUpdate 中调用)
 *
 * @return 1=运动完成, 0=继续运动, -1=超时
 */
static int move_check_complete(Chassis_HandleTypeDef *ch) {
    if (ch == NULL) return 0;

    uint32_t now = HAL_GetTick();

    switch (ch->move_state) {

    case MOVE_LINEAR: {
        if (ch->odom == NULL) return 0;

        /* 计算已行驶的距离 (m) */
        float traveled_m = ch->odom->total_distance - ch->move_start_odom;
        float target_m   = fabsf(ch->move_target) / 1000.0f;  /* mm → m */

        if (fabsf(traveled_m) >= target_m - CHASSIS_DIST_TOLERANCE / 1000.0f) {
            return 1;  /* 到达目标距离 */
        }

        if (now >= ch->move_deadline) {
            return -1;  /* 超时 */
        }
        return 0;
    }

    case MOVE_TURNING: {
        if (ch->ins == NULL) return 0;

        /* 计算已旋转的角度 */
        float current_yaw = INS_GetYawDeg(ch->ins);
        float delta = current_yaw - ch->move_start_yaw;

        /* 处理 0°/360° 回绕 */
        if (delta >  180.0f) delta -= 360.0f;
        if (delta < -180.0f) delta += 360.0f;

        float target_deg = ch->move_target;

        if (target_deg > 0) {
            /* 左转, delta 应为正 */
            if (delta >= target_deg - CHASSIS_ANGLE_TOLERANCE) return 1;
        } else {
            /* 右转, delta 应为负 */
            if (delta <= target_deg + CHASSIS_ANGLE_TOLERANCE) return 1;
        }

        if (now >= ch->move_deadline) {
            return -1;  /* 超时 */
        }
        return 0;
    }

    default:
        return 0;
    }
}

/* ═══════════════════════════════════════════════════════════════════════
 * 初始化
 * ═══════════════════════════════════════════════════════════════════════ */

void Chassis_Init(Chassis_HandleTypeDef *ch,
                  TB6612_HandleTypeDef *htb,
                  Encoder_HandleTypeDef *enc_l,
                  Encoder_HandleTypeDef *enc_r,
                  PID_Controller *pid_l,
                  PID_Controller *pid_r) {
    if (ch == NULL) return;

    ch->htb        = htb;
    ch->enc_left   = enc_l;
    ch->enc_right  = enc_r;
    ch->pid_left   = pid_l;
    ch->pid_right  = pid_r;
    ch->odom       = NULL;
    ch->ins        = NULL;

    ch->target_left_rpm     = 0;
    ch->target_right_rpm    = 0;
    ch->current_left_rpm    = 0;
    ch->current_right_rpm   = 0;
    ch->pid_out_left        = 0.0f;
    ch->pid_out_right       = 0.0f;

    ch->move_state          = MOVE_IDLE;
    ch->move_done_pending   = 0;

    ch->enabled             = 0;
    ch->emergency_stopped   = 0;
    ch->last_speed_cmd_tick = 0;
    ch->comm_timeout_ms     = CHASSIS_COMM_TIMEOUT_MS;
}

void Chassis_BindSensors(Chassis_HandleTypeDef *ch,
                         const Odometry *odom,
                         const INS *ins) {
    if (ch == NULL) return;
    ch->odom = odom;
    ch->ins  = ins;
}

void Chassis_Enable(Chassis_HandleTypeDef *ch) {
    if (ch == NULL) return;
    ch->enabled            = 1;
    ch->emergency_stopped  = 0;
    ch->move_state         = MOVE_IDLE;
    ch->target_left_rpm    = 0;
    ch->target_right_rpm   = 0;
    ch->last_speed_cmd_tick = HAL_GetTick();
    PID_Reset(ch->pid_left);
    PID_Reset(ch->pid_right);
}

void Chassis_Disable(Chassis_HandleTypeDef *ch) {
    if (ch == NULL) return;
    ch->enabled = 0;
    move_abort(ch);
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
            resp_len = Protocol_EncodeNack(CMD_SPEED_CTRL, ERR_INTERNAL,
                                           resp_buf, sizeof(resp_buf));
            send_response(send_cb, resp_buf, resp_len);
            break;
        }

        /* 速度控制会覆盖当前运动规划 */
        ch->move_state = MOVE_IDLE;

        int16_t left  = clamp_rpm(packet->data.speed.left_rpm);
        int16_t right = clamp_rpm(packet->data.speed.right_rpm);

        ch->target_left_rpm  = left;
        ch->target_right_rpm = right;
        ch->last_speed_cmd_tick = HAL_GetTick();

        PID_SetTarget(ch->pid_left,  (float)left);
        PID_SetTarget(ch->pid_right, (float)right);

        if (is_deadzone(left) && is_deadzone(right)) {
            TB6612_SetMotorA(ch->htb, TB6612_DIR_STOP, 0.0f);
            TB6612_SetMotorB(ch->htb, TB6612_DIR_STOP, 0.0f);
            PID_Reset(ch->pid_left);
            PID_Reset(ch->pid_right);
        }

        resp_len = Protocol_EncodeAck(CMD_SPEED_CTRL, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 直线移动: 前进/后退指定距离 ── */
    case CMD_MOVE_FORWARD: {
        if (!ch->enabled || ch->emergency_stopped) {
            resp_len = Protocol_EncodeNack(CMD_MOVE_FORWARD, ERR_INTERNAL,
                                           resp_buf, sizeof(resp_buf));
            send_response(send_cb, resp_buf, resp_len);
            break;
        }
        if (ch->odom == NULL) {
            resp_len = Protocol_EncodeNack(CMD_MOVE_FORWARD, ERR_INTERNAL,
                                           resp_buf, sizeof(resp_buf));
            send_response(send_cb, resp_buf, resp_len);
            break;
        }

        int16_t dist  = packet->data.move_forward.distance_mm;
        int16_t speed = packet->data.move_forward.speed_rpm;

        move_linear_start(ch, dist, speed);
        resp_len = Protocol_EncodeAck(CMD_MOVE_FORWARD, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 原地旋转 ── */
    case CMD_TURN: {
        if (!ch->enabled || ch->emergency_stopped) {
            resp_len = Protocol_EncodeNack(CMD_TURN, ERR_INTERNAL,
                                           resp_buf, sizeof(resp_buf));
            send_response(send_cb, resp_buf, resp_len);
            break;
        }
        if (ch->ins == NULL) {
            resp_len = Protocol_EncodeNack(CMD_TURN, ERR_INTERNAL,
                                           resp_buf, sizeof(resp_buf));
            send_response(send_cb, resp_buf, resp_len);
            break;
        }

        int16_t angle = packet->data.turn.angle_decideg;
        int16_t speed = packet->data.turn.speed_rpm;

        move_turn_start(ch, angle, speed);
        resp_len = Protocol_EncodeAck(CMD_TURN, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 中止当前运动 ── */
    case CMD_MOVE_STOP: {
        ch->move_done_pending = 0;  /* 不发完成通知 */
        Protocol_Cmd old_cmd = ch->active_move_cmd;
        move_abort(ch);

        /* 发送 MOVE_DONE (stopped) */
        resp_len = Protocol_EncodeMoveDone(old_cmd, MOVE_STOPPED,
                                           resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 紧急停止 ── */
    case CMD_EMERGENCY_STOP: {
        if (ch->move_state != MOVE_IDLE) {
            ch->move_done_pending = 0;  /* 不发自动完成通知 */
        }
        Chassis_EmergencyStop(ch);

        /* 如果正在运动中, 发送 MOVE_DONE (emergency) */
        if (ch->active_move_cmd != 0) {
            Protocol_Cmd old_cmd = ch->active_move_cmd;
            resp_len = Protocol_EncodeMoveDone(old_cmd, MOVE_EMERGENCY,
                                               resp_buf, sizeof(resp_buf));
            send_response(send_cb, resp_buf, resp_len);
        }

        resp_len = Protocol_EncodeAck(CMD_EMERGENCY_STOP, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── 恢复使能 ── */
    case CMD_RECOVER: {
        Chassis_Enable(ch);
        resp_len = Protocol_EncodeAck(CMD_RECOVER, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    /* ── PID 参数设置 ── */
    case CMD_SET_KP: {
        PID_SetGains(ch->pid_left,
                     packet->data.pid_gain.left,
                     ch->pid_left->Ki, ch->pid_left->Kd);
        PID_SetGains(ch->pid_right,
                     packet->data.pid_gain.right,
                     ch->pid_right->Ki, ch->pid_right->Kd);
        resp_len = Protocol_EncodeAck(CMD_SET_KP, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    case CMD_SET_KI: {
        PID_SetGains(ch->pid_left,
                     ch->pid_left->Kp,
                     packet->data.pid_gain.left, ch->pid_left->Kd);
        PID_SetGains(ch->pid_right,
                     ch->pid_right->Kp,
                     packet->data.pid_gain.right, ch->pid_right->Kd);
        resp_len = Protocol_EncodeAck(CMD_SET_KI, resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }

    case CMD_SET_KD: {
        PID_SetGains(ch->pid_left,
                     ch->pid_left->Kp, ch->pid_left->Ki,
                     packet->data.pid_gain.left);
        PID_SetGains(ch->pid_right,
                     ch->pid_right->Kp, ch->pid_right->Ki,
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
        move_abort(ch);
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

    default: {
        resp_len = Protocol_EncodeNack(packet->cmd, ERR_UNKNOWN_CMD,
                                       resp_buf, sizeof(resp_buf));
        send_response(send_cb, resp_buf, resp_len);
        break;
    }
    }
}

/* ═══════════════════════════════════════════════════════════════════════
 * PID 控制 + 运动规划更新
 * ═══════════════════════════════════════════════════════════════════════ */

void Chassis_ControlUpdate(Chassis_HandleTypeDef *ch) {
    if (ch == NULL || !ch->enabled || ch->emergency_stopped) return;

    /* 读取实际速度 */
    ch->current_left_rpm  = Encoder_GetSpeedRPM(ch->enc_left);
    ch->current_right_rpm = Encoder_GetSpeedRPM(ch->enc_right);

    /* ── 运动规划检查 ── */
    if (ch->move_state != MOVE_IDLE) {
        int result = move_check_complete(ch);

        if (result != 0) {
            /* 运动结束 (完成或超时) */
            Protocol_Cmd old_cmd = ch->active_move_cmd;

            /* 停车 */
            ch->move_state        = MOVE_IDLE;
            ch->target_left_rpm   = 0;
            ch->target_right_rpm  = 0;
            PID_SetTarget(ch->pid_left,  0.0f);
            PID_SetTarget(ch->pid_right, 0.0f);
            PID_Reset(ch->pid_left);
            PID_Reset(ch->pid_right);
            TB6612_SetMotorA(ch->htb, TB6612_DIR_STOP, 0.0f);
            TB6612_SetMotorB(ch->htb, TB6612_DIR_STOP, 0.0f);
            ch->pid_out_left  = 0.0f;
            ch->pid_out_right = 0.0f;

            /* 标记待发通知 */
            if (result == 1) {
                ch->move_done_pending = 1;    /* MOVE_OK */
                ch->active_move_cmd   = old_cmd;
            }
            /* 超时: 也发通知 */
            if (result == -1) {
                ch->move_done_pending = 2;    /* MOVE_TIMEOUT */
                ch->active_move_cmd   = old_cmd;
            }

            return;
        }
    }

    /* ── 死区判断 ── */
    if (is_deadzone(ch->target_left_rpm) && is_deadzone(ch->target_right_rpm)) {
        TB6612_SetMotorA(ch->htb, TB6612_DIR_STOP, 0.0f);
        TB6612_SetMotorB(ch->htb, TB6612_DIR_STOP, 0.0f);
        ch->pid_out_left  = 0.0f;
        ch->pid_out_right = 0.0f;
        return;
    }

    /* ── PID 速度环 ── */
    float out_l = PID_Calculate(ch->pid_left,  (float)ch->current_left_rpm);
    float out_r = PID_Calculate(ch->pid_right, (float)ch->current_right_rpm);

    out_l = CLAMP(out_l, -100.0f, 100.0f);
    out_r = CLAMP(out_r, -100.0f, 100.0f);

    ch->pid_out_left  = out_l;
    ch->pid_out_right = out_r;

    TB6612_DriveMotorA(ch->htb, out_l);
    TB6612_DriveMotorB(ch->htb, out_r);
}

/* ═══════════════════════════════════════════════════════════════════════
 * 完成通知
 * ═══════════════════════════════════════════════════════════════════════ */

void Chassis_SendPendingNotification(Chassis_HandleTypeDef *ch,
                                     Chassis_SendCallback send_cb) {
    if (ch == NULL || send_cb == NULL) return;
    if (ch->move_done_pending == 0) return;

    uint8_t resp_buf[PROTOCOL_RESPONSE_MAX_LEN];

    Move_Status status;
    if (ch->move_done_pending == 1) {
        status = MOVE_OK;
    } else {
        status = MOVE_TIMEOUT;
    }

    uint16_t len = Protocol_EncodeMoveDone(ch->active_move_cmd, status,
                                           resp_buf, sizeof(resp_buf));
    send_response(send_cb, resp_buf, len);

    ch->move_done_pending = 0;
    ch->active_move_cmd   = 0;
}

/* ═══════════════════════════════════════════════════════════════════════
 * 看门狗 / 急停
 * ═══════════════════════════════════════════════════════════════════════ */

void Chassis_WatchdogCheck(Chassis_HandleTypeDef *ch, uint32_t current_tick) {
    if (ch == NULL || !ch->enabled || ch->emergency_stopped) return;
    if (ch->comm_timeout_ms == 0) return;

    uint32_t elapsed = current_tick - ch->last_speed_cmd_tick;

    if (elapsed >= ch->comm_timeout_ms) {
        ch->move_state         = MOVE_IDLE;
        ch->target_left_rpm    = 0;
        ch->target_right_rpm   = 0;
        PID_SetTarget(ch->pid_left,  0.0f);
        PID_SetTarget(ch->pid_right, 0.0f);
        PID_Reset(ch->pid_left);
        PID_Reset(ch->pid_right);
        TB6612_SetMotorA(ch->htb, TB6612_DIR_STOP, 0.0f);
        TB6612_SetMotorB(ch->htb, TB6612_DIR_STOP, 0.0f);
    }
}

void Chassis_EmergencyStop(Chassis_HandleTypeDef *ch) {
    if (ch == NULL) return;

    ch->emergency_stopped = 1;
    ch->move_state        = MOVE_IDLE;
    ch->target_left_rpm   = 0;
    ch->target_right_rpm  = 0;

    if (ch->htb != NULL) {
        TB6612_BrakeAll(ch->htb);
    }

    PID_Reset(ch->pid_left);
    PID_Reset(ch->pid_right);
}

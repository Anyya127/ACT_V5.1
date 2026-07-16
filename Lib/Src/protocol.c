/**
 * @file    protocol.c
 * @brief   底盘通信协议编解码层 实现
 */

#include "protocol.h"
#include <string.h>

/* ── 帧头定义 ────────────────────────────────────────────────────────── */

#define FRAME_HEADER  0xAA

/* ── 编码辅助函数 ───────────────────────────────────────────────────── */

/**
 * @brief 编码一条完整的帧 (内部使用)
 * @return 帧总长度; 0 = 缓冲区不足
 */
static uint16_t encode_frame(Protocol_Cmd cmd, const uint8_t *data, uint8_t data_len,
                             uint8_t *out, uint16_t out_max) {
    /*
     * 帧格式: [0xAA][LEN][CMD][DATA...][CHECKSUM]
     * LEN = 帧头(1) + 长度自身(1) + CMD(1) + DATA(N) + 校验和(1)
     *     = 3 + data_len + 1 = 4 + data_len
     */
    uint8_t frame_len = FRAME_OVERHEAD + data_len;  /* = 4 + N */

    if (out_max < frame_len) return 0;

    /* 填充帧头 */
    out[0] = FRAME_HEADER;
    /* 填充总长度 */
    out[1] = frame_len;
    /* 填充指令码 */
    out[2] = cmd;
    /* 填充数据 */
    if (data_len > 0 && data != NULL) {
        memcpy(out + 3, data, data_len);
    }

    /* 计算校验和: 帧头 + 长度 + CMD + DATA */
    uint8_t checksum = 0;
    for (uint8_t i = 0; i < frame_len - 1; i++) {
        checksum += out[i];
    }
    out[frame_len - 1] = checksum;

    return frame_len;
}

/* ── 解析 ────────────────────────────────────────────────────────────── */

Protocol_Error Protocol_Parse(const uint8_t *frame, uint16_t len, Protocol_Packet *packet) {
    if (frame == NULL || packet == NULL) return ERR_INTERNAL;

    /* 帧内容至少需要 CMD(1B) */
    if (len < 1) return ERR_INVALID_LENGTH;

    uint8_t cmd = frame[0];
    uint8_t data_len = len - 1;  /* 去掉CMD字节 */

    packet->cmd = cmd;
    packet->data_len = data_len;

    if (data_len > 0) {
        memcpy(packet->data.raw, frame + 1,
               data_len > PROTOCOL_MAX_DATA_LEN ? PROTOCOL_MAX_DATA_LEN : data_len);
    }

    /* 校验指令码和数据长度 */
    switch (cmd) {
    case CMD_SPEED_CTRL:
        if (data_len != LEN_SPEED_CTRL) return ERR_INVALID_LENGTH;
        /* 小端序解码 int16_t */
        packet->data.speed.left_rpm  = (int16_t)((uint16_t)frame[1] | ((uint16_t)frame[2] << 8));
        packet->data.speed.right_rpm = (int16_t)((uint16_t)frame[3] | ((uint16_t)frame[4] << 8));
        break;

    case CMD_EMERGENCY_STOP:
        if (data_len != LEN_EMERGENCY_STOP) return ERR_INVALID_LENGTH;
        break;

    case CMD_RECOVER:
        if (data_len != LEN_RECOVER) return ERR_INVALID_LENGTH;
        break;

    case CMD_SET_KP:
        if (data_len != LEN_SET_KP) return ERR_INVALID_LENGTH;
        memcpy(&packet->data.pid_gain.left,  frame + 1, 4);
        memcpy(&packet->data.pid_gain.right, frame + 5, 4);
        break;

    case CMD_SET_KI:
        if (data_len != LEN_SET_KI) return ERR_INVALID_LENGTH;
        memcpy(&packet->data.pid_gain.left,  frame + 1, 4);
        memcpy(&packet->data.pid_gain.right, frame + 5, 4);
        break;

    case CMD_SET_KD:
        if (data_len != LEN_SET_KD) return ERR_INVALID_LENGTH;
        memcpy(&packet->data.pid_gain.left,  frame + 1, 4);
        memcpy(&packet->data.pid_gain.right, frame + 5, 4);
        break;

    case CMD_QUERY_STATUS:
        if (data_len != LEN_QUERY_STATUS) return ERR_INVALID_LENGTH;
        break;

    case CMD_RESET_ENCODER:
        if (data_len != LEN_RESET_ENCODER) return ERR_INVALID_LENGTH;
        break;

    case CMD_MOVE_FORWARD:
        if (data_len != LEN_MOVE_FORWARD) return ERR_INVALID_LENGTH;
        packet->data.move_forward.distance_mm = (int16_t)((uint16_t)frame[1] | ((uint16_t)frame[2] << 8));
        packet->data.move_forward.speed_rpm   = (int16_t)((uint16_t)frame[3] | ((uint16_t)frame[4] << 8));
        break;

    case CMD_TURN:
        if (data_len != LEN_TURN) return ERR_INVALID_LENGTH;
        packet->data.turn.angle_decideg = (int16_t)((uint16_t)frame[1] | ((uint16_t)frame[2] << 8));
        packet->data.turn.speed_rpm     = (int16_t)((uint16_t)frame[3] | ((uint16_t)frame[4] << 8));
        break;

    case CMD_MOVE_STOP:
        if (data_len != LEN_MOVE_STOP) return ERR_INVALID_LENGTH;
        break;

    default:
        return ERR_UNKNOWN_CMD;
    }

    return ERR_NONE;
}

/* ── 编码 ────────────────────────────────────────────────────────────── */

uint16_t Protocol_Encode(Protocol_Cmd cmd, const uint8_t *data, uint8_t data_len,
                         uint8_t *out, uint16_t out_max) {
    return encode_frame(cmd, data, data_len, out, out_max);
}

uint16_t Protocol_EncodeAck(Protocol_Cmd ack_cmd, uint8_t *out, uint16_t out_max) {
    uint8_t cmd_byte = (uint8_t)ack_cmd;
    return encode_frame(CMD_ACK, &cmd_byte, 1, out, out_max);
}

uint16_t Protocol_EncodeNack(Protocol_Cmd nack_cmd, Protocol_Error error,
                             uint8_t *out, uint16_t out_max) {
    uint8_t data[2];
    data[0] = (uint8_t)nack_cmd;
    data[1] = (uint8_t)error;
    return encode_frame(CMD_NACK, data, 2, out, out_max);
}

uint16_t Protocol_EncodeStatus(int16_t left_rpm, int16_t right_rpm,
                               float left_out, float right_out,
                               uint8_t *out, uint16_t out_max) {
    /*
     * 状态数据格式 (10字节):
     *   left_rpm(i16)  right_rpm(i16)  left_out(float)  right_out(float)
     *   = 2 + 2 + 4 + 4 = 12 字节 (实际用12字节)
     *
     * 为了紧凑，使用 int16 编码输出值 (乘以100取整):
     *   left_rpm(i16) right_rpm(i16) left_out×100(i16) right_out×100(i16)
     *   = 2 + 2 + 2 + 2 = 8 字节
     */
    /* 使用紧凑编码: RPM + 输出×100 */
    uint8_t data[8];

    /* 左轮 RPM (小端序) */
    data[0] = (uint8_t)(left_rpm & 0xFF);
    data[1] = (uint8_t)((left_rpm >> 8) & 0xFF);

    /* 右轮 RPM (小端序) */
    data[2] = (uint8_t)(right_rpm & 0xFF);
    data[3] = (uint8_t)((right_rpm >> 8) & 0xFF);

    /* 左PID输出 × 100 取整 → int16 (小端序) */
    int16_t lo = (int16_t)(left_out * 100.0f);
    data[4] = (uint8_t)(lo & 0xFF);
    data[5] = (uint8_t)((lo >> 8) & 0xFF);

    /* 右PID输出 × 100 取整 → int16 (小端序) */
    int16_t ro = (int16_t)(right_out * 100.0f);
    data[6] = (uint8_t)(ro & 0xFF);
    data[7] = (uint8_t)((ro >> 8) & 0xFF);

    return encode_frame(CMD_QUERY_STATUS, data, 8, out, out_max);
}

uint16_t Protocol_EncodeMoveDone(Protocol_Cmd move_cmd, Move_Status status,
                                 uint8_t *out, uint16_t out_max) {
    uint8_t data[2];
    data[0] = (uint8_t)move_cmd;
    data[1] = (uint8_t)status;
    return encode_frame(CMD_MOVE_DONE, data, 2, out, out_max);
}

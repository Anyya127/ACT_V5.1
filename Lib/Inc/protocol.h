/**
 * @file    protocol.h
 * @brief   底盘通信协议编解码层
 *
 * 指令帧结构 (二进制):
 *   ┌──────┬──────┬──────┬───────────┬──────────┐
 *   │ 0xAA │ LEN  │ CMD  │   DATA    │ CHECKSUM │
 *   │ 1B   │ 1B   │ 1B   │  N bytes  │   1B     │
 *   └──────┴──────┴──────┴───────────┴──────────┘
 *
 * 指令集:
 *   0x01  CMD_SPEED_CTRL   速度控制      DATA: left_rpm(i16) right_rpm(i16)
 *   0x02  CMD_EMERGENCY_STOP 紧急停止     DATA: 无
 *   0x03  CMD_SET_KP        设置PID Kp   DATA: left(float) right(float)
 *   0x04  CMD_SET_KI        设置PID Ki   DATA: left(float) right(float)
 *   0x05  CMD_SET_KD        设置PID Kd   DATA: left(float) right(float)
 *   0x06  CMD_QUERY_STATUS  查询状态      DATA: 无
 *   0x07  CMD_RESET_ENCODER 复位编码器    DATA: 无
 *   0xFE  CMD_ACK           命令应答      DATA: 原CMD(1B)
 *   0xFF  CMD_NACK          错误应答      DATA: 原CMD(1B) 错误码(1B)
 */

#ifndef __PROTOCOL_H__
#define __PROTOCOL_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── 指令码定义 ──────────────────────────────────────────────────────── */

typedef enum {
    CMD_SPEED_CTRL      = 0x01,  /**< 速度控制: 设置左右轮目标RPM      */
    CMD_EMERGENCY_STOP  = 0x02,  /**< 紧急停止: 立即制动               */
    CMD_RECOVER         = 0x08,  /**< 恢复: 从急停状态恢复使能         */
    CMD_SET_KP          = 0x03,  /**< 设置PID比例增益 (左右轮)        */
    CMD_SET_KI          = 0x04,  /**< 设置PID积分增益 (左右轮)        */
    CMD_SET_KD          = 0x05,  /**< 设置PID微分增益 (左右轮)        */
    CMD_QUERY_STATUS    = 0x06,  /**< 查询状态: 返回编码器和PID数据   */
    CMD_RESET_ENCODER   = 0x07,  /**< 复位编码器累计值                */
    CMD_MOVE_FORWARD    = 0x09,  /**< 直线移动: 前进/后退指定距离     */
    CMD_TURN            = 0x0A,  /**< 原地旋转: 左转/右转指定角度     */
    CMD_MOVE_STOP       = 0x0B,  /**< 中止当前运动                    */
    CMD_MOVE_DONE       = 0x0C,  /**< 运动完成通知 (MCU → 主机)      */
    CMD_ACK             = 0xFE,  /**< 命令应答 (ACK)                  */
    CMD_NACK            = 0xFF,  /**< 错误应答 (NACK)                 */
} Protocol_Cmd;

/* ── 错误码 ──────────────────────────────────────────────────────────── */

typedef enum {
    ERR_NONE            = 0x00,  /**< 无错误                          */
    ERR_UNKNOWN_CMD     = 0x01,  /**< 未知指令                        */
    ERR_INVALID_LENGTH  = 0x02,  /**< 数据长度不匹配                  */
    ERR_CHECKSUM        = 0x03,  /**< 校验和错误                      */
    ERR_OUT_OF_RANGE    = 0x04,  /**< 参数超出范围                    */
    ERR_INTERNAL        = 0xFF,  /**< 内部错误                        */
} Protocol_Error;

/* ── MOVE_DONE 状态码 ────────────────────────────────────────────────── */

typedef enum {
    MOVE_OK             = 0x00,  /**< 运动完成, 精确到达目标           */
    MOVE_STOPPED        = 0x01,  /**< 被 MOVE_STOP 中止               */
    MOVE_EMERGENCY      = 0x02,  /**< 被紧急停止中断                  */
    MOVE_TIMEOUT        = 0x03,  /**< 运动超时 (未能到达目标)         */
} Move_Status;

/* ── 帧长度常量 ──────────────────────────────────────────────────────── */

/** 帧开销: 帧头(1) + 长度(1) + CMD(1) + 校验和(1) */
#define FRAME_OVERHEAD  4

/** 各指令的期望 DATA 长度 */
#define LEN_SPEED_CTRL      4   /**< int16 × 2                     */
#define LEN_EMERGENCY_STOP  0   /**< 无数据                        */
#define LEN_RECOVER         0   /**< 无数据                        */
#define LEN_SET_KP          8   /**< float × 2                     */
#define LEN_SET_KI          8   /**< float × 2                     */
#define LEN_SET_KD          8   /**< float × 2                     */
#define LEN_QUERY_STATUS    0   /**< 无数据                        */
#define LEN_RESET_ENCODER   0   /**< 无数据                        */
#define LEN_MOVE_FORWARD    4   /**< int16(mm) + int16(speed_rpm)  */
#define LEN_TURN            4   /**< int16(0.1°) + int16(speed_rpm)*/
#define LEN_MOVE_STOP       0   /**< 无数据                        */
#define LEN_MOVE_DONE       2   /**< 原CMD(1B) + status(1B)        */
#define LEN_ACK             1   /**< 原CMD(1B)                     */
#define LEN_NACK            2   /**< 原CMD(1B) + 错误码(1B)        */

/** 最大 DATA 长度 */
#define PROTOCOL_MAX_DATA_LEN  8

/** 应答帧最大长度 */
#define PROTOCOL_RESPONSE_MAX_LEN  (FRAME_OVERHEAD + LEN_QUERY_STATUS + 16)  /* 查询响应较长 */

/* ── 解析后的指令结构体 ──────────────────────────────────────────────── */

/** 速度控制指令数据 */
typedef struct {
    int16_t left_rpm;   /**< 左轮目标转速 (RPM)     */
    int16_t right_rpm;  /**< 右轮目标转速 (RPM)     */
} Protocol_SpeedCtrl;

/** PID增益指令数据 */
typedef struct {
    float left;         /**< 左轮PID增益            */
    float right;        /**< 右轮PID增益            */
} Protocol_PIDGain;

/** 直线移动指令数据 */
typedef struct {
    int16_t distance_mm;    /**< 移动距离 (mm), 正=前进 负=后退    */
    int16_t speed_rpm;      /**< 移动速度 (RPM), 0=默认速度        */
} Protocol_MoveForward;

/** 原地旋转指令数据 */
typedef struct {
    int16_t angle_decideg;  /**< 旋转角度 (0.1°), 正=左转 负=右转 */
    int16_t speed_rpm;      /**< 旋转速度 (RPM), 0=默认速度        */
} Protocol_Turn;

/** 运动完成通知数据 (MCU → 主机) */
typedef struct {
    uint8_t  cmd;           /**< 原运动指令码                      */
    uint8_t  status;        /**< Move_Status 状态码                */
} Protocol_MoveDone;

/** 通用指令结构体 */
typedef struct {
    Protocol_Cmd cmd;   /**< 指令码                  */
    union {
        Protocol_SpeedCtrl  speed;          /**< 速度控制数据       */
        Protocol_PIDGain    pid_gain;       /**< PID增益数据        */
        Protocol_MoveForward move_forward;  /**< 直线移动数据       */
        Protocol_Turn       turn;           /**< 旋转数据           */
        Protocol_MoveDone   move_done;      /**< 运动完成通知       */
        uint8_t             raw[PROTOCOL_MAX_DATA_LEN]; /**< 原始数据 */
    } data;
    uint8_t data_len;   /**< 实际数据长度 */
} Protocol_Packet;

/* ── API ────────────────────────────────────────────────────────────── */

/**
 * @brief 从帧内容解析指令包
 * @param frame     帧内容指针 (仅 CMD + DATA)
 * @param len       帧内容长度
 * @param packet    输出: 解析后的指令结构体
 * @return Protocol_Error 错误码 (ERR_NONE = 成功)
 */
Protocol_Error Protocol_Parse(const uint8_t *frame, uint16_t len, Protocol_Packet *packet);

/**
 * @brief 编码一条指令帧 (用于发送命令)
 * @param cmd       指令码
 * @param data      数据指针 (无数据时传 NULL)
 * @param data_len  数据长度
 * @param out       输出缓冲区
 * @param out_max   输出缓冲区容量
 * @return 编码后的帧总长度; 0 = 缓冲区不足
 *
 * @note 此函数用于上位机侧编码指令帧。
 *       下位机收到帧后由 Protocol_Parse 解析。
 */
uint16_t Protocol_Encode(Protocol_Cmd cmd, const uint8_t *data, uint8_t data_len,
                         uint8_t *out, uint16_t out_max);

/**
 * @brief 编码 ACK 应答帧
 * @param ack_cmd   被应答的原指令码
 * @param out       输出缓冲区
 * @param out_max   输出缓冲区容量
 * @return 帧总长度
 */
uint16_t Protocol_EncodeAck(Protocol_Cmd ack_cmd, uint8_t *out, uint16_t out_max);

/**
 * @brief 编码 NACK 应答帧
 * @param nack_cmd  被拒绝的原指令码
 * @param error     错误码
 * @param out       输出缓冲区
 * @param out_max   输出缓冲区容量
 * @return 帧总长度
 */
uint16_t Protocol_EncodeNack(Protocol_Cmd nack_cmd, Protocol_Error error,
                             uint8_t *out, uint16_t out_max);

/**
 * @brief 编码状态查询应答帧
 * @param left_rpm   左轮实际RPM
 * @param right_rpm  右轮实际RPM
 * @param left_out   PID左轮输出
 * @param right_out  PID右轮输出
 * @param out        输出缓冲区
 * @param out_max    输出缓冲区容量
 * @return 帧总长度
 */
uint16_t Protocol_EncodeStatus(int16_t left_rpm, int16_t right_rpm,
                               float left_out, float right_out,
                               uint8_t *out, uint16_t out_max);

/**
 * @brief 编码运动完成通知帧 (MCU → 主机)
 * @param move_cmd  原运动指令 (CMD_MOVE_FORWARD 或 CMD_TURN)
 * @param status    Move_Status 状态码
 * @param out       输出缓冲区
 * @param out_max   输出缓冲区容量
 * @return 帧总长度
 */
uint16_t Protocol_EncodeMoveDone(Protocol_Cmd move_cmd, Move_Status status,
                                 uint8_t *out, uint16_t out_max);

#ifdef __cplusplus
}
#endif

#endif /* __PROTOCOL_H__ */

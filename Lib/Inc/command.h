/**
 * @file    command.h
 * @brief   循环缓冲区 + 帧解析库 (可重入设计)
 *
 * 协议帧格式:
 *   ┌──────┬──────┬──────┬───────────┬──────────┐
 *   │ 0xAA │ LEN  │ CMD  │   DATA    │ CHECKSUM │
 *   │ 1B   │ 1B   │ 1B   │  N bytes  │   1B     │
 *   └──────┴──────┴──────┴───────────┴──────────┘
 *   LEN     = 整帧总长度 (含自身和校验和字节), 范围 [5, 255]
 *   CHECKSUM = (帧头0xAA + LEN + CMD + DATA[0] + ... + DATA[N-1]) & 0xFF
 *
 * 特性:
 *   - 结构体句柄模式，支持多通道独立使用
 *   - 自动帧同步 (基于0xAA包头)
 *   - 累加和校验
 *   - 生产者(中断写入) / 消费者(主循环解析) 安全
 *
 * 使用示例:
 * @code
 *   Command_Buffer cmd_buf;
 *   Command_Init(&cmd_buf);
 *
 *   // 在UART中断中写入数据
 *   Command_Write(&cmd_buf, rx_data, length);
 *
 *   // 在主循环中解析
 *   uint8_t frame[256];
 *   uint8_t len = Command_GetFrame(&cmd_buf, frame);
 *   if (len > 0) {
 *       // 处理 frame[0]=CMD, frame[1..len-3]=DATA
 *   }
 * @endcode
 */

#ifndef __COMMAND_H__
#define __COMMAND_H__

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── 配置宏 ─────────────────────────────────────────────────────────── */

/** 循环缓冲区大小 (必须是2的幂，且 >= 256) */
#define COMMAND_BUFFER_SIZE  256

/** 帧头标识 */
#define COMMAND_FRAME_HEADER  0xAA

/** 帧最小长度: 帧头(1) + 长度(1) + CMD(1) + 校验和(1) = 4 + 至少0字节DATA */
#define COMMAND_MIN_LENGTH    4

/* ── 结构体 ─────────────────────────────────────────────────────────── */

/**
 * @brief 循环缓冲区 + 帧解析状态句柄
 *
 * 所有状态封装在结构体内，支持多通道独立使用。
 * 结构体字段为公开，方便调试观测。
 */
typedef struct {
    uint8_t  buffer[COMMAND_BUFFER_SIZE]; /**< 循环缓冲区     */
    uint16_t read_index;                  /**< 读索引 [0, 255] */
    uint16_t write_index;                 /**< 写索引 [0, 255] */
    uint16_t overflow_count;              /**< 溢出计数器(调试用) */
    uint16_t frame_count;                 /**< 成功解析帧计数器(调试用) */
} Command_Buffer;

/* ── API ────────────────────────────────────────────────────────────── */

/**
 * @brief 初始化命令缓冲区
 * @param cmd 命令缓冲区句柄指针
 */
void Command_Init(Command_Buffer *cmd);

/**
 * @brief 向缓冲区写入原始数据 (通常在中断上下文中调用)
 * @param cmd    命令缓冲区句柄指针
 * @param data   要写入的数据指针
 * @param length 数据长度
 * @return 实际写入的字节数 (0 = 缓冲区空间不足，数据被丢弃)
 */
uint16_t Command_Write(Command_Buffer *cmd, const uint8_t *data, uint16_t length);

/**
 * @brief 尝试从缓冲区解析一条完整帧
 * @param cmd   命令缓冲区句柄指针
 * @param frame 输出帧缓冲区指针 (帧格式: [CMD][DATA_0..DATA_N])
 * @param max_len frame缓冲区最大容量
 * @return 帧长度 (CMD + DATA) 的字节数; 0 = 未解析到完整帧
 *
 * @note 返回的帧数据不包含帧头/长度/校验和，仅包含 CMD + DATA。
 *       调用者应通过 CMD 字段判断如何处理后续 DATA。
 */
uint16_t Command_GetFrame(Command_Buffer *cmd, uint8_t *frame, uint16_t max_len);

/**
 * @brief 获取缓冲区中未处理的数据长度
 * @param cmd 命令缓冲区句柄指针
 * @return 未处理字节数
 */
uint16_t Command_GetBufferedLength(const Command_Buffer *cmd);

/**
 * @brief 获取溢出计数 (调试用)
 * @param cmd 命令缓冲区句柄指针
 * @return 溢出次数
 */
uint16_t Command_GetOverflowCount(const Command_Buffer *cmd);

/**
 * @brief 获取成功解析帧计数 (调试用)
 * @param cmd 命令缓冲区句柄指针
 * @return 帧计数
 */
uint16_t Command_GetFrameCount(const Command_Buffer *cmd);

/**
 * @brief 复位命令缓冲区 (清空数据，保留计数字段)
 * @param cmd 命令缓冲区句柄指针
 */
void Command_Reset(Command_Buffer *cmd);

#ifdef __cplusplus
}
#endif

#endif /* __COMMAND_H__ */

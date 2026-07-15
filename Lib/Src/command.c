/**
 * @file    command.c
 * @brief   循环缓冲区 + 帧解析库 实现
 */

#include "command.h"
#include <string.h>

/* ── 内部辅助宏 ─────────────────────────────────────────────────────── */

/** 取模运算 (COMMAND_BUFFER_SIZE 为2的幂时优化为位与) */
#define BUF_MASK  (COMMAND_BUFFER_SIZE - 1)
#define BUF_MOD(x) ((x) & BUF_MASK)

/* ── 初始化 ──────────────────────────────────────────────────────────── */

void Command_Init(Command_Buffer *cmd) {
    if (cmd == NULL) return;
    memset(cmd, 0, sizeof(Command_Buffer));
}

/* ── 数据读取辅助 ───────────────────────────────────────────────────── */

/**
 * @brief 从缓冲区指定偏移位置读取一个字节
 * @param cmd   命令缓冲区句柄指针
 * @param index 相对于 read_index 的偏移
 * @return 字节值
 */
static inline uint8_t buf_peek(const Command_Buffer *cmd, uint16_t index) {
    return cmd->buffer[BUF_MOD(index)];
}

/* ── 写入 (生产者) ───────────────────────────────────────────────────── */

uint16_t Command_Write(Command_Buffer *cmd, const uint8_t *data, uint16_t length) {
    if (cmd == NULL || data == NULL || length == 0) return 0;

    /*
     * 计算未使用的缓冲区空间。
     * 循环缓冲区必须保留一个空位以区分"空"和"满"状态，
     * 因此最大可写入字节数 = BUFFER_SIZE - 1 - buffered
     */
    uint16_t buffered = Command_GetBufferedLength(cmd);
    uint16_t free_space = COMMAND_BUFFER_SIZE - 1 - buffered;

    if (length > free_space) {
        cmd->overflow_count++;
        return 0;  /* 空间不足，丢弃整段数据 */
    }

    uint16_t wi = cmd->write_index;

    if (wi + length <= COMMAND_BUFFER_SIZE) {
        /* 不绕回: 一次性拷贝 */
        memcpy(cmd->buffer + wi, data, length);
    } else {
        /* 绕回: 分段拷贝 */
        uint16_t first = COMMAND_BUFFER_SIZE - wi;
        memcpy(cmd->buffer + wi, data, first);
        memcpy(cmd->buffer, data + first, length - first);
    }

    cmd->write_index = BUF_MOD(wi + length);
    return length;
}

/* ── 长度查询 ────────────────────────────────────────────────────────── */

uint16_t Command_GetBufferedLength(const Command_Buffer *cmd) {
    if (cmd == NULL) return 0;
    /*
     * 循环缓冲区使用取模运算计算长度:
     *   buffered = (write - read) mod BUFFER_SIZE
     *
     * 由于 uint16_t 取模正确工作，且 write_index、read_index 始终在 [0, BUFFER_SIZE-1]，
     * 这个公式在"空"(read==write→0)和"满"(不出现，因保留了一个空位)时都是正确的。
     */
    return BUF_MOD(cmd->write_index - cmd->read_index + COMMAND_BUFFER_SIZE);
}

uint16_t Command_GetOverflowCount(const Command_Buffer *cmd) {
    if (cmd == NULL) return 0;
    return cmd->overflow_count;
}

uint16_t Command_GetFrameCount(const Command_Buffer *cmd) {
    if (cmd == NULL) return 0;
    return cmd->frame_count;
}

void Command_Reset(Command_Buffer *cmd) {
    if (cmd == NULL) return;
    cmd->read_index  = 0;
    cmd->write_index = 0;
    /* 保留 overflow_count 和 frame_count 用于调试统计 */
}

/* ── 帧解析 (消费者) ────────────────────────────────────────────────── */

uint16_t Command_GetFrame(Command_Buffer *cmd, uint8_t *frame, uint16_t max_len) {
    if (cmd == NULL || frame == NULL || max_len == 0) return 0;

    for (;;) {
        uint16_t buffered = Command_GetBufferedLength(cmd);

        /* 数据不足最小帧长，无法解析 */
        if (buffered < COMMAND_MIN_LENGTH) {
            return 0;
        }

        /* 查找包头 0xAA */
        if (buf_peek(cmd, cmd->read_index) != COMMAND_FRAME_HEADER) {
            /* 跳过非包头字节 */
            cmd->read_index = BUF_MOD(cmd->read_index + 1);
            continue;
        }

        /* 读取帧长度字段 (位于包头后的第1字节) */
        uint8_t frame_len = buf_peek(cmd, cmd->read_index + 1);

        /* 帧长度不能小于最小帧长，也不能超过缓冲区 */
        if (frame_len < COMMAND_MIN_LENGTH || frame_len > COMMAND_BUFFER_SIZE) {
            cmd->read_index = BUF_MOD(cmd->read_index + 1);
            continue;
        }

        /* 缓冲区数据不足一整帧 */
        if (buffered < frame_len) {
            return 0;
        }

        /* 计算校验和: 从包头到 DATA 末字节的累加和 */
        uint8_t checksum = 0;
        for (uint8_t i = 0; i < frame_len - 1; i++) {
            checksum += buf_peek(cmd, cmd->read_index + i);
        }

        uint8_t received_checksum = buf_peek(cmd, cmd->read_index + frame_len - 1);

        if (checksum != received_checksum) {
            /* 校验失败，跳过包头，继续搜索 */
            cmd->read_index = BUF_MOD(cmd->read_index + 1);
            continue;
        }

        /* ── 校验通过，提取帧内容 ── */
        /*
         * frame_len 包含: 帧头(1) + 长度(1) + CMD(1) + DATA(N) + 校验和(1)
         * 帧内容长度 = frame_len - 3 (去掉帧头、长度字段、校验和)
         * 帧内容 = [CMD][DATA...]
         */
        uint16_t content_len = frame_len - 3;  /* CMD(1) + DATA(N) */

        if (content_len > max_len) {
            /* 帧数据超过输出缓冲区，不应发生 (max_len通常>=255) */
            cmd->read_index = BUF_MOD(cmd->read_index + 1);
            continue;
        }

        /* 从缓冲区提取帧内容 (CMD + DATA) */
        uint16_t ri = BUF_MOD(cmd->read_index + 2);  /* 跳过帧头和长度字段 */
        for (uint16_t i = 0; i < content_len; i++) {
            frame[i] = cmd->buffer[BUF_MOD(ri + i)];
        }

        /* 推进读指针，跳过整帧 */
        cmd->read_index = BUF_MOD(cmd->read_index + frame_len);
        cmd->frame_count++;

        return content_len;
    }
}

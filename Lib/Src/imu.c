/**
 * @file    imu.c
 * @brief   WitMotion 六轴IMU传感器驱动 实现
 *
 * 解析 0x55 帧头的 Normal Protocol 数据包。
 *
 * 帧格式 (11字节):
 *   [0x55][TYPE][DATA1L][DATA1H][DATA2L][DATA2H][DATA3L][DATA3H][DATA4L][DATA4H][SUM]
 *
 * 校验和: SUM = 0x55 + TYPE + DATA1L + DATA1H + ... + DATA4L + DATA4H  (低8位)
 *
 * 数据转换公式 (int16 → 物理量):
 *   加速度: raw / 32768 * 16 * 9.8  (m/s²)
 *   角速度: raw / 32768 * 2000       (°/s)
 *   欧拉角: raw / 32768 * 180        (°)
 *   四元数: raw / 32768
 */

#include "imu.h"
#include <string.h>

/* ── 内部常量 ─────────────────────────────────────────────────────────── */

#define BUF_SIZE       IMU_FRAME_LEN   /**< 帧缓冲区大小: 11 字节 */

/* 加速度量程: 16g, g = 9.8 m/s² */
#define ACC_SCALE      (16.0f * 9.8f / 32768.0f)

/* 角速度量程: 2000°/s */
#define GYRO_SCALE     (2000.0f / 32768.0f)

/* 角度量程: 180° */
#define ANGLE_SCALE    (180.0f / 32768.0f)

/* 四元数量程 */
#define QUAT_SCALE     (1.0f / 32768.0f)

/* ── 内部辅助 ─────────────────────────────────────────────────────────── */

/**
 * @brief 将两个字节组合为 int16 (大端序: 低字节在前, 高字节在后)
 */
static inline int16_t bytes_to_int16(uint8_t lo, uint8_t hi) {
    return (int16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
}

/**
 * @brief 计算校验和
 */
static inline uint8_t calc_checksum(const uint8_t *data) {
    uint8_t sum = 0;
    for (int i = 0; i < BUF_SIZE - 1; i++) {
        sum += data[i];
    }
    return sum;
}

/* ── 初始化 ────────────────────────────────────────────────────────────── */

void IMU_Init(IMU_Data *imu) {
    if (imu == NULL) return;
    memset(imu, 0, sizeof(IMU_Data));
}

/* ── 字节级解析 ────────────────────────────────────────────────────────── */

void IMU_ParseByte(IMU_Data *imu, uint8_t byte) {
    if (imu == NULL) return;

    /* 使用静态变量维护解析状态 (每个 IMU_Data 实例独立) */
    /* 注意: 本设计中, 解析状态嵌入调用方的局部变量, 通过指针传入 */
    /* 这里使用简单的方式: 由 IMU_ParseBuffer 逐字节调用 */

    /* 此函数为逐字节接口保留, 实际解析在 IMU_ParseBuffer 中实现 */
    (void)imu;
    (void)byte;
}

/* ── 批量解析 ──────────────────────────────────────────────────────────── */

void IMU_ParseBuffer(IMU_Data *imu, const uint8_t *data, uint16_t len) {
    if (imu == NULL || data == NULL || len == 0) return;

    /* 解析状态 (静态, 跨调用保持) */
    static uint8_t  rx_buf[BUF_SIZE];   /**< 帧接收缓冲区 */
    static uint8_t  rx_idx = 0;         /**< 当前接收索引 */
    static uint8_t  sync_flag = 0;      /**< 已同步到帧头 */

    for (uint16_t i = 0; i < len; i++) {
        uint8_t byte = data[i];

        if (!sync_flag) {
            /* 搜索帧头 0x55 */
            if (byte == 0x55) {
                rx_buf[0] = byte;
                rx_idx = 1;
                sync_flag = 1;
            }
            continue;
        }

        /* 已同步, 累积数据 */
        rx_buf[rx_idx++] = byte;

        if (rx_idx >= BUF_SIZE) {
            /* 满一帧, 校验 */
            sync_flag = 0;

            uint8_t sum = calc_checksum(rx_buf);
            if (sum == rx_buf[BUF_SIZE - 1]) {
                /* 校验通过, 解析数据 */
                imu->frame_count++;

                uint8_t  type  = rx_buf[1];
                int16_t  d1    = bytes_to_int16(rx_buf[2], rx_buf[3]);
                int16_t  d2    = bytes_to_int16(rx_buf[4], rx_buf[5]);
                int16_t  d3    = bytes_to_int16(rx_buf[6], rx_buf[7]);
                int16_t  d4    = bytes_to_int16(rx_buf[8], rx_buf[9]);

                switch (type) {
                case IMU_PKT_ACC:
                    /* 加速度: Ax, Ay, Az, 温度 */
                    imu->accel.ax   = (float)d1 * ACC_SCALE;
                    imu->accel.ay   = (float)d2 * ACC_SCALE;
                    imu->accel.az   = (float)d3 * ACC_SCALE;
                    imu->accel.temp = (float)d4 / 100.0f;   /* 温度 / 100 = °C */
                    imu->accel_updated = 1;
                    break;

                case IMU_PKT_GYRO:
                    /* 角速度: Gx, Gy, Gz, 电压(忽略) */
                    imu->gyro.gx = (float)d1 * GYRO_SCALE;
                    imu->gyro.gy = (float)d2 * GYRO_SCALE;
                    imu->gyro.gz = (float)d3 * GYRO_SCALE;
                    imu->gyro_updated = 1;
                    break;

                case IMU_PKT_ANGLE:
                    /* 欧拉角: Roll, Pitch, Yaw, 版本号 */
                    imu->angle.roll  = (float)d1 * ANGLE_SCALE;
                    imu->angle.pitch = (float)d2 * ANGLE_SCALE;
                    imu->angle.yaw   = (float)d3 * ANGLE_SCALE;
                    imu->angle_updated = 1;
                    break;

                case IMU_PKT_QUAT:
                    /* 四元数: q0(w), q1(x), q2(y), q3(z) */
                    imu->quat.q0 = (float)d1 * QUAT_SCALE;
                    imu->quat.q1 = (float)d2 * QUAT_SCALE;
                    imu->quat.q2 = (float)d3 * QUAT_SCALE;
                    imu->quat.q3 = (float)d4 * QUAT_SCALE;
                    imu->quat_updated = 1;
                    break;

                default:
                    /* 未知包类型 */
                    imu->unknown_pkt_count++;
                    break;
                }
            } else {
                /* 校验失败 */
                imu->checksum_err_count++;
            }
        }
    }
}

/* ── 标志位清除 ────────────────────────────────────────────────────────── */

void IMU_ClearFlags(IMU_Data *imu) {
    if (imu == NULL) return;
    imu->accel_updated = 0;
    imu->gyro_updated  = 0;
    imu->angle_updated = 0;
    imu->quat_updated  = 0;
}

/* ── 便捷读取 ──────────────────────────────────────────────────────────── */

float IMU_GetYaw(const IMU_Data *imu) {
    if (imu == NULL) return 0.0f;
    return imu->angle.yaw;
}

float IMU_GetYawRate(const IMU_Data *imu) {
    if (imu == NULL) return 0.0f;
    return imu->gyro.gz;
}

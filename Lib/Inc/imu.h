/**
 * @file    imu.h
 * @brief   WitMotion 六轴IMU传感器驱动 (串口协议解析)
 *
 * 协议: WitMotion Normal Protocol (0x55 帧头)
 * 硬件: USART3 (PB10/PB11) @ 115200bps
 *
 * 数据包类型:
 *   0x51 - 加速度 (Ax, Ay, Az) + 温度
 *   0x52 - 角速度 (Gx, Gy, Gz) + 电压
 *   0x53 - 欧拉角 (Roll, Pitch, Yaw) + 版本号
 *   0x59 - 四元数 (q0, q1, q2, q3)
 *
 * 原始数据为 int16, 转换公式:
 *   加速度: raw / 32768 * 16g (g = 9.8 m/s²)
 *   角速度: raw / 32768 * 2000 (°/s)
 *   欧拉角: raw / 32768 * 180 (°)
 *   四元数: raw / 32768
 */

#ifndef __IMU_H__
#define __IMU_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── IMU 数据包类型 ────────────────────────────────────────────────────── */

#define IMU_PKT_ACC     0x51  /**< 加速度包      */
#define IMU_PKT_GYRO    0x52  /**< 角速度包      */
#define IMU_PKT_ANGLE   0x53  /**< 欧拉角包      */
#define IMU_PKT_QUAT    0x59  /**< 四元数包      */

/** IMU 数据帧固定长度: 帧头(1) + 类型(1) + 4×int16(8) + 校验和(1) = 11 */
#define IMU_FRAME_LEN   11

/* ── IMU 数据结构体 ────────────────────────────────────────────────────── */

/** 加速度 (m/s²) */
typedef struct {
    float ax;       /**< X轴加速度 */
    float ay;       /**< Y轴加速度 */
    float az;       /**< Z轴加速度 */
    float temp;     /**< 温度 (°C)  */
} IMU_Accel;

/** 角速度 (°/s) */
typedef struct {
    float gx;       /**< X轴角速度 (绕X轴旋转, Roll rate)   */
    float gy;       /**< Y轴角速度 (绕Y轴旋转, Pitch rate)  */
    float gz;       /**< Z轴角速度 (绕Z轴旋转, Yaw rate)   */
} IMU_Gyro;

/** 欧拉角 (°) */
typedef struct {
    float roll;     /**< 横滚角 X  */
    float pitch;    /**< 俯仰角 Y  */
    float yaw;      /**< 航向角 Z  */
} IMU_Angle;

/** 四元数 */
typedef struct {
    float q0;       /**< 四元数 w */
    float q1;       /**< 四元数 x */
    float q2;       /**< 四元数 y */
    float q3;       /**< 四元数 z */
} IMU_Quaternion;

/** IMU 完整数据 (所有解析后的数据) */
typedef struct {
    IMU_Accel      accel;       /**< 加速度      */
    IMU_Gyro       gyro;        /**< 角速度      */
    IMU_Angle      angle;       /**< 欧拉角      */
    IMU_Quaternion quat;        /**< 四元数      */

    /* ── 数据更新标志 ── */
    uint8_t  accel_updated  : 1;  /**< 加速度数据已更新  */
    uint8_t  gyro_updated   : 1;  /**< 角速度数据已更新  */
    uint8_t  angle_updated  : 1;  /**< 欧拉角数据已更新  */
    uint8_t  quat_updated   : 1;  /**< 四元数数据已更新  */

    /* ── 统计 ── */
    uint32_t frame_count;         /**< 成功解析帧计数     */
    uint32_t checksum_err_count;  /**< 校验失败帧计数     */
    uint32_t unknown_pkt_count;   /**< 未知包类型计数     */
} IMU_Data;

/* ── API ──────────────────────────────────────────────────────────────── */

/**
 * @brief 初始化 IMU 数据结构
 * @param imu IMU数据结构指针
 */
void IMU_Init(IMU_Data *imu);

/**
 * @brief 向解析器送入一个字节
 * @param imu    IMU数据结构指针
 * @param byte   接收到的字节
 *
 * @note 此函数通常由 USART3 中断或 DMA 回调调用。
 *       每送入一个字节，解析器自动检测帧头、累积数据、校验。
 *       完整帧解析后自动更新对应的数据字段并设置标志位。
 */
void IMU_ParseByte(IMU_Data *imu, uint8_t byte);

/**
 * @brief 批量送入字节 (从DMA缓冲区)
 * @param imu    IMU数据结构指针
 * @param data   数据缓冲区指针
 * @param len    数据长度
 */
void IMU_ParseBuffer(IMU_Data *imu, const uint8_t *data, uint16_t len);

/**
 * @brief 清除所有数据更新标志 (在主循环读取后调用)
 * @param imu IMU数据结构指针
 */
void IMU_ClearFlags(IMU_Data *imu);

/**
 * @brief 获取Yaw角 (度, 方便直接使用)
 * @param imu IMU数据结构指针
 * @return Yaw角 (度)
 */
float IMU_GetYaw(const IMU_Data *imu);

/**
 * @brief 获取Yaw角速率 (°/s, 用于陀螺仪积分)
 * @param imu IMU数据结构指针
 * @return Z轴角速度 (°/s)
 */
float IMU_GetYawRate(const IMU_Data *imu);

#ifdef __cplusplus
}
#endif

#endif /* __IMU_H__ */

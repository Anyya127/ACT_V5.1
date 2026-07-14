/**
 * @file    encoder.h
 * @brief   增量式编码器驱动库
 * @note    基于STM32硬件编码器接口 (Timer Encoder Mode)
 *          支持TI12四倍频模式, 自动处理16位计数器溢出
 *
 * 使用流程:
 *   1. Encoder_Init()  - 初始化编码器参数
 *   2. Encoder_Start() - 启动硬件编码器计数
 *   3. Encoder_Update() - 在定时周期中调用, 计算速度和增量
 *   4. Encoder_GetSpeedRPM() / Encoder_GetCount() - 读取数据
 */
#ifndef __ENCODER_H
#define __ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 默认采样周期 (毫秒), 与TIM4中断周期一致 */
#define ENCODER_DEFAULT_PERIOD_MS 10
/* 编码器线数(每转物理脉冲数), 需根据实际电机修改 */
#define ENCODER_LINES 13
/* TI12四倍频后的每转脉冲数 = 线数 × 4 */
#define ENCODER_PULSES_PER_REV (ENCODER_LINES * 4)
/* 电机减速比 */
#define MOTOR_REDUCTION_RATIO 20

/**
 * @brief 编码器驱动句柄结构体
 * @note  total_count 为累计脉冲数, 不会因16位计数器溢出而丢失
 */
typedef struct {
    TIM_HandleTypeDef   *htim;               /* 编码器定时器句柄 (如 &htim1) */
    int32_t              last_count;         /* 上次读取的计数器值 (0~65535) */
    int32_t              total_count;        /* 累计脉冲数 (含溢出处理, 可为负) */
    int32_t              delta_count;        /* 本次采样周期内的脉冲增量 */
    int32_t              speed_rpm;          /* 当前转速 (RPM) */
    float                speed_pulses_per_sec; /* 当前脉冲速率 (pulses/s) */
    uint16_t             sample_period_ms;   /* 采样周期 (毫秒) */
    uint16_t             pulses_per_rev;     /* 电机每转的编码器脉冲数 (4倍频后) */
    uint8_t              started;            /* 启动标志: 1=已启动, 0=未启动 */
} Encoder_HandleTypeDef;

/**
 * @brief  初始化编码器驱动
 * @param  henc             编码器句柄指针
 * @param  htim             编码器定时器句柄 (如 &htim1, &htim2)
 * @param  pulses_per_rev   每转脉冲数 (4倍频后的值, 如13线编码器=13×4=52)
 * @param  sample_period_ms 采样周期 (毫秒, 需与定时器中断周期一致)
 */
void Encoder_Init(Encoder_HandleTypeDef *henc, TIM_HandleTypeDef *htim,
                  uint16_t pulses_per_rev, uint16_t sample_period_ms);

/**
 * @brief  启动编码器计数 (启动硬件编码器接口, 清零计数器)
 * @param  henc 编码器句柄指针
 */
void Encoder_Start(Encoder_HandleTypeDef *henc);


/**
 * @brief  初始化并启动编码器计数
 * @param  henc 编码器句柄指针
 * @param  htim 编码器定时器句柄
 */
void Encoder_Init_Start(Encoder_HandleTypeDef *henc, TIM_HandleTypeDef *htim);

/**
 * @brief  停止编码器计数
 * @param  henc 编码器句柄指针
 */
void Encoder_Stop(Encoder_HandleTypeDef *henc);

/**
 * @brief  更新编码器数据 (需在定时周期中断中调用)
 * @param  henc 编码器句柄指针
 * @note   读取当前计数器值, 计算增量、累计值和速度
 *         自动处理16位计数器溢出 (65535→0 或 0→65535)
 */
void Encoder_Update(Encoder_HandleTypeDef *henc);

/**
 * @brief  获取累计脉冲数
 * @param  henc 编码器句柄指针
 * @retval 累计脉冲数 (正转增加, 反转减少)
 */
int32_t Encoder_GetCount(Encoder_HandleTypeDef *henc);

/**
 * @brief  获取本次采样周期的脉冲增量
 * @param  henc 编码器句柄指针
 * @retval 脉冲增量
 */
int32_t Encoder_GetDelta(Encoder_HandleTypeDef *henc);

/**
 * @brief  获取当前转速 (RPM)
 * @param  henc 编码器句柄指针
 * @retval 转速 (转/分钟), 正值为正转, 负值为反转
 */
int32_t Encoder_GetSpeedRPM(Encoder_HandleTypeDef *henc);

/**
 * @brief  获取当前脉冲速率
 * @param  henc 编码器句柄指针
 * @retval 脉冲速率 (pulses/s)
 */
float   Encoder_GetSpeedPPS(Encoder_HandleTypeDef *henc);

/**
 * @brief  重置编码器 (清零计数器和速度)
 * @param  henc 编码器句柄指针
 */
void Encoder_Reset(Encoder_HandleTypeDef *henc);

#ifdef __cplusplus
}
#endif

#endif

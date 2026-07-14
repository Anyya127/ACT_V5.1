/**
 * @file    encoder.c
 * @brief   增量式编码器驱动库 实现
 */
#include "encoder.h"

void Encoder_Init(Encoder_HandleTypeDef *henc, TIM_HandleTypeDef *htim,
                  uint16_t pulses_per_rev, uint16_t sample_period_ms)
{
    henc->htim              = htim;
    henc->last_count        = 0;
    henc->total_count       = 0;
    henc->delta_count       = 0;
    henc->speed_rpm         = 0;
    henc->speed_pulses_per_sec = 0.0f;
    henc->pulses_per_rev    = pulses_per_rev;
    henc->sample_period_ms  = sample_period_ms;
    henc->started           = 0;
}

void Encoder_Start(Encoder_HandleTypeDef *henc)
{
    HAL_TIM_Encoder_Start(henc->htim, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(henc->htim, 0);
    henc->last_count           = 0;
    henc->total_count          = 0;
    henc->delta_count          = 0;
    henc->speed_rpm            = 0;
    henc->speed_pulses_per_sec = 0.0f;
    henc->started              = 1;
}

void Encoder_Init_Start(Encoder_HandleTypeDef *henc, TIM_HandleTypeDef *htim) {
  henc->htim = htim;
  henc->last_count = 0;
  henc->total_count = 0;
  henc->delta_count = 0;
  henc->speed_rpm = 0;
  henc->speed_pulses_per_sec = 0.0f;
  henc->pulses_per_rev = ENCODER_PULSES_PER_REV;
  henc->sample_period_ms = 10;
  henc->started = 0;

  Encoder_Start(henc);
}

void Encoder_Stop(Encoder_HandleTypeDef *henc)
{
    HAL_TIM_Encoder_Stop(henc->htim, TIM_CHANNEL_ALL);
    henc->started = 0;
}

void Encoder_Update(Encoder_HandleTypeDef *henc)
{
    if (!henc->started) return;

    /* 读取16位硬件计数器当前值 */
    uint16_t cnt = __HAL_TIM_GET_COUNTER(henc->htim);

    /* 利用uint16_t减法自动处理溢出回绕:
     *   正转溢出 (65535→0):   cnt=100, last=65500 → (uint16_t)(100-65500)=136 → delta=+136
     *   反转溢出 (0→65535):   cnt=65400, last=100 → (uint16_t)(65400-100)=65300
     *                         → 65300>32767 → delta=65300-65536=-236
     */
    int32_t delta = (int32_t)((uint16_t)(cnt - (uint16_t)henc->last_count));

    /* uint16_t减法结果范围[0,65535], 仅需处理>32767的情况(反转) */
    if (delta > 32767) {
        delta -= 65536;
    }

    henc->last_count  = cnt;
    henc->delta_count = delta;
    henc->total_count += delta;

    /* 计算脉冲速率 (pulses/s) */
    float period_sec = (float)henc->sample_period_ms / 1000.0f;
    henc->speed_pulses_per_sec = (float)delta / period_sec;

    /* 计算转速 (RPM) = 脉冲速率 × 60 / 每转脉冲数 / 减速比 */
    if (henc->pulses_per_rev > 0) {
        henc->speed_rpm = (int32_t)(henc->speed_pulses_per_sec * 60.0f / (float)henc->pulses_per_rev / (float)MOTOR_REDUCTION_RATIO);
    }
}

int32_t Encoder_GetCount(Encoder_HandleTypeDef *henc)
{
    return henc->total_count;
}

int32_t Encoder_GetDelta(Encoder_HandleTypeDef *henc)
{
    return henc->delta_count;
}

int32_t Encoder_GetSpeedRPM(Encoder_HandleTypeDef *henc)
{
    return henc->speed_rpm;
}

float Encoder_GetSpeedPPS(Encoder_HandleTypeDef *henc)
{
    return henc->speed_pulses_per_sec;
}

void Encoder_Reset(Encoder_HandleTypeDef *henc)
{
    __HAL_TIM_SET_COUNTER(henc->htim, 0);
    henc->last_count           = 0;
    henc->total_count          = 0;
    henc->delta_count          = 0;
    henc->speed_rpm            = 0;
    henc->speed_pulses_per_sec = 0.0f;
}

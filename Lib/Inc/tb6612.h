/**
 * @file    tb6612.h
 * @brief   TB6612FNG 双路H桥电机驱动库
 * @note    适用于STM32F103C8T6, 基于HAL库
 *
 * TB6612FNG 真值表:
 * | IN1 | IN2 | 效果     |
 * |-----|-----|----------|
 * |  0  |  0  | 滑行     |
 * |  1  |  0  | 正转(CW) |
 * |  0  |  1  | 反转(CCW)|
 * |  1  |  1  | 制动     |
 *
 * STBY引脚: 高电平使能驱动, 低电平进入待机模式
 *           传入NULL时可跳过STBY控制(外部硬拉高)
 */
#ifndef __TB6612_H
#define __TB6612_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ==================== 电机驱动引脚定义 ==================== */
/* TB6612方向控制引脚: PB12-PB15 */
#define MOTOR_AIN1_PORT GPIOB
#define MOTOR_AIN1_PIN GPIO_PIN_12
#define MOTOR_AIN2_PORT GPIOB
#define MOTOR_AIN2_PIN GPIO_PIN_13
#define MOTOR_BIN1_PORT GPIOB
#define MOTOR_BIN1_PIN GPIO_PIN_14
#define MOTOR_BIN2_PORT GPIOB
#define MOTOR_BIN2_PIN GPIO_PIN_15

/* TB6612 STBY待机引脚: PA10 */
#define MOTOR_STBY_PORT GPIOA
#define MOTOR_STBY_PIN GPIO_PIN_10

/* 电机选择枚举 */
typedef enum {
    TB6612_MOTOR_A = 0,  /* 电机A (PWMA, AIN1, AIN2) */
    TB6612_MOTOR_B = 1   /* 电机B (PWMB, BIN1, BIN2) */
} TB6612_Motor_TypeDef;

/* 电机方向枚举 */
typedef enum {
    TB6612_DIR_STOP = 0,  /* 滑行: IN1=0, IN2=0 */
    TB6612_DIR_CW,        /* 正转: IN1=1, IN2=0 */
    TB6612_DIR_CCW,       /* 反转: IN1=0, IN2=1 */
    TB6612_DIR_BRAKE      /* 制动: IN1=1, IN2=1 */
} TB6612_Direction_TypeDef;

/**
 * @brief TB6612 驱动句柄结构体
 * @note  包含PWM定时器、方向控制GPIO、STBY引脚等所有硬件信息
 */
typedef struct {
    TIM_HandleTypeDef   *pwm_tim;     /* PWM定时器句柄 (如 &htim3) */
    uint32_t             pwm_ch_a;    /* 电机A PWM通道 (如 TIM_CHANNEL_1) */
    uint32_t             pwm_ch_b;    /* 电机B PWM通道 (如 TIM_CHANNEL_2) */
    GPIO_TypeDef        *ain1_port;   /* AIN1引脚端口 (如 GPIOB) */
    uint16_t             ain1_pin;    /* AIN1引脚编号 (如 GPIO_PIN_12) */
    GPIO_TypeDef        *ain2_port;   /* AIN2引脚端口 */
    uint16_t             ain2_pin;    /* AIN2引脚编号 */
    GPIO_TypeDef        *bin1_port;   /* BIN1引脚端口 */
    uint16_t             bin1_pin;    /* BIN1引脚编号 */
    GPIO_TypeDef        *bin2_port;   /* BIN2引脚端口 */
    uint16_t             bin2_pin;    /* BIN2引脚编号 */
    GPIO_TypeDef        *stby_port;   /* STBY引脚端口 (NULL则跳过STBY控制) */
    uint16_t             stby_pin;    /* STBY引脚编号 */
    uint32_t             pwm_period;  /* PWM周期值 (ARR+1), 由Init自动读取 */
} TB6612_HandleTypeDef;

/**
 * @brief  初始化TB6612驱动
 * @param  htb         TB6612句柄指针
 * @param  pwm_tim     PWM定时器句柄
 * @param  pwm_ch_a    电机A的PWM通道
 * @param  pwm_ch_b    电机B的PWM通道
 * @param  ain1_port   AIN1 GPIO端口
 * @param  ain1_pin    AIN1 GPIO引脚
 * @param  ain2_port   AIN2 GPIO端口
 * @param  ain2_pin    AIN2 GPIO引脚
 * @param  bin1_port   BIN1 GPIO端口
 * @param  bin1_pin    BIN1 GPIO引脚
 * @param  bin2_port   BIN2 GPIO端口
 * @param  bin2_pin    BIN2 GPIO引脚
 * @param  stby_port   STBY GPIO端口 (传入NULL则跳过STBY控制)
 * @param  stby_pin    STBY GPIO引脚
 * @note   初始化后电机处于停止状态, STBY拉低
 */
void TB6612_Init(TB6612_HandleTypeDef *htb, TIM_HandleTypeDef *pwm_tim,
                 uint32_t pwm_ch_a, uint32_t pwm_ch_b, GPIO_TypeDef *ain1_port,
                 uint16_t ain1_pin, GPIO_TypeDef *ain2_port, uint16_t ain2_pin,
                 GPIO_TypeDef *bin1_port, uint16_t bin1_pin,
                 GPIO_TypeDef *bin2_port, uint16_t bin2_pin,
                 GPIO_TypeDef *stby_port, uint16_t stby_pin);

/**
 * @brief  启动TB6612驱动 (STBY拉高 + 启动PWM输出)
 * @param  htb TB6612句柄指针
 */
void TB6612_Start(TB6612_HandleTypeDef *htb);

/**
 * @brief  停止TB6612驱动 (STBY拉低 + 停止PWM输出)
 * @param  htb TB6612句柄指针
 */
void TB6612_Stop(TB6612_HandleTypeDef *htb);

/**
 * @brief  设置指定电机的速度和方向
 * @param  htb           TB6612句柄指针
 * @param  motor         电机选择 (TB6612_MOTOR_A / TB6612_MOTOR_B)
 * @param  dir           旋转方向
 * @param  duty_percent  占空比 (0.0 ~ 100.0)
 */
void TB6612_SetSpeed(TB6612_HandleTypeDef *htb, TB6612_Motor_TypeDef motor,
                     TB6612_Direction_TypeDef dir, float duty_percent);

/**
 * @brief  设置电机A的速度和方向
 * @param  htb           TB6612句柄指针
 * @param  dir           旋转方向
 * @param  duty_percent  占空比 (0.0 ~ 100.0)
 */
void TB6612_SetMotorA(TB6612_HandleTypeDef *htb, TB6612_Direction_TypeDef dir, float duty_percent);

/**
 * @brief  设置电机B的速度和方向
 * @param  htb           TB6612句柄指针
 * @param  dir           旋转方向
 * @param  duty_percent  占空比 (0.0 ~ 100.0)
 */
void TB6612_SetMotorB(TB6612_HandleTypeDef *htb, TB6612_Direction_TypeDef dir, float duty_percent);

/**
 * @brief  带符号驱动指定电机 (正值正转, 负值反转)
 * @param  htb          TB6612句柄指针
 * @param  motor        电机选择 (TB6612_MOTOR_A / TB6612_MOTOR_B)
 * @param  signed_duty  带符号占空比, 正值=正转(CW), 负值=反转(CCW), 绝对值为占空比(0~100)
 */
void TB6612_Drive(TB6612_HandleTypeDef *htb, TB6612_Motor_TypeDef motor, float signed_duty);

/**
 * @brief  带符号驱动电机A (正值正转, 负值反转)
 * @param  htb          TB6612句柄指针
 * @param  signed_duty  带符号占空比, 正值=正转(CW), 负值=反转(CCW), 绝对值为占空比(0~100)
 */
void TB6612_DriveMotorA(TB6612_HandleTypeDef *htb, float signed_duty);

/**
 * @brief  带符号驱动电机B (正值正转, 负值反转)
 * @param  htb          TB6612句柄指针
 * @param  signed_duty  带符号占空比, 正值=正转(CW), 负值=反转(CCW), 绝对值为占空比(0~100)
 */
void TB6612_DriveMotorB(TB6612_HandleTypeDef *htb, float signed_duty);

/**
 * @brief  电机A紧急制动 (IN1=1, IN2=1, PWM=100%)
 * @param  htb TB6612句柄指针
 */
void TB6612_BrakeMotorA(TB6612_HandleTypeDef *htb);

/**
 * @brief  电机B紧急制动
 * @param  htb TB6612句柄指针
 */
void TB6612_BrakeMotorB(TB6612_HandleTypeDef *htb);

/**
 * @brief  所有电机紧急制动
 * @param  htb TB6612句柄指针
 */
void TB6612_BrakeAll(TB6612_HandleTypeDef *htb);

#ifdef __cplusplus
}
#endif

#endif

/**
 * @file    tb6612.c
 * @brief   TB6612FNG 双路H桥电机驱动库 实现
 */
#include "tb6612.h"

/**
 * @brief  设置电机A方向 (AIN1/AIN2)
 * @param  htb TB6612句柄指针
 * @param  dir 方向枚举
 */
static void tb6612_set_dir_a(TB6612_HandleTypeDef *htb, TB6612_Direction_TypeDef dir)
{
    switch (dir) {
    case TB6612_DIR_CW:     /* 正转: AIN1=1, AIN2=0 */
        HAL_GPIO_WritePin(htb->ain1_port, htb->ain1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(htb->ain2_port, htb->ain2_pin, GPIO_PIN_RESET);
        break;
    case TB6612_DIR_CCW:    /* 反转: AIN1=0, AIN2=1 */
        HAL_GPIO_WritePin(htb->ain1_port, htb->ain1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(htb->ain2_port, htb->ain2_pin, GPIO_PIN_SET);
        break;
    case TB6612_DIR_BRAKE:  /* 制动: AIN1=1, AIN2=1 */
        HAL_GPIO_WritePin(htb->ain1_port, htb->ain1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(htb->ain2_port, htb->ain2_pin, GPIO_PIN_SET);
        break;
    default:                /* 滑行: AIN1=0, AIN2=0 */
        HAL_GPIO_WritePin(htb->ain1_port, htb->ain1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(htb->ain2_port, htb->ain2_pin, GPIO_PIN_RESET);
        break;
    }
}

/**
 * @brief  设置电机B方向 (BIN1/BIN2)
 * @param  htb TB6612句柄指针
 * @param  dir 方向枚举
 */
static void tb6612_set_dir_b(TB6612_HandleTypeDef *htb, TB6612_Direction_TypeDef dir)
{
    switch (dir) {
    case TB6612_DIR_CW:
        HAL_GPIO_WritePin(htb->bin1_port, htb->bin1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(htb->bin2_port, htb->bin2_pin, GPIO_PIN_RESET);
        break;
    case TB6612_DIR_CCW:
        HAL_GPIO_WritePin(htb->bin1_port, htb->bin1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(htb->bin2_port, htb->bin2_pin, GPIO_PIN_SET);
        break;
    case TB6612_DIR_BRAKE:
        HAL_GPIO_WritePin(htb->bin1_port, htb->bin1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(htb->bin2_port, htb->bin2_pin, GPIO_PIN_SET);
        break;
    default:
        HAL_GPIO_WritePin(htb->bin1_port, htb->bin1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(htb->bin2_port, htb->bin2_pin, GPIO_PIN_RESET);
        break;
    }
}

void TB6612_Init(TB6612_HandleTypeDef *htb, TIM_HandleTypeDef *pwm_tim,
                 uint32_t pwm_ch_a, uint32_t pwm_ch_b,
                 GPIO_TypeDef *ain1_port, uint16_t ain1_pin,
                 GPIO_TypeDef *ain2_port, uint16_t ain2_pin,
                 GPIO_TypeDef *bin1_port, uint16_t bin1_pin,
                 GPIO_TypeDef *bin2_port, uint16_t bin2_pin,
                 GPIO_TypeDef *stby_port, uint16_t stby_pin)
{
    /* 保存PWM定时器和通道配置 */
    htb->pwm_tim    = pwm_tim;
    htb->pwm_ch_a   = pwm_ch_a;
    htb->pwm_ch_b   = pwm_ch_b;

    /* 保存电机A方向控制引脚 (AIN1, AIN2) */
    htb->ain1_port  = ain1_port;
    htb->ain1_pin   = ain1_pin;
    htb->ain2_port  = ain2_port;
    htb->ain2_pin   = ain2_pin;

    /* 保存电机B方向控制引脚 (BIN1, BIN2) */
    htb->bin1_port  = bin1_port;
    htb->bin1_pin   = bin1_pin;
    htb->bin2_port  = bin2_port;
    htb->bin2_pin   = bin2_pin;

    /* 保存STBY待机引脚 */
    htb->stby_port  = stby_port;
    htb->stby_pin   = stby_pin;

    /* 从定时器ARR寄存器自动读取PWM周期值 */
    htb->pwm_period = __HAL_TIM_GET_AUTORELOAD(pwm_tim) + 1;

    /* STBY拉低, 驱动进入待机模式 (若STBY引脚有效) */
    if (htb->stby_port != NULL) {
        HAL_GPIO_WritePin(htb->stby_port, htb->stby_pin, GPIO_PIN_RESET);
    }

    /* 两个电机初始为滑行状态 */
    tb6612_set_dir_a(htb, TB6612_DIR_STOP);
    tb6612_set_dir_b(htb, TB6612_DIR_STOP);

    /* PWM占空比清零 */
    __HAL_TIM_SET_COMPARE(htb->pwm_tim, htb->pwm_ch_a, 0);
    __HAL_TIM_SET_COMPARE(htb->pwm_tim, htb->pwm_ch_b, 0);
}

void TB6612_Init_Default(TB6612_HandleTypeDef *htb, TIM_HandleTypeDef *pwm_tim) {

  TB6612_Init(htb, pwm_tim, TIM_CHANNEL_1, TIM_CHANNEL_2, MOTOR_AIN1_PORT,
              MOTOR_AIN1_PIN, MOTOR_AIN2_PORT, MOTOR_AIN2_PIN, MOTOR_BIN1_PORT,
              MOTOR_BIN1_PIN, MOTOR_BIN2_PORT, MOTOR_BIN2_PIN, MOTOR_STBY_PORT,
              MOTOR_STBY_PIN);
}

void TB6612_Start(TB6612_HandleTypeDef *htb)
{
    /* STBY拉高, 唤醒驱动芯片 */
    if (htb->stby_port != NULL) {
        HAL_GPIO_WritePin(htb->stby_port, htb->stby_pin, GPIO_PIN_SET);
    }
    /* 启动两路PWM输出 */
    HAL_TIM_PWM_Start(htb->pwm_tim, htb->pwm_ch_a);
    HAL_TIM_PWM_Start(htb->pwm_tim, htb->pwm_ch_b);
}

void TB6612_Stop(TB6612_HandleTypeDef *htb)
{
    /* STBY拉低, 驱动进入待机 */
    if (htb->stby_port != NULL) {
        HAL_GPIO_WritePin(htb->stby_port, htb->stby_pin, GPIO_PIN_RESET);
    }
    /* 停止两路PWM输出 */
    HAL_TIM_PWM_Stop(htb->pwm_tim, htb->pwm_ch_a);
    HAL_TIM_PWM_Stop(htb->pwm_tim, htb->pwm_ch_b);
}

void TB6612_SetSpeed(TB6612_HandleTypeDef *htb, TB6612_Motor_TypeDef motor,
                     TB6612_Direction_TypeDef dir, float duty_percent)
{
    /* 占空比限幅: 0% ~ 100% */
    if (duty_percent < 0.0f)   duty_percent = 0.0f;
    if (duty_percent > 100.0f) duty_percent = 100.0f;

    // /* 将百分比转换为CCR比较值 */
    uint32_t ccr = (uint32_t)(duty_percent * (float)htb->pwm_period / 100.0f);

    if (motor == TB6612_MOTOR_A) {
        tb6612_set_dir_a(htb, dir);
        __HAL_TIM_SET_COMPARE(htb->pwm_tim, htb->pwm_ch_a, ccr);
    } else {
        tb6612_set_dir_b(htb, dir);
        __HAL_TIM_SET_COMPARE(htb->pwm_tim, htb->pwm_ch_b, ccr);
    }
}

void TB6612_SetMotorA(TB6612_HandleTypeDef *htb, TB6612_Direction_TypeDef dir, float duty_percent)
{
    TB6612_SetSpeed(htb, TB6612_MOTOR_A, dir, duty_percent);
}

void TB6612_SetMotorB(TB6612_HandleTypeDef *htb, TB6612_Direction_TypeDef dir, float duty_percent)
{
    TB6612_SetSpeed(htb, TB6612_MOTOR_B, dir, duty_percent);
}

void TB6612_Drive(TB6612_HandleTypeDef *htb, TB6612_Motor_TypeDef motor, float signed_duty)
{
    TB6612_Direction_TypeDef dir = (signed_duty >= 0.0f) ? TB6612_DIR_CW : TB6612_DIR_CCW;
    float duty = (signed_duty >= 0.0f) ? signed_duty : -signed_duty;
    TB6612_SetSpeed(htb, motor, dir, duty);
}

void TB6612_DriveMotorA(TB6612_HandleTypeDef *htb, float signed_duty)
{
    TB6612_Drive(htb, TB6612_MOTOR_A, signed_duty);
}

void TB6612_DriveMotorB(TB6612_HandleTypeDef *htb, float signed_duty)
{
    TB6612_Drive(htb, TB6612_MOTOR_B, signed_duty);
}

void TB6612_BrakeMotorA(TB6612_HandleTypeDef *htb)
{
    /* 制动: IN1=1, IN2=1, PWM占空比100% */
    tb6612_set_dir_a(htb, TB6612_DIR_BRAKE);
    __HAL_TIM_SET_COMPARE(htb->pwm_tim, htb->pwm_ch_a, htb->pwm_period);
}

void TB6612_BrakeMotorB(TB6612_HandleTypeDef *htb)
{
    tb6612_set_dir_b(htb, TB6612_DIR_BRAKE);
    __HAL_TIM_SET_COMPARE(htb->pwm_tim, htb->pwm_ch_b, htb->pwm_period);
}

void TB6612_BrakeAll(TB6612_HandleTypeDef *htb)
{
    TB6612_BrakeMotorA(htb);
    TB6612_BrakeMotorB(htb);
}

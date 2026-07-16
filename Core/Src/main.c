/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "math.h"
#include "encoder.h"
#include "tb6612.h"
#include "pid.h"
#include "command.h"
#include "protocol.h"
#include "chassis.h"
#include "imu.h"
#include "odometry.h"
#include "ins.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/** DMA 接收缓冲区大小 (DMA循环接收用) */
#define UART2_RX_BUF_SIZE  128
#define UART3_RX_BUF_SIZE  256  /**< IMU 数据量大, 需要更大缓冲 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
TB6612_HandleTypeDef htb;
Encoder_HandleTypeDef enc_left;
Encoder_HandleTypeDef enc_right;
PID_Config pid_left_config;
PID_Config pid_right_config;
PID_Controller pid_left_controller;
PID_Controller pid_right_controller;

/* ── 通信系统 ── */
Command_Buffer       cmd_buf;            /**< 循环缓冲区 + 帧解析器         */
Protocol_Packet      rx_packet;          /**< 解析后的指令包                */
Chassis_HandleTypeDef chassis;           /**< 底盘控制句柄                  */

/* ── DMA 接收 ── */
volatile uint8_t  uart2_rx_dma_buf[UART2_RX_BUF_SIZE]; /**< DMA目标缓冲区   */
volatile uint8_t  uart2_rx_idle_flag;                   /**< IDLE中断标志   */
volatile uint16_t uart2_rx_prev_count;                  /**< DMA上一次剩余计数 */

/* ── USART3 IMU DMA 接收 ── */
volatile uint8_t  uart3_rx_dma_buf[UART3_RX_BUF_SIZE]; /**< IMU DMA目标缓冲  */
volatile uint8_t  uart3_rx_idle_flag;                   /**< USART3 IDLE标志  */
volatile uint16_t uart3_rx_prev_count;                  /**< DMA上一次剩余计数 */

/* ── 控制标志 ── */
volatile uint8_t pid_update_flag;

/* ── 应答帧发送缓冲区 ── */
uint8_t tx_resp_buf[PROTOCOL_RESPONSE_MAX_LEN];

/* ── IMU / 里程计 / INS ── */
IMU_Data  imu_data;           /**< IMU 解析数据          */
Odometry  odom;               /**< 编码器里程计          */
INS       ins;                /**< 惯性导航融合结果      */
uint32_t  last_debug_print;   /**< 上次调试打印tick      */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

/**
 * @brief 应答帧发送回调 (传给Chassis层)
 *
 * 使用 DMA 发送应答帧。发送前等待上一次DMA发送完成。
 */
static void chassis_send_callback(const uint8_t *data, uint16_t length) {
    if (data == NULL || length == 0) return;
    if (length > PROTOCOL_RESPONSE_MAX_LEN) return;

    /* 等待上一次DMA发送完成 */
    while (HAL_DMA_GetState(huart2.hdmatx) != HAL_DMA_STATE_READY) {
        /* 超时保护: 如果DMA卡死，强制中止 (不应发生) */
    }

    /* 先拷贝到全局缓冲区，再启动DMA发送。
     * 因为调用者的 data 可能是栈上局部变量（Chassis_ProcessCommand 中的 resp_buf），
     * DMA 异步发送期间如果函数返回、栈被回收，DMA 就会发送随机数据。 */
    memcpy(tx_resp_buf, data, length);
    HAL_UART_Transmit_DMA(&huart2, tx_resp_buf, length);
}

/**
 * @brief 检查 USART2 是否有新数据到达，写入命令缓冲区
 *
 * 在 USART2 IDLE 中断中设置标志位后，在主循环中调用此函数。
 */
static void uart2_process_rx(void) {
    if (!uart2_rx_idle_flag) return;
    uart2_rx_idle_flag = 0;

    /*
     * 计算本次DMA接收的字节数。
     * DMA 设置为 NORMAL 模式，在 IDLE 中断后重新启动。
     *
     * DMA的CNDTR寄存器记录剩余传输次数：
     *   received = UART2_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart2.hdmarx)
     * 但需要处理DMA计数器在传输过程中的情况。
     */

    uint16_t rx_count;
    uint16_t current_ndtr = __HAL_DMA_GET_COUNTER(huart2.hdmarx);

    if (current_ndtr <= uart2_rx_prev_count) {
        /* 正常情况: DMA向前推进 (NDTR递减) */
        rx_count = uart2_rx_prev_count - current_ndtr;
    } else {
        /* DMA 重新启动后 NDTR 回到初始值 */
        rx_count = (UART2_RX_BUF_SIZE - current_ndtr) + uart2_rx_prev_count;
    }

    uart2_rx_prev_count = current_ndtr;

    if (rx_count > 0 && rx_count <= UART2_RX_BUF_SIZE) {
        /* ── 调试: USART2 收到的原始数据通过 USART1 回显 ── */
        HAL_UART_Transmit(&huart1, (uint8_t *)uart2_rx_dma_buf, rx_count, HAL_MAX_DELAY);

        Command_Write(&cmd_buf, (const uint8_t *)uart2_rx_dma_buf, rx_count);
    }

    /*
     * 重新启动 DMA 接收。
     * 注意: huart2.hdmarx->Instance->CNDTR = UART2_RX_BUF_SIZE
     * __HAL_DMA_SET_COUNTER 和 HAL_UART_Receive_DMA 都可以。
     * 由于 STM32F1 HAL 的 HAL_UART_Receive_DMA 会先 Abort 再 Start，
     * 使用底层方式更快:
     */
    huart2.hdmarx->Instance->CCR &= ~DMA_CCR_EN;          /* 禁用DMA通道 */
    huart2.hdmarx->Instance->CNDTR = UART2_RX_BUF_SIZE;    /* 重置计数 */
    huart2.hdmarx->Instance->CCR |= DMA_CCR_EN;           /* 重新启用 */
    uart2_rx_prev_count = UART2_RX_BUF_SIZE;
}

/**
 * @brief 检查 USART3 (IMU) 是否有新数据到达，送入IMU解析器
 *
 * 在 USART3 IDLE 中断中设置标志位后，在主循环中调用此函数。
 * IMU 数据量大 (约 4×100Hz×11B = 4400 B/s), 使用更大的DMA缓冲 (256B)。
 */
static void uart3_process_rx(void) {
    if (!uart3_rx_idle_flag) return;
    uart3_rx_idle_flag = 0;

    uint16_t rx_count;
    uint16_t current_ndtr = __HAL_DMA_GET_COUNTER(huart3.hdmarx);

    if (current_ndtr <= uart3_rx_prev_count) {
        rx_count = uart3_rx_prev_count - current_ndtr;
    } else {
        rx_count = (UART3_RX_BUF_SIZE - current_ndtr) + uart3_rx_prev_count;
    }

    uart3_rx_prev_count = current_ndtr;

    if (rx_count > 0 && rx_count <= UART3_RX_BUF_SIZE) {
        /* 送入IMU解析器 (解析函数内部维护状态, 自动帧同步) */
        IMU_ParseBuffer(&imu_data, (const uint8_t *)uart3_rx_dma_buf, rx_count);
    }

    /* 重新启动 DMA 接收 */
    huart3.hdmarx->Instance->CCR &= ~DMA_CCR_EN;
    huart3.hdmarx->Instance->CNDTR = UART3_RX_BUF_SIZE;
    huart3.hdmarx->Instance->CCR |= DMA_CCR_EN;
    uart3_rx_prev_count = UART3_RX_BUF_SIZE;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  /* ── 硬件初始化 ── */
  HAL_TIM_Base_Start_IT(&htim4);

  TB6612_Init(&htb, &htim3, TIM_CHANNEL_1, TIM_CHANNEL_2,
               GPIOB, GPIO_PIN_12, GPIOB, GPIO_PIN_13,
               GPIOB, GPIO_PIN_14, GPIOB, GPIO_PIN_15,
               GPIOA, GPIO_PIN_10);
  TB6612_Start(&htb);

  Encoder_Init_Start(&enc_left, &htim1);
  Encoder_Init_Start(&enc_right, &htim2);

  PID_Config_SetPositionalDefaults(&pid_left_config);
  PID_Config_SetPositionalDefaults(&pid_right_config);
  PID_Init(&pid_left_controller, 0.5f, 0.3f, 0.1f, 100, -100);
  PID_Init(&pid_right_controller, 0.5f, 0.3f, 0.1f, 100, -100);
  PID_SetTarget(&pid_left_controller, 0);
  PID_SetTarget(&pid_right_controller, 0);

  /* ── 通信系统初始化 ── */
  Command_Init(&cmd_buf);

  Chassis_Init(&chassis, &htb, &enc_left, &enc_right,
               &pid_left_controller, &pid_right_controller);
  Chassis_BindSensors(&chassis, &odom, &ins);  /* 运动规划需要里程计+INS */
  Chassis_Enable(&chassis);

  /* ── DMA 接收初始化 ──
   * 启动 USART2 DMA 循环接收 + IDLE中断
   *
   * 注意: STM32F1 使用 USART_CR1_IDLEIE 使能 IDLE 中断。
   * 需要在 usart.c 的 MX_USART2_UART_Init 之后手动使能。
   */
  uart2_rx_prev_count = UART2_RX_BUF_SIZE;
  uart2_rx_idle_flag  = 0;
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
  HAL_UART_Receive_DMA(&huart2, (uint8_t *)uart2_rx_dma_buf, UART2_RX_BUF_SIZE);

  /* ── USART3 DMA+IDLE 接收初始化 (IMU传感器) ── */
  uart3_rx_prev_count = UART3_RX_BUF_SIZE;
  uart3_rx_idle_flag  = 0;
  __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);
  HAL_UART_Receive_DMA(&huart3, (uint8_t *)uart3_rx_dma_buf, UART3_RX_BUF_SIZE);

  /* ── IMU / 里程计 / INS 初始化 ── */
  IMU_Init(&imu_data);
  Odometry_Init(&odom);
  INS_Init(&ins);
  /* 6轴IMU: 不需要对齐 — INS_UpdateIMU 在线估计陀螺仪零偏 */
  last_debug_print = HAL_GetTick();

  printf("=== ACT_V5.1 Chassis Ready ===\r\n");
  printf("USART2 DMA+IDLE RX started (CMD protocol)\r\n");
  printf("USART3 DMA+IDLE RX started (IMU sensor)\r\n");
  printf("Protocol: 0xAA LEN CMD DATA... CHKSUM\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {

    /* ── 第1步: UART2 DMA接收数据处理 (上位机指令) ── */
    uart2_process_rx();

    /* ── 第2步: UART3 DMA接收数据处理 (IMU传感器) ── */
    uart3_process_rx();

    /* ── 第3步: IMU 数据 → INS 零偏估计 (异步, 约 100Hz) ──
     *
     * 6轴IMU: 陀螺仪 gz 低通滤波 + 零偏在线估计
     * INS_Predict 使用补偿后的陀螺仪积分做航位推算
     */
    if (imu_data.gyro_updated) {
      INS_UpdateIMU(&ins, &imu_data);
      IMU_ClearFlags(&imu_data);
    }

    /* ── 第4步: 帧解析 + 指令处理 ── */
    {
      uint8_t frame_buf[PROTOCOL_MAX_DATA_LEN + 1];  /* CMD + DATA */
      uint16_t content_len = Command_GetFrame(&cmd_buf, frame_buf, sizeof(frame_buf));

      if (content_len > 0) {
        Protocol_Error err = Protocol_Parse(frame_buf, content_len, &rx_packet);

        if (err == ERR_NONE) {
          /* 指令解析成功，分发处理 */
          Chassis_ProcessCommand(&chassis, &rx_packet, chassis_send_callback);
        } else {
          /* 指令解析失败，发送NACK */
          Protocol_Cmd failed_cmd = (content_len > 0) ? (Protocol_Cmd)frame_buf[0]
                                                      : (Protocol_Cmd)0x00;
          uint16_t nack_len = Protocol_EncodeNack(failed_cmd, err,
                                                  tx_resp_buf, sizeof(tx_resp_buf));
          chassis_send_callback(tx_resp_buf, nack_len);
        }
      }
    }

    /* ── 第5步: PID 控制更新 + 里程计+INS 预测 (10ms) ── */
    if (pid_update_flag) {
      pid_update_flag = 0;

      /* 编码器已在 TIM4 ISR 中调用 Encoder_Update */

      /* 里程计更新: 计算 ds 和 dtheta */
      Odometry_Update(&odom,
                      Encoder_GetCount(&enc_left),
                      Encoder_GetCount(&enc_right));

      /* INS 预测: 用里程计增量 + INS 自身航向 做航位推算 */
      INS_Predict(&ins, &odom);

      /* PID 速度环控制 (含运动规划自动完成检测) */
      Chassis_ControlUpdate(&chassis);

      /* 发送运动完成通知 (MOVE_DONE) */
      Chassis_SendPendingNotification(&chassis, chassis_send_callback);
    }

    /* ── 第6步: 通信看门狗检查 ── */
    Chassis_WatchdogCheck(&chassis, HAL_GetTick());

    /* ── 第7步: 调试输出 (每 500ms 打印一次) ── */
    {
      uint32_t now = HAL_GetTick();
      if (now - last_debug_print >= 500) {
        last_debug_print = now;

        /*
         * 坐标系说明 (上电坐标系, 相对坐标):
         *   x, y:  上电点为原点 (m)
         *   yaw:   航向角, 0°=上电朝向, 范围[0,360)
         *   v:     线速度 (m/s)
         *   w:     角速度 (°/s, 正值=左转, 陀螺仪补偿后)
         *   bias:  陀螺仪Z轴零偏估计 (°/s)
         */

        /* ── INS 融合结果 (核心) ── */
        printf("[INS]  x:%.3f y:%.3f yaw:%.1f° "
               "v:%.3fm/s bias:%.2f°/s\r\n",
               ins.pose.x, ins.pose.y,
               INS_GetYawDeg(&ins),
               INS_GetLinearVel(&ins),
               INS_GetGyroBias(&ins) * 180.0f / 3.14159265f);

        /* ── 里程计增量 (小车体坐标系) ── */
        printf("[ODOM] ds:%.4fm dtheta:%.2f° dist:%.3fm "
               "vL:%.3f vR:%.3fm/s\r\n",
               odom.delta.ds,
               odom.delta.dtheta * 180.0f / 3.14159265f,
               Odometry_GetTotalDistance(&odom),
               odom.velocity.left_wheel,
               odom.velocity.right_wheel);

        /* ── IMU 原始数据 ── */
        printf("[IMU]  gyro_raw:%.1f,%.1f,%.1f°/s "
               "gyro_filt:%.2f°/s "
               "accel:%.2f,%.2f,%.2fm/s²\r\n",
               imu_data.gyro.gx, imu_data.gyro.gy, imu_data.gyro.gz,
               ins.gyro_filtered * 180.0f / 3.14159265f,
               imu_data.accel.ax, imu_data.accel.ay, imu_data.accel.az);

        /* ── 帧统计 ── */
        printf("[STAT] IMU frames:%lu err:%lu "
               "pred:%lu imu:%lu\r\n\r\n",
               (unsigned long)imu_data.frame_count,
               (unsigned long)imu_data.checksum_err_count,
               (unsigned long)ins.update_count,
               (unsigned long)ins.imu_update_count);
      }
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {

  if (htim->Instance == TIM4) {
    Encoder_Update(&enc_left);
    Encoder_Update(&enc_right);
    pid_update_flag = 1;
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

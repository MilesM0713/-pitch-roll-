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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "servo.h"
#include "imu.h"
#include "pid.h"
#include "uart_cmd.h"
#include <math.h>
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* 目标方向向量（世界坐标系），默认竖直向上，可通过 USART1 命令更新 */
static float target_x = 1.0f;
static float target_y = 0.0f;
static float target_z = 2.0f;

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static uint8_t imu_rx_byte;   // USART3 中断接收缓冲

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_TIM3_Init();
  MX_USART3_UART_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  Servo_Init();     // 开启PWM输出 CH1 (pitch 舵机，绕世界Y轴)
  Servo2_Init();    // 开启PWM输出 CH2 (roll  舵机，绕世界X轴)
  Servo_SetAngle(90);   // 回中位
  Servo2_SetAngle(90);  // 回中位
  IMU_Init(&huart3);                                      // 初始化 IMU 解析器
  UartCmd_Init(&huart1);                                  // 初始化 USART1 命令收发（DMA TX + 中断 RX）
  Gimbal_Init();                                            // 提前初始化 PID，防止目标先于 IMU 到达时 PID_Reset 操作未初始化的结构体
  // 启动 USART3 中断接收（单字节）
  HAL_UART_Receive_IT(&huart3, &imu_rx_byte, 1);
  IMU_Data_t imu;
  uint32_t last_tick = HAL_GetTick();   // 用于 PID 的 dt 计算

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    IMU_Parse();        // USART3：解析 IMU 数据帧
    UartCmd_ParseLine(); // USART1：解析目标朝向命令

    /* 检查是否有新的目标朝向命令 */
    Target_t tgt;
    if (UartCmd_GetTarget(&tgt)) {
        target_x = tgt.x;
        target_y = tgt.y;
        target_z = tgt.z;
        PID_Reset(Gimbal_GetRollPID());   // 切换目标时清零积分
        PID_Reset(Gimbal_GetPitchPID());
        Gimbal_ResetHysteresis();         // 重置滞回状态，防止输出旧舵机角度

        /* USART2 打印收到的目标位置 */
        char buf[64];
        int len = snprintf(buf, sizeof(buf),
                          "[TGT] X:%.2f Y:%.2f Z:%.2f\r\n",
                          tgt.x, tgt.y, tgt.z);
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 100);
    }

    if (IMU_GetData(&imu)) {         // 有新 IMU 数据
      // 通过 USART1 DMA 非阻塞打印 IMU 数据
      UartCmd_Printf("R%.1f P%.1f Y%.1f T%.2f %.2f %.2f\r\n",
                     imu.roll, imu.pitch, imu.yaw,
                     target_x, target_y, target_z);

      // ── PID 云台自稳：驱动 Z 轴指向目标向量 ──
      uint32_t now = HAL_GetTick();
      float dt = (now - last_tick) / 1000.0f;
      last_tick = now;

      uint8_t roll_servo, pitch_servo;
      Gimbal_Stabilize(target_x, target_y, target_z,
                       imu.roll, imu.pitch, imu.yaw, dt,
                       &roll_servo, &pitch_servo);

      // 输出到舵机
      Servo_SetAngle(pitch_servo);   // CH1 — pitch 舵机（绕世界Y轴）
      Servo2_SetAngle(roll_servo);   // CH2 — roll  舵机（绕世界X轴）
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

// 中断回调：分发到各模块的接收处理
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART3) {
        IMU_RxCallback(imu_rx_byte);
        HAL_UART_Receive_IT(&huart3, &imu_rx_byte, 1);
    }
    if (huart->Instance == USART1) {
        UartCmd_RxCallback();  // 字节已在模块内部的 rx_byte 中
    }
}

// 错误回调：串口出错后重新启动接收
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART3) {
        HAL_UART_Receive_IT(&huart3, &imu_rx_byte, 1);
    }
    if (huart->Instance == USART1) {
        UartCmd_RxErrorCallback();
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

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
#include "i2c.h"
#include "rtc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include "drv8833.h"
//#include "jy61p.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// 串口接收缓冲区
uint8_t rx_buffer[32];
uint8_t rx_index = 0;
uint8_t rx_byte;
uint8_t data_ready = 0;

// 电机控制参数
float left_speed = 0.0f;
float right_speed = 0.0f;
float base_speed = 0.0f;
float diff_speed = 0.0f;
uint8_t control_mode = 0;  // 0=独立控制, 1=差速控制
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void ProcessSerialCommand(uint8_t *data, uint8_t len);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch) {
  HAL_UART_Transmit(&huart1, (uint8_t*)&ch, 1, 100);
  return ch;
}

// 定时器回调函数 - PID控制循环
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM3) {
    DRV8833_PID_ControlLoop();
  }
}

// 串口接收中断回调函数
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    if (rx_byte == '\n' || rx_byte == '\r') {
      if (rx_index > 0) {
        rx_buffer[rx_index] = '\0';
        data_ready = 1;
      }
    } else if (rx_index < sizeof(rx_buffer) - 1) {
      rx_buffer[rx_index++] = rx_byte;
    }
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}

// 处理串口命令
void ProcessSerialCommand(uint8_t *data, uint8_t len) {
  char cmd = data[0];
  float value = 0.0f;
  
  if (len > 1) {
    value = atof((char*)&data[1]);
  }
  
  switch (cmd) {
    case 'L':  // 设置左轮速度: L50, L-30
    case 'l':
      left_speed = value;
      control_mode = 0;
      DRV8833_SetLeftSpeed(left_speed);
      printf("[OK] 左轮速度设置为: %.1f%%\r\n", left_speed);
      break;
      
    case 'R':  // 设置右轮速度: R50, R-30
    case 'r':
      right_speed = value;
      control_mode = 0;
      DRV8833_SetRightSpeed(right_speed);
      printf("[OK] 右轮速度设置为: %.1f%%\r\n", right_speed);
      break;
      
    case 'B':  // 设置基础速度: B50
    case 'b':
      base_speed = value;
      control_mode = 1;
      DRV8833_SetDifferential(base_speed, diff_speed);
      printf("[OK] 基础速度设置为: %.1f%%\r\n", base_speed);
      break;
      
    case 'D':  // 设置差速: D20, D-20
    case 'd':
      diff_speed = value;
      control_mode = 1;
      DRV8833_SetDifferential(base_speed, diff_speed);
      printf("[OK] 差速设置为: %.1f%%\r\n", diff_speed);
      break;
      
    case 'S':  // 停止所有电机
    case 's':
      left_speed = 0;
      right_speed = 0;
      base_speed = 0;
      diff_speed = 0;
      DRV8833_SetLeftSpeed(0);
      DRV8833_SetRightSpeed(0);
      printf("[OK] 电机已停止\r\n");
      break;
      
    case 'T':  // 变速测试
    case 't':
      printf("\r\n[开始变速测试]\r\n");
      printf("将依次测试: 20%% -> 40%% -> 60%% -> 40%% -> 20%% -> 0%%\r\n");
      printf("每个速度持续3秒\r\n\r\n");
      
      // 测试 20%
      printf("[1/6] 设置速度: 20%%\r\n");
      DRV8833_SetDifferential(20.0f, 0.0f);
      for(int i = 0; i < 6; i++) {
        printf("左轮: %.2f RPM, 右轮: %.2f RPM\r\n", DRV8833_GetLeftRPM(), DRV8833_GetRightRPM());
        HAL_Delay(500);
      }
      
      // 测试 40%
      printf("[2/6] 设置速度: 40%%\r\n");
      DRV8833_SetDifferential(40.0f, 0.0f);
      for(int i = 0; i < 6; i++) {
        printf("左轮: %.2f RPM, 右轮: %.2f RPM\r\n", DRV8833_GetLeftRPM(), DRV8833_GetRightRPM());
        HAL_Delay(500);
      }
      
      // 测试 60%
      printf("[3/6] 设置速度: 60%%\r\n");
      DRV8833_SetDifferential(60.0f, 0.0f);
      for(int i = 0; i < 6; i++) {
        printf("左轮: %.2f RPM, 右轮: %.2f RPM\r\n", DRV8833_GetLeftRPM(), DRV8833_GetRightRPM());
        HAL_Delay(500);
      }
      
      // 测试 40%
      printf("[4/6] 设置速度: 40%%\r\n");
      DRV8833_SetDifferential(40.0f, 0.0f);
      for(int i = 0; i < 6; i++) {
        printf("左轮: %.2f RPM, 右轮: %.2f RPM\r\n", DRV8833_GetLeftRPM(), DRV8833_GetRightRPM());
        HAL_Delay(500);
      }
      
      // 测试 20%
      printf("[5/6] 设置速度: 20%%\r\n");
      DRV8833_SetDifferential(20.0f, 0.0f);
      for(int i = 0; i < 6; i++) {
        printf("左轮: %.2f RPM, 右轮: %.2f RPM\r\n", DRV8833_GetLeftRPM(), DRV8833_GetRightRPM());
        HAL_Delay(500);
      }
      
      // 停止
      printf("[6/6] 停止\r\n");
      DRV8833_SetDifferential(0.0f, 0.0f);
      for(int i = 0; i < 6; i++) {
        printf("左轮: %.2f RPM, 右轮: %.2f RPM\r\n", DRV8833_GetLeftRPM(), DRV8833_GetRightRPM());
        HAL_Delay(500);
      }
      
      printf("\r\n[变速测试完成]\r\n\r\n");
      break;
      
    case 'H':  // 帮助信息
    case 'h':
      printf("\r\n========== 命令帮助 ==========\r\n");
      printf("L<value>  - 设置左轮速度 (例: L50, L-30)\r\n");
      printf("R<value>  - 设置右轮速度 (例: R50, R-30)\r\n");
      printf("B<value>  - 设置基础速度 (例: B50)\r\n");
      printf("D<value>  - 设置差速 (例: D20, D-20)\r\n");
      printf("T         - 变速测试 (20%%->40%%->60%%->40%%->20%%->0%%)\r\n");
      printf("S         - 停止所有电机\r\n");
      printf("H         - 显示帮助信息\r\n");
      printf("==============================\r\n\r\n");
      break;
      
    default:
      printf("[错误] 未知命令: %c (发送H查看帮助)\r\n", cmd);
      break;
  }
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
  MX_USART1_UART_Init();
  MX_RTC_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  // 初始化DRV8833（内部包含PID、滤波器、编码器等初始化）
  DRV8833_Init();
  
  // 设置编码器方向（根据实际安装调整）
  // DRV8833_SetEncoderDirection(MOTOR_LEFT, -1);   // 左轮编码器反向（如需要）
  DRV8833_SetEncoderDirection(MOTOR_RIGHT, -1);  // 右轮编码器反向
  
  printf("\r\n========================================\r\n");
  printf("编码器方向设置完成\r\n");
  printf("========================================\r\n\r\n");

  // 启动定时器中断（PID控制循环）
  HAL_TIM_Base_Start_IT(&htim3);
  
  // 启动串口接收中断
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  
  printf("\r\n========================================\r\n");
  printf("DRV8833 双电机驱动测试程序\r\n");
  printf("========================================\r\n");
  printf("串口命令控制模式\r\n");
  printf("发送H查看帮助信息\r\n");
  printf("========================================\r\n\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // 处理串口命令
    if (data_ready) {
      ProcessSerialCommand(rx_buffer, rx_index);
      rx_index = 0;
      data_ready = 0;
    }
    
    // 实时状态输出（每500ms）
    printf("\r\n【实时状态】");
    if (control_mode == 0) {
      printf("(独立控制模式)");
    } else {
      printf("(差速控制模式: 基础=%.1f%%, 差速=%.1f%%)", base_speed, diff_speed);
    }
    printf("\r\n");
    
    printf("左轮: 实际=%.2f RPM, 目标=%.1f%%, PWM=%.0f\r\n",
           DRV8833_GetLeftRPM(), DRV8833_GetLeftTargetSpeed(), DRV8833_GetLeftPWMOutput());
    printf("右轮: 实际=%.2f RPM, 目标=%.1f%%, PWM=%.0f\r\n",
           DRV8833_GetRightRPM(), DRV8833_GetRightTargetSpeed(), DRV8833_GetRightPWMOutput());
    printf("----------------------------------------\r\n");
    
    HAL_Delay(500);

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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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

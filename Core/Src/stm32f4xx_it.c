/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "stm32f4xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "jy61p.h"
#include "calibrate.h"
#include "gray_sensor.h"
#include "steering.h"
#include "drv8833.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles TIM3 global interrupt.
  */
void TIM3_IRQHandler(void)
{
  /* USER CODE BEGIN TIM3_IRQn 0 */
  HAL_TIM_IRQHandler(&htim3);
  
  Calib_Tick10ms();

  // 丢线计时和自动停车相关静态变量
  static uint8_t  lost_counter = 0;       // 丢线计时器（单位：10ms）
  static uint8_t  auto_stopped = 0;       // 自动停车标志：1=已自动停车，0=正常
  #define LOST_TIMEOUT  10                // 丢线超时阈值：40次 × 10ms = 0.4秒
  
  // 启动阶段计时相关静态变量
  static uint16_t startup_counter = 0;   // 启动阶段计时器（单位：10ms）
  static uint8_t  startup_phase = 0;     // 启动阶段标志：0=未开始，1=进行中，2=已完成
  #define STARTUP_RAMP_TIME   20         // 变加速时间：20次 × 10ms = 0.2秒
  #define STARTUP_TOTAL_TIME  100        // 整体加速时间：100次 × 10ms = 1秒
  #define STARTUP_MAX_SPEED   95.0f      // 最终目标速度：90%

  if (g_ready)
  {
    // ========== 启动阶段处理：前0.5秒以90%速度前进 ==========
    if (startup_phase == 0)
    {
      // 首次进入运行状态，开始启动阶段
      startup_phase = 1;
      startup_counter = 0;
    }
    
    if (startup_phase == 1)
    {
      startup_counter++;
      static int8_t startup_turn_dir = 0;  // 启动阶段转向方向
      
      // 计算当前基础速度（变加速）
      float current_speed;
      if (startup_counter <= STARTUP_RAMP_TIME)
      {
        // 变加速阶段（0~0.2秒）：从0线性加速到目标速度
        current_speed = STARTUP_MAX_SPEED * (float)startup_counter / (float)STARTUP_RAMP_TIME;
      }
      else
      {
        // 恒速阶段（0.2秒后）：保持目标速度
        current_speed = STARTUP_MAX_SPEED;
      }
      
      // 启动阶段：以变加速基础速度进行巡线
      // 有线时执行巡线控制
      if (g_digital != 0x00 && g_digital != 0xFF)
      {
        // 有线：偏航量归一化
        g_error = (float)g_offset * 0.04268f;
        Steering_Control(g_error);
        
        // 记录转向方向
        if (g_turn > 10.0f) startup_turn_dir = +1;
        else if (g_turn < -10.0f) startup_turn_dir = -1;
        
        // 在启动阶段，用变加速基础速度 + 差速控制
        DRV8833_SetDifferential(current_speed, g_turn);
      }
      else if (g_digital == 0x00)
      {
        // 全白，丢线：固定差速强制转向
        float force_turn = 40.0f * (float)startup_turn_dir;
        if (force_turn > 50.0f) force_turn = 50.0f;
        if (force_turn < -50.0f) force_turn = -50.0f;
        g_turn = force_turn;
        DRV8833_SetDifferential(current_speed, force_turn);
      }
      else
      {
        // 全黑：保持当前速度前进
        DRV8833_SetLeftSpeed(current_speed);
        DRV8833_SetRightSpeed(current_speed);
      }
      
      if (startup_counter >= STARTUP_TOTAL_TIME)
      {
        // 启动阶段结束，进入正常巡线
        startup_phase = 2;
        printf("[Startup] 1s acceleration done, entering normal line follow\r\n");
      }
      // 启动阶段跳过后续巡线逻辑
      goto skip_line_follow;
    }
    
    // 有新的传感器数据帧时，更新偏移量和数字量
    if (g_gray_ready == 1)
    {
      g_gray_ready = 0;
    }
    
    // ========== 全黑停车判断 ==========
    // 0=白，1=黑。0xFF = 所有探头都在黑线上（全黑）
    if (g_digital == 0xFF)
    {
      lost_counter++;
      if (lost_counter >= LOST_TIMEOUT && auto_stopped == 0)
      {
        // 连续全黑超过0.4秒，自动停车
        auto_stopped = 1;
        g_error = 0.0f;
        g_turn = 0.0f;
        DRV8833_SetLeftSpeed(0.0f);
        DRV8833_SetRightSpeed(0.0f);
        printf("[AutoStop] All black for 0.4s, stopping\r\n");
      }
    }
    else
    {
      // 不全黑，清零计时器和停车标志
      lost_counter = 0;
      auto_stopped = 0;
    }
    
    // 如果未自动停车，正常执行巡线控制
    if (auto_stopped == 0)
    {
      static int8_t turn_direction = 0;
      
      // 有线：不全白（至少一个探头看到黑线）
      if (g_digital != 0x00)
      {
        // 有线：偏航量归一化
        g_error = (float)g_offset * 0.04268f;
        Steering_Control(g_error);
        
        // 记录转向方向
        if (g_turn > 10.0f) turn_direction = +1;
        else if (g_turn < -10.0f) turn_direction = -1;
      }
      else
      {
        // 全白，丢线：固定差速强制转向
        float force_turn = 40.0f * (float)turn_direction;
        if (force_turn > 50.0f) force_turn = 50.0f;
        if (force_turn < -50.0f) force_turn = -50.0f;
        g_turn = force_turn;
        DRV8833_SetDifferential(STEER_BASE, force_turn);
      }
    }
    else
    {
      // 自动停车状态：保持电机停止，持续检查是否重新检测到线
      // （黑线恢复时已在上面清零 lost_counter 和 auto_stopped）
    }
    
    skip_line_follow:;  // 启动阶段跳转标签
  }
  else
  {
    // 未就绪，停止电机
    g_error = 0.0f;
    g_turn = 0.0f;
    DRV8833_SetLeftSpeed(0.0f);
    DRV8833_SetRightSpeed(0.0f);
    lost_counter = 0;
    auto_stopped = 0;
    // 重置启动阶段状态
    startup_counter = 0;
    startup_phase = 0;
  }
  
  DRV8833_PID_ControlLoop();
  /* USER CODE END TIM3_IRQn 0 */
  /* USER CODE BEGIN TIM3_IRQn 1 */

  /* USER CODE END TIM3_IRQn 1 */
}

/**
  * @brief This function handles USART1 global interrupt.
  */
void USART1_IRQHandler(void)
{
  /* USER CODE BEGIN USART1_IRQn 0 */

  /* USER CODE END USART1_IRQn 0 */
  HAL_UART_IRQHandler(&huart1);
  /* USER CODE BEGIN USART1_IRQn 1 */

  /* USER CODE END USART1_IRQn 1 */
}

/**
  * @brief This function handles USART2 global interrupt.
  */
void USART2_IRQHandler(void)
{
  /* USER CODE BEGIN USART2_IRQn 0 */

  /* USER CODE END USART2_IRQn 0 */
  HAL_UART_IRQHandler(&huart2);
  /* USER CODE BEGIN USART2_IRQn 1 */

  /* USER CODE END USART2_IRQn 1 */
}

/**
  * @brief This function handles USART3 global interrupt.
  */
void USART3_IRQHandler(void)
{
  /* USER CODE BEGIN USART3_IRQn 0 */

  /* USER CODE END USART3_IRQn 0 */
  HAL_UART_IRQHandler(&huart3);
  /* USER CODE BEGIN USART3_IRQn 1 */

  /* USER CODE END USART3_IRQn 1 */
}

/* USER CODE BEGIN 1 */
// JY61P陀螺仪串口接收缓冲区（USART2）
uint8_t jy61p_rx_byte = 0;

/* USER CODE END 1 */

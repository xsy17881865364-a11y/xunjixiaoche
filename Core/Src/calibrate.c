/**
  ******************************************************************************
  * @file    calibrate.c
  * @brief   按钮控制、LED状态机、启动倒计时模块实现
  ******************************************************************************
  */

#include "calibrate.h"
#include "main.h"
#include <stdio.h>

/* ==================== 全局启动标志 ==================== */

// 启动就绪标志：1 = 倒计时结束，小车可以开始巡线，0 = 未就绪
uint8_t  g_ready = 0;

/* ==================== 校准状态机静态变量 ==================== */

static CalibState_TypeDef state = STATE_IDLE;
static uint16_t pre_start_timer = 0;   // 倒计时计数器
static uint16_t blink_timer = 0;       // 闪烁计时器
static uint8_t  last_button = 0;       // 上一周期按钮电平
static uint16_t press_cnt = 0;         // 按钮持续按下的周期数（用于长按计时）
static uint8_t  long_press_done = 0;   // 本次长按是否已触发（防止重复触发）


/* ==================== 按钮接口函数实现 ==================== */

/**
 * @brief 读取按钮当前电平（纯函数，不依赖全局变量）
 * @return 1=按下（高电平），0=松开（低电平）
 */
uint8_t Button_Read(void)
{
    // PA0: 按钮，下拉输入，按下为高电平
    return HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
}

/* ==================== LED接口函数实现 ==================== */

/**
 * @brief LED点亮（纯函数）
 * @note PA4输出高电平
 */
void LED_On(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
}

/**
 * @brief LED熄灭（纯函数）
 * @note PA4输出低电平
 */
void LED_Off(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
}

/**
 * @brief LED翻转（纯函数）
 * @note PA4电平翻转
 */
void LED_Toggle(void)
{
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_4);
}

/* ==================== 校准模块接口函数实现 ==================== */

/**
 * @brief 校准模块初始化
 * @note 初始化所有状态变量，设状态为STATE_IDLE
 */
void Calib_Init(void)
{
    state = STATE_IDLE;
    pre_start_timer = 0;
    blink_timer = 0;
    last_button = 0;
    g_ready = 0;
    
    // LED初始熄灭
    LED_Off();
}

/**
 * @brief 校准模块周期处理（每10ms调用一次）
 * @note 在TIM3中断中调用，处理按钮检测、LED控制、倒计时逻辑
 */
void Calib_Tick10ms(void)
{
    // ========== 1. 读取按钮当前电平 ==========
    uint8_t cur = Button_Read();
    
    // ========== 2. 长按检测 ==========
    // 如果 cur == 1：press_cnt++
    // 如果 cur == 0：press_cnt = 0，long_press_done = 0
    if (cur == 1)
    {
        press_cnt++;
    }
    else
    {
        press_cnt = 0;
        long_press_done = 0;
    }
    
    // 如果 press_cnt >= LONG_PRESS_CNT 且 long_press_done == 0：
    // 触发长按事件
    if (press_cnt >= LONG_PRESS_CNT && long_press_done == 0)
    {
        if (state == STATE_RUNNING)
        {
            // 运行状态下长按，停止运行
            long_press_done = 1;
            printf("[Calib] 长按停止 -> STATE_IDLE\r\n");
            state = STATE_IDLE;
            LED_Off();
            g_ready = 0;
        }
        // 其他状态忽略长按
    }
    
    // ========== 3. 检测按钮按下（上升沿，短按） ==========
    // 如果 cur == 1 且 last_button == 0，即上升沿触发
    if (cur == 1 && last_button == 0)
    {
        if (state == STATE_IDLE)
        {
            // 从空闲进入预启动状态
            printf("[Calib] 按钮按下 -> STATE_PRE_START (倒计时2秒)\r\n");
            state = STATE_PRE_START;
            pre_start_timer = PRE_START_TIME;
            blink_timer = 0;
        }
        // STATE_RUNNING 下短按无反应（避免误触）
    }
    
    // ========== 4. STATE_PRE_START 状态处理 ==========
    if (state == STATE_PRE_START)
    {
        // 倒计时递减
        pre_start_timer--;
        
        // LED闪烁：blink_timer++，当 blink_timer >= BLINK_PERIOD 时翻转LED并归零
        blink_timer++;
        if (blink_timer >= BLINK_PERIOD)
        {
            blink_timer = 0;
            LED_Toggle();
        }
        
        // 当 pre_start_timer == 0：进入 STATE_RUNNING
        if (pre_start_timer == 0)
        {
            printf("[Calib] 倒计时结束 -> STATE_RUNNING (开始巡线)\r\n");
            state = STATE_RUNNING;
            LED_On();  // LED常亮
            g_ready = 1;
        }
    }
    
    // ========== 5. STATE_RUNNING 状态处理 ==========
    // LED保持常亮，不做其他处理
    // 长按按钮时由步骤2处理回到IDLE
    
    // ========== 6. 保存 last_button = cur ==========
    last_button = cur;
}

/**
 * @brief 获取当前校准状态
 * @return 当前校准状态
 */
CalibState_TypeDef Calib_GetState(void)
{
    return state;
}

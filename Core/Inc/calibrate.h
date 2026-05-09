/**
  ******************************************************************************
  * @file    calibrate.h
  * @brief   按钮控制、LED状态机、启动倒计时模块
  ******************************************************************************
  * @attention
  * 
  * 硬件配置：
  * - PA0: 按钮，下拉输入，按下为高电平
  * - PA4: LED，推挽输出，高电平点亮
  * - 控制周期: 10ms (TIM3中断)
  * 
  * 操作说明：
  * - 上电后处于空闲状态，LED熄灭
  * - 按一下按钮：进入预启动，LED闪烁（500ms周期），倒计时2秒
  * - 2秒后：LED常亮，小车开始巡线
  * - 运行中再按一下按钮：回到空闲状态，LED熄灭，小车停止
  * 
  ******************************************************************************
  */

#ifndef __CALIBRATE_H
#define __CALIBRATE_H

#include <stdint.h>

/* ==================== 启动常量定义 ==================== */

#define PRE_START_TIME  200   // 预启动倒计时2秒（10ms × 200 = 2000ms）
#define BLINK_PERIOD     50   // 闪烁周期500ms（10ms × 50）
#define LONG_PRESS_CNT  100   // 长按1秒（10ms × 100 = 1000ms）

/* ==================== LED状态机定义 ==================== */

// LED状态枚举
typedef enum {
    LED_STATE_OFF = 0,          // 熄灭
    LED_STATE_ON,               // 常亮
    LED_STATE_BLINK_SLOW,       // 慢闪（500ms周期）
    LED_STATE_BLINK_FAST        // 快闪（200ms周期）
} LEDState_TypeDef;

/* ==================== 全局启动标志声明 ==================== */

// 启动就绪标志：1 = 倒计时结束，小车可以开始巡线，0 = 未就绪
extern uint8_t  g_ready;

/* ==================== 校准状态机定义 ==================== */

// 校准状态枚举
typedef enum {
    STATE_IDLE = 0,      // 空闲，小车未启动，LED灭
    STATE_PRE_START,     // 预启动，倒计时2秒，LED闪烁
    STATE_RUNNING        // 运行中，LED常亮
} CalibState_TypeDef;

/* ==================== 按钮接口函数 ==================== */

/**
 * @brief 读取按钮当前电平（纯函数，不依赖全局变量）
 * @return 1=按下（高电平），0=松开（低电平）
 */
uint8_t Button_Read(void);

/* ==================== LED接口函数 ==================== */

/**
 * @brief LED点亮（纯函数）
 * @note PA4输出高电平
 */
void LED_On(void);

/**
 * @brief LED熄灭（纯函数）
 * @note PA4输出低电平
 */
void LED_Off(void);

/**
 * @brief LED翻转（纯函数）
 * @note PA4电平翻转
 */
void LED_Toggle(void);

/* ==================== 校准模块接口函数 ==================== */

/**
 * @brief 校准模块初始化
 * @note 初始化按钮状态、LED状态，设状态为STATE_IDLE
 */
void Calib_Init(void);

/**
 * @brief 校准模块周期处理（每10ms调用一次）
 * @note 在TIM3中断中调用，处理按钮检测、LED控制、倒计时逻辑
 */
void Calib_Tick10ms(void);

/**
 * @brief 获取当前校准状态
 * @return 当前校准状态
 */
CalibState_TypeDef Calib_GetState(void);

#endif /* __CALIBRATE_H */

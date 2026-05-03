/**
  ******************************************************************************
  * @file    calibrate.h
  * @brief   按钮长短按识别、LED状态机、校准采样模块
  ******************************************************************************
  * @attention
  * 
  * 硬件配置：
  * - PA0: 按钮，下拉输入，按下为高电平
  * - PA4: LED，推挽输出，高电平点亮
  * - 控制周期: 10ms (TIM3中断)
  * 
  ******************************************************************************
  */

#ifndef __CALIBRATE_H
#define __CALIBRATE_H

#include <stdint.h>

/* ==================== 校准常量定义 ==================== */

#define LONG_PRESS_CNT   100   // 长按1秒（10ms × 100）
#define SAMPLE_DURATION  200   // 采样2秒（10ms × 200）
#define BLINK_PERIOD      50   // 闪烁周期500ms（10ms × 50）

// 红外传感器数量
#define IR_SENSOR_COUNT    8

/* ==================== LED状态机定义 ==================== */

// LED状态枚举
typedef enum {
    LED_STATE_OFF = 0,          // 熄灭
    LED_STATE_ON,               // 常亮
    LED_STATE_BLINK_SLOW,       // 慢闪（500ms周期）
    LED_STATE_BLINK_FAST        // 快闪（200ms周期）
} LEDState_TypeDef;

/* ==================== 全局校准结果声明 ==================== */

// 白底校准值（各通道最小值）
extern uint16_t g_white_min[IR_SENSOR_COUNT];
// 黑线校准值（各通道最大值）
extern uint16_t g_black_max[IR_SENSOR_COUNT];
// 校准完成标志：1 = 已校准完成，0 = 未校准
extern uint8_t  g_calib_done;

/* ==================== 校准状态机定义 ==================== */

// 校准状态枚举
typedef enum {
    STATE_IDLE = 0,             // 正常运行，LED灭
    STATE_WAIT_WHITE,           // 刚进校准，LED闪烁，等第一次短按
    STATE_SAMPLING_WHITE,       // 第一次短按后，LED常亮，2秒后自动采白底
    STATE_WAIT_BLACK,           // 采完白底，LED闪烁，等第二次短按
    STATE_SAMPLING_BLACK        // 第二次短按后，LED常亮，2秒后自动采黑线
} CalibState_TypeDef;

// 按钮事件类型（保留用于兼容）
typedef enum {
    BUTTON_EVENT_NONE = 0,      // 无事件
    BUTTON_EVENT_SHORT_PRESS,   // 短按
    BUTTON_EVENT_LONG_PRESS     // 长按
} ButtonEvent_TypeDef;

/* ==================== 按钮接口函数 ==================== */

/**
 * @brief 读取按钮当前电平（纯函数，不依赖全局变量）
 * @return 1=按下（高电平），0=松开（低电平）
 */
uint8_t Button_Read(void);

/**
 * @brief 按钮状态机更新（每10ms调用一次）
 * @return 按钮事件类型
 */
ButtonEvent_TypeDef Button_Update(void);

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

/**
 * @brief 设置LED状态
 * @param state LED目标状态
 */
void LED_SetState(LEDState_TypeDef state);

/**
 * @brief LED状态机更新（每10ms调用一次）
 * @note 根据当前状态控制LED闪烁
 */
void LED_Update(void);

/**
 * @brief 获取当前LED状态
 * @return 当前LED状态
 */
LEDState_TypeDef LED_GetState(void);

/* ==================== 校准模块接口函数 ==================== */

/**
 * @brief 校准模块初始化
 * @note 初始化按钮状态、LED状态，设状态为STATE_IDLE
 */
void Calib_Init(void);

/**
 * @brief 校准模块周期处理（每10ms调用一次）
 * @param adc 8路红外原始ADC值数组
 * @note 在TIM3中断中调用，处理按钮检测、LED控制、校准逻辑
 */
void Calib_Tick10ms(uint16_t adc[8]);

/**
 * @brief 获取当前校准状态
 * @return 当前校准状态
 */
CalibState_TypeDef Calib_GetState(void);

/**
 * @brief 获取白底校准值
 * @param index 传感器索引(0-7)
 * @return 白底ADC值
 */
uint16_t Calib_GetWhiteValue(uint8_t index);

/**
 * @brief 获取黑线校准值
 * @param index 传感器索引(0-7)
 * @return 黑线ADC值
 */
uint16_t Calib_GetBlackValue(uint8_t index);

/**
 * @brief 检查校准是否完成
 * @return 1=校准完成，0=未完成
 */
uint8_t Calib_IsComplete(void);

#endif /* __CALIBRATE_H */

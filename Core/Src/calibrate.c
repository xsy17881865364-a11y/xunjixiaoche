/**
  ******************************************************************************
  * @file    calibrate.c
  * @brief   按钮长短按识别、LED状态机、校准采样模块实现
  ******************************************************************************
  */

#include "calibrate.h"
#include "main.h"
#include <stdio.h>

/* ==================== 全局校准结果 ==================== */

// 白底校准值（各通道最小值）
uint16_t g_white_min[IR_SENSOR_COUNT];
// 黑线校准值（各通道最大值）
uint16_t g_black_max[IR_SENSOR_COUNT];
// 校准完成标志：1 = 已校准完成，0 = 未校准
uint8_t  g_calib_done = 0;

/* ==================== 校准状态机静态变量 ==================== */

static CalibState_TypeDef state = STATE_IDLE;
static uint16_t press_cnt = 0;          // 当前连续按下的周期数
static uint16_t sample_timer = 0;       // 采样倒计时
static uint16_t blink_timer = 0;        // 闪烁计时器
static uint16_t sample_min[IR_SENSOR_COUNT];  // 白底采样期记录最小值
static uint16_t sample_max[IR_SENSOR_COUNT];  // 黑线采样期记录最大值
static uint8_t  last_button = 0;        // 上一周期按钮电平
static uint8_t  long_press_done = 0;    // 本次长按是否已触发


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
    press_cnt = 0;
    sample_timer = 0;
    blink_timer = 0;
    last_button = 0;
    long_press_done = 0;
    
    // 初始化校准值
    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++)
    {
        sample_min[i] = 0;
        sample_max[i] = 0;
        g_white_min[i] = 0;
        g_black_max[i] = 0;
    }
    g_calib_done = 0;
    
    // LED初始熄灭
    LED_Off();
}

/**
 * @brief 校准模块周期处理（每10ms调用一次）
 * @param adc 8路红外原始ADC值数组
 * @note 在TIM3中断中调用，处理按钮检测、LED控制、校准逻辑
 */
void Calib_Tick10ms(uint16_t adc[8])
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
    // long_press_done = 1
    // 如果当前不是 STATE_IDLE → 放弃校准，回 STATE_IDLE，LED 灭
    // 如果当前是 STATE_IDLE → 进入 STATE_WAIT_WHITE，blink_timer = 0
    if (press_cnt >= LONG_PRESS_CNT && long_press_done == 0)
    {
        long_press_done = 1;
        
        if (state != STATE_IDLE)
        {
            // 放弃校准，回 STATE_IDLE，LED 灭
            printf("[Calib] 长按取消校准 -> STATE_IDLE\r\n");
            state = STATE_IDLE;
            LED_Off();
        }
        else
        {
            // 进入校准状态
            printf("[Calib] 长按进入校准 -> STATE_WAIT_WHITE\r\n");
            state = STATE_WAIT_WHITE;
            blink_timer = 0;
        }
    }
    
    // ========== 3. 短按检测 ==========
    // 如果 cur == 1 && last_button == 0：记录短按事件为 short_press = 1
    // （即上升沿触发，在10ms周期天然消抖）
    uint8_t short_press = 0;
    if (cur == 1 && last_button == 0)
    {
        short_press = 1;
    }
    
    // 如果 short_press == 1：
    // 在 STATE_WAIT_WHITE → 进入 STATE_SAMPLING_WHITE，LED 常亮，sample_timer = SAMPLE_DURATION，初始化 sample_min[8] 为 4095
    // 在 STATE_WAIT_BLACK → 进入 STATE_SAMPLING_BLACK，LED 常亮，sample_timer = SAMPLE_DURATION，初始化 sample_max[8] 为 0
    if (short_press == 1)
    {
        if (state == STATE_WAIT_WHITE)
        {
            // 进入采样白底状态
            printf("[Calib] 短按开始采白底 -> STATE_SAMPLING_WHITE\r\n");
            state = STATE_SAMPLING_WHITE;
            LED_On();  // LED 常亮
            sample_timer = SAMPLE_DURATION;
            // 初始化 sample_min[8] 为 4095（ADC最大值）
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++)
            {
                sample_min[i] = 4095;
            }
        }
        else if (state == STATE_WAIT_BLACK)
        {
            // 进入采样黑线状态
            printf("[Calib] 短按开始采黑线 -> STATE_SAMPLING_BLACK\r\n");
            state = STATE_SAMPLING_BLACK;
            LED_On();  // LED 常亮
            sample_timer = SAMPLE_DURATION;
            // 初始化 sample_max[8] 为 0
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++)
            {
                sample_max[i] = 0;
            }
        }
    }
    
    // ========== 4. 采样进行中 ==========
    // STATE_SAMPLING_WHITE 或 STATE_SAMPLING_BLACK
    if (state == STATE_SAMPLING_WHITE)
    {
        // 每周期用传入的 adc[8] 更新 sample_min（取 min）
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++)
        {
            if (adc[i] < sample_min[i])
            {
                sample_min[i] = adc[i];
            }
        }
        
        // sample_timer--
        sample_timer--;
        
        // 当 sample_timer == 0：
        // 把 sample_min[8] 写入全局 g_white_min[8]，进入 STATE_WAIT_BLACK
        if (sample_timer == 0)
        {
            // 采样完成，写入全局结果
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++)
            {
                g_white_min[i] = sample_min[i];
            }
            // 进入等待黑线采样状态
            printf("[Calib] 白底采样完成 -> STATE_WAIT_BLACK\r\n");
            printf("  g_white_min: %d,%d,%d,%d,%d,%d,%d,%d\r\n",
                   g_white_min[0], g_white_min[1], g_white_min[2], g_white_min[3],
                   g_white_min[4], g_white_min[5], g_white_min[6], g_white_min[7]);
            state = STATE_WAIT_BLACK;
            blink_timer = 0;
        }
    }
    else if (state == STATE_SAMPLING_BLACK)
    {
        // 每周期用传入的 adc[8] 更新 sample_max（取 max）
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++)
        {
            if (adc[i] > sample_max[i])
            {
                sample_max[i] = adc[i];
            }
        }
        
        // sample_timer--
        sample_timer--;
        
        // 当 sample_timer == 0：
        // 把 sample_max[8] 写入全局 g_black_max[8]，进入 STATE_IDLE，LED 灭
        if (sample_timer == 0)
        {
            // 采样完成，写入全局结果
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++)
            {
                g_black_max[i] = sample_max[i];
            }
            // 校准完成，返回空闲状态
            g_calib_done = 1;
            printf("[Calib] 黑线采样完成 -> STATE_IDLE (校准完成!)\r\n");
            printf("  g_black_max: %d,%d,%d,%d,%d,%d,%d,%d\r\n",
                   g_black_max[0], g_black_max[1], g_black_max[2], g_black_max[3],
                   g_black_max[4], g_black_max[5], g_black_max[6], g_black_max[7]);
            printf("  g_white_min: %d,%d,%d,%d,%d,%d,%d,%d\r\n",
                   g_white_min[0], g_white_min[1], g_white_min[2], g_white_min[3],
                   g_white_min[4], g_white_min[5], g_white_min[6], g_white_min[7]);
            state = STATE_IDLE;
            LED_Off();
        }
    }
    
    // ========== 5. LED 闪烁逻辑 ==========
    // 在 STATE_WAIT_WHITE 和 STATE_WAIT_BLACK
    if (state == STATE_WAIT_WHITE || state == STATE_WAIT_BLACK)
    {
        // blink_timer++
        blink_timer++;
        
        // 当 blink_timer >= BLINK_PERIOD：blink_timer = 0，LED_Toggle()
        if (blink_timer >= BLINK_PERIOD)
        {
            blink_timer = 0;
            LED_Toggle();
        }
    }
    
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

/**
 * @brief 获取白底校准值
 * @param index 传感器索引(0-7)
 * @return 白底ADC值
 */
uint16_t Calib_GetWhiteValue(uint8_t index)
{
    if (index < IR_SENSOR_COUNT)
        return g_white_min[index];
    return 0;
}

/**
 * @brief 获取黑线校准值
 * @param index 传感器索引(0-7)
 * @return 黑线ADC值
 */
uint16_t Calib_GetBlackValue(uint8_t index)
{
    if (index < IR_SENSOR_COUNT)
        return g_black_max[index];
    return 0;
}

/**
 * @brief 检查校准是否完成
 * @return 1=校准完成，0=未完成
 */
uint8_t Calib_IsComplete(void)
{
    return g_calib_done;
}

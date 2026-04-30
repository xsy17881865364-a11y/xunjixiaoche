#ifndef __DRV8833_H_
#define __DRV8833_H_

#include <stdint.h>

/**
 * @brief 衰减模式枚举
 */
typedef enum {
    SLOW_DECAY = 0,  /**< 慢衰减模式（默认） */
    FAST_DECAY = 1   /**< 快衰减模式 */
} DecayMode;

/**
 * @brief 初始化DRV8833电机驱动
 * @note 内部会自动初始化PWM、编码器、滤波器、PID控制器
 */
void DRV8833_Init(void);

/**
 * @brief 设置衰减模式
 * @param mode 衰减模式（SLOW_DECAY 或 FAST_DECAY）
 */
void DRV8833_SetDecayMode(DecayMode mode);

/**
 * @brief 设置电机目标速度（唯一的控制接口）
 * @param target_speed 目标速度百分比（-100.0 ~ +100.0），正值为正转，负值为反转
 */
void DRV8833_SetTargetSpeed(float target_speed);

/**
 * @brief 获取当前电机实际RPM
 * @return 实际转速（RPM）
 */
float DRV8833_GetCurrentRPM(void);

/**
 * @brief 获取当前目标速度
 * @return 目标速度值（百分比）
 */
float DRV8833_GetTargetSpeed(void);

/**
 * @brief 获取当前实际速度
 * @return 实际速度值（单位：编码器计数/10ms）
 */
float DRV8833_GetCurrentSpeed(void);

/**
 * @brief 获取当前PWM输出值（用于调试）
 * @return 当前PWM值（范围：-999~+999，正负表示方向）
 */
float DRV8833_GetPWMOutput(void);

/**
 * @brief 获取PID调整后的目标速度
 * @return PID调整后的目标速度（编码器计数/10ms）
 * @note 这是PID计算后需要调整到的转速，可以输出到串口1
 */
float DRV8833_GetPIDAdjustedSpeed(void);

/**
 * @brief 获取当前目标转速（编码器计数/10ms）
 * @return 目标转速值
 */
float DRV8833_GetTargetRPM(void);

/**
 * @brief PID控制周期调用函数
 * @note 必须在定时器中断中调用（建议10ms周期）
 */
void DRV8833_PID_ControlLoop(void);

#endif /* __DRV8833_H_ */

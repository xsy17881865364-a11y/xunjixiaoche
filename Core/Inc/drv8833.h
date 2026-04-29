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
 * @param target_speed 目标速度值（单位：编码器计数/10ms），必须 >= 0
 * @note 只支持前进，不支持反转；传入负值会被自动设为0
 */
void DRV8833_SetTargetSpeed(float target_speed);
float DRV8833_GetCurrentRPM(void);

/**
 * @brief 获取当前目标速度
 * @return 目标速度值
 */
float DRV8833_GetTargetSpeed(void);

/**
 * @brief 获取当前实际速度
 * @return 实际速度值（单位：编码器计数/10ms）
 */
float DRV8833_GetCurrentSpeed(void);

/**
 * @brief 获取当前PWM输出值（用于调试）
 * @return 当前PWM值（范围：0-999）
 */
float DRV8833_GetPWMOutput(void);

/**
 * @brief PID控制周期调用函数
 * @note 必须在定时器中断中调用（建议10ms周期）
 */
void DRV8833_PID_ControlLoop(void);

#endif /* __DRV8833_H_ */

#ifndef __DRV8833_H_
#define __DRV8833_H_

#include <stdint.h>

/**
 * @brief 衰减模式枚举
 */
typedef enum {
    SLOW_DECAY,  /**< 慢衰减模式 */
    FAST_DECAY   /**< 快衰减模式 */
} DecayMode;

/**
 * @brief 初始化DRV8833
 */
void DRV8833_Init(void);

/**
 * @brief 设置衰减模式
 * @param mode 衰减模式
 */
void DRV8833_SetDecayMode(DecayMode mode);

/**
 * @brief 控制电机前进（开环控制，不使用PID）
 * @param speed 速度值（0-999）
 */
void DRV8833_Forward(uint16_t speed);

/**
 * @brief 控制电机后退（开环控制，不使用PID）
 * @param speed 速度值（0-999）
 */
void DRV8833_Backward(uint16_t speed);

/**
 * @brief 电机刹车
 */
void DRV8833_Brake(void);

/**
 * @brief 电机滑行
 */
void DRV8833_Coast(void);

/**
 * @brief 设置电机目标速度（用户通过此函数告诉PID目标）
 * @param target_speed 目标速度值
 */
void DRV8833_SetTargetSpeed(float target_speed);

/**
 * @brief 获取当前目标速度
 * @return 目标速度值
 */
float DRV8833_GetTargetSpeed(void);

/**
 * @brief 获取当前实际速度
 * @return 实际速度值
 */
float DRV8833_GetCurrentSpeed(void);

/**
 * @brief 获取当前PWM输出值（用于调试）
 * @return 当前PWM值
 */
float DRV8833_GetPWMOutput(void);

/**
 * @brief PID直接控制电机输出（由PID调用）
 * @param pwm_value PWM值（0-999）
 */
void DRV8833_PID_ControlMotor(float pwm_value);

/**
 * @brief PID控制周期调用函数（需在定时器中断中调用）
 */
void DRV8833_PID_ControlLoop(void);

#endif /* __DRV8833_H_ */

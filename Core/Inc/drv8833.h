#ifndef __DRV8833_H_
#define __DRV8833_H_

#include <stdint.h>
#include "dianjiPID.h"
#include "filter.h"
#include "stm32f4xx_hal.h"  // HAL库头文件，提供TIM_HandleTypeDef定义

/**
 * @brief 衰减模式枚举
 */
typedef enum {
    SLOW_DECAY = 0,  /**< 慢衰减模式（默认） */
    FAST_DECAY = 1   /**< 快衰减模式 */
} DecayMode;

/**
 * @brief 电机选择枚举
 */
typedef enum {
    MOTOR_LEFT = 0,  /**< 左电机 */
    MOTOR_RIGHT = 1  /**< 右电机 */
} MotorSelect;

/**
 * @brief 单个电机控制结构体
 */
typedef struct {
    PID pid;                    /**< PID控制器实例 */
    PT1Filter_t filter;         /**< 低通滤波器实例 */
    float current_speed;        /**< 当前测量速度（编码器计数/10ms） */
    float current_rpm;          /**< 当前测量RPM */
    float pid_adjusted_speed;   /**< PID调整后的目标速度（编码器计数/10ms） */
    float final_pwm_output;     /**< 最终PWM输出值 */
    float target_percent;       /**< 目标速度百分比（-100~+100） */
    TIM_HandleTypeDef* encoder_tim;  /**< 编码器定时器句柄 */
    uint32_t pwm_ch_in1;        /**< PWM通道1 */
    uint32_t pwm_ch_in2;        /**< PWM通道2 */
    int8_t encoder_direction;   /**< 编码器方向：1=正常，-1=反向 */
} MotorController;

/**
 * @brief 初始化DRV8833双电机驱动
 * @note 内部会自动初始化PWM、编码器、滤波器、PID控制器
 */
void DRV8833_Init(void);

/**
 * @brief 设置衰减模式
 * @param mode 衰减模式（SLOW_DECAY 或 FAST_DECAY）
 */
void DRV8833_SetDecayMode(DecayMode mode);

/**
 * @brief 设置左电机目标速度
 * @param percent 速度百分比（-100.0 ~ +100.0），正值为正转，负值为反转
 */
void DRV8833_SetLeftSpeed(float percent);

/**
 * @brief 设置右电机目标速度
 * @param percent 速度百分比（-100.0 ~ +100.0），正值为正转，负值为反转
 */
void DRV8833_SetRightSpeed(float percent);

/**
 * @brief 设置双电机差速（用于巡线控制）
 * @param base_speed 基础速度百分比（-100.0 ~ +100.0）
 * @param differential 差速百分比（-100.0 ~ +100.0），正值为左快右慢
 */
void DRV8833_SetDifferential(float base_speed, float differential);

/**
 * @brief 获取左电机实际RPM
 * @return 实际转速（RPM）
 */
float DRV8833_GetLeftRPM(void);

/**
 * @brief 获取右电机实际RPM
 * @return 实际转速（RPM）
 */
float DRV8833_GetRightRPM(void);

/**
 * @brief 获取左电机实际速度
 * @return 实际速度值（单位：编码器计数/10ms）
 */
float DRV8833_GetLeftSpeed(void);

/**
 * @brief 获取右电机实际速度
 * @return 实际速度值（单位：编码器计数/10ms）
 */
float DRV8833_GetRightSpeed(void);

/**
 * @brief 获取左电机目标速度
 * @return 目标速度值（百分比）
 */
float DRV8833_GetLeftTargetSpeed(void);

/**
 * @brief 获取右电机目标速度
 * @return 目标速度值（百分比）
 */
float DRV8833_GetRightTargetSpeed(void);

/**
 * @brief 获取左电机PID调整后的目标速度
 * @return PID调整后的目标速度（编码器计数/10ms）
 */
float DRV8833_GetLeftAdjustedSpeed(void);

/**
 * @brief 获取右电机PID调整后的目标速度
 * @return PID调整后的目标速度（编码器计数/10ms）
 */
float DRV8833_GetRightAdjustedSpeed(void);

/**
 * @brief 获取左电机PWM输出值
 * @return 当前PWM值（范围：-999~+999，正负表示方向）
 */
float DRV8833_GetLeftPWMOutput(void);

/**
 * @brief 获取右电机PWM输出值
 * @return 当前PWM值（范围：-999~+999，正负表示方向）
 */
float DRV8833_GetRightPWMOutput(void);

/**
 * @brief 获取左电机目标转速（编码器计数/10ms）
 * @return 目标转速值
 */
float DRV8833_GetLeftTargetRPM(void);

/**
 * @brief 获取右电机目标转速（编码器计数/10ms）
 * @return 目标转速值
 */
float DRV8833_GetRightTargetRPM(void);

/**
 * @brief 设置编码器方向
 * @param motor 电机选择（MOTOR_LEFT 或 MOTOR_RIGHT）
 * @param direction 方向：1=正常，-1=反向
 */
void DRV8833_SetEncoderDirection(MotorSelect motor, int8_t direction);

/**
 * @brief PID控制周期调用函数（处理双电机）
 * @note 必须在定时器中断中调用（建议10ms周期）
 */
void DRV8833_PID_ControlLoop(void);

#endif /* __DRV8833_H_ */

/**
 * @file drv8833.c
 * @brief DRV8833双H桥电机驱动器控制实现 - 作为用户与PID之间的传令使
 */
#include "drv8833.h"
#include "dianjiPID.h"
#include "filter.h"
#include "tim.h"

/** @brief IN1引脚的定时器 */
#define IN1_TIM &htim2
/** @brief IN2引脚的定时器 */
#define IN2_TIM &htim2

/** @brief IN1引脚的定时器通道 */
#define IN1_CH TIM_CHANNEL_1
/** @brief IN2引脚的定时器通道 */
#define IN2_CH TIM_CHANNEL_2

/** @brief 最大PWM值 */
#define MAX_PWM 999

/** @brief 编码器定时器 */
#define ENCODER_TIM &htim1

/** @brief 当前衰减模式 */
static DecayMode currentDecayMode = SLOW_DECAY;

/** @brief 电机PID控制器实例 */
static PID motor_pid;

/** @brief PT1滤波器实例 */
static PT1Filter_t motor_filter;

/** @brief 当前测量速度 */
static float current_speed = 0.0f;

/** @brief 用户设置的目标速度 */
static float user_target_speed = 0.0f;

/** @brief 最终输出的PWM值（用于调试和监控） */
static float final_pwm_output = 0.0f;

/**
 * @brief 设置IN1引脚的PWM占空比
 * @param duty 占空比值
 */
static inline void __SetIn1PWM(uint16_t duty)
{
    __HAL_TIM_SET_COMPARE(IN1_TIM, IN1_CH, duty);
}

/**
 * @brief 设置IN2引脚的PWM占空比
 * @param duty 占空比值
 */
static inline void __SetIn2PWM(uint16_t duty)
{
    __HAL_TIM_SET_COMPARE(IN2_TIM, IN2_CH, duty);
}

/**
 * @brief 读取当前电机速度（编码器计数）
 * @return 滤波后的速度值
 */
static float DRV8833_ReadMotorSpeed(void)
{
    float raw_speed = (float)__HAL_TIM_GET_COUNTER(ENCODER_TIM);
    current_speed = PT1Filter_Apply(&motor_filter, raw_speed);
    __HAL_TIM_SET_COUNTER(ENCODER_TIM, 0);
    return current_speed;
}

/**
 * @brief PID直接控制电机输出（由PID调用）
 * @param pwm_value PWM值（0-999）
 */
void DRV8833_PID_ControlMotor(float pwm_value)
{
    // 限幅处理
    if (pwm_value < 0) pwm_value = 0;
    if (pwm_value > MAX_PWM) pwm_value = MAX_PWM;

    uint16_t pwm_int = (uint16_t)pwm_value;

    // 保存PWM输出值供查询
    final_pwm_output = pwm_value;

    // 根据衰减模式设置PWM
    if (currentDecayMode == FAST_DECAY) {
        __SetIn1PWM(pwm_int);
        __SetIn2PWM(0);
    } else {
        __SetIn1PWM(MAX_PWM);
        __SetIn2PWM(MAX_PWM - pwm_int);
    }
}

/**
 * @brief 初始化DRV8833
 */
void DRV8833_Init(void)
{
    HAL_TIM_PWM_Start(IN1_TIM, IN1_CH);
    HAL_TIM_PWM_Start(IN2_TIM, IN2_CH);

    HAL_TIM_Encoder_Start(ENCODER_TIM, TIM_CHANNEL_ALL);

    PT1Filter_InitWithFreq(&motor_filter, 5, 100);

    PID_init(&motor_pid, 2.0f, 2.0f, 0.0f, 0.01f, 250.0f);
    motor_pid.target = 0.0f;

    user_target_speed = 0.0f;
    current_speed = 0.0f;
    final_pwm_output = 0.0f;
}

/**
 * @brief 设置衰减模式
 * @param mode 衰减模式
 */
void DRV8833_SetDecayMode(DecayMode mode)
{
    currentDecayMode = mode;
}

/**
 * @brief 控制电机前进（开环控制，不使用PID）
 * @param speed 速度值（0-999）
 */
void DRV8833_Forward(uint16_t speed)
{
    if (speed > MAX_PWM)
        speed = MAX_PWM;

    if (currentDecayMode == FAST_DECAY) {
        __SetIn1PWM(speed);
        __SetIn2PWM(0);
    } else {
        __SetIn1PWM(MAX_PWM);
        __SetIn2PWM(MAX_PWM - speed);
    }
}

/**
 * @brief 控制电机后退（开环控制，不使用PID）
 * @param speed 速度值（0-999）
 */
void DRV8833_Backward(uint16_t speed)
{
    if (speed > MAX_PWM)
        speed = MAX_PWM;

    if (currentDecayMode == FAST_DECAY) {
        __SetIn1PWM(0);
        __SetIn2PWM(speed);
    } else {
        __SetIn1PWM(MAX_PWM - speed);
        __SetIn2PWM(MAX_PWM);
    }
}

/**
 * @brief 电机刹车
 */
void DRV8833_Brake(void)
{
    __SetIn1PWM(MAX_PWM);
    __SetIn2PWM(MAX_PWM);
}

/**
 * @brief 电机滑行
 */
void DRV8833_Coast(void)
{
    __SetIn1PWM(0);
    __SetIn2PWM(0);
}

/**
 * @brief 设置电机目标速度（用户通过此函数告诉PID目标）
 * @param target_speed 目标速度值
 */
void DRV8833_SetTargetSpeed(float target_speed)
{
    user_target_speed = target_speed;
    motor_pid.target = target_speed;
}

/**
 * @brief 获取当前目标速度
 * @return 目标速度值
 */
float DRV8833_GetTargetSpeed(void)
{
    return user_target_speed;
}

/**
 * @brief 获取当前实际速度
 * @return 实际速度值
 */
float DRV8833_GetCurrentSpeed(void)
{
    return current_speed;
}

/**
 * @brief 获取当前PWM输出值（用于调试）
 * @return 当前PWM值
 */
float DRV8833_GetPWMOutput(void)
{
    return final_pwm_output;
}

/**
 * @brief PID控制周期调用函数（需在定时器中断中调用）
 * @details 此函数由中断调用，内部流程：
 *          1. 读取当前速度
 *          2. PID计算输出
 *          3. PID直接通过DRV8833_PID_ControlMotor控制硬件
 */
void DRV8833_PID_ControlLoop(void)
{
    // 1. 读取当前速度
    float measured_speed = DRV8833_ReadMotorSpeed();

    // 2. PID计算，得到控制量
    float pid_output = PID_location(&motor_pid, measured_speed);

    // 3. 前馈 + PID修正
    float control_input = motor_pid.target * 22.0f + pid_output;

    // 4. PID直接控制电机硬件
    DRV8833_PID_ControlMotor(control_input);
}

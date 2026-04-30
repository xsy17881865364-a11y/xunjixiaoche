/**
 * @file drv8833.c
 * @brief DRV8833电机驱动实现 - 基于PID闭环控制
 */

#include "drv8833.h"
#include "dianjiPID.h"
#include "filter.h"
#include "tim.h"

/* ==================== 硬件配置宏定义 ==================== */

/** PWM定时器及通道配置 */
#define PWM_TIM         &htim2
#define PWM_CH_IN1      TIM_CHANNEL_1
#define PWM_CH_IN2      TIM_CHANNEL_2

/** 编码器定时器配置 */
#define ENCODER_TIM     &htim1

/** 编码器相关参数 */
#define ENCODER_MAX_COUNT   65535  /**< 编码器定时器最大计数值 */
#define ENCODER_CPR         13     /**< 编码器线数（每转脉冲数）*/
#define ENCODER_GEAR_RATIO  30     /**< 减速比 */
#define ENCODER_TOTAL_CPR   (ENCODER_CPR * ENCODER_GEAR_RATIO * 4)  /**< 每转总计数（考虑4倍频） */
#define RPM_TO_COUNT_PER_10MS(rpm) ((rpm) * ENCODER_TOTAL_CPR / 6000.0f)  /**< RPM转编码器计数/10ms */
#define COUNT_PER_10MS_TO_RPM(cnt) ((cnt) * 6000.0f / ENCODER_TOTAL_CPR)  /**< 编码器计数/10ms转RPM */

/** PWM最大值（对应TIM2的Period=999） */
#define MAX_PWM         999
/** PID控制参数 */
#define PID_KP          0.8f    /**< 比例系数 */
#define PID_KI          0.2f    /**< 积分系数 */
#define PID_KD          0.0f    /**< 微分系数 */
#define PID_DT          0.01f   /**< 采样时间10ms */
#define PID_KI_LIMIT    100.0f  /**< 积分限幅 */

/** 滤波器截止频率(Hz)和采样频率(Hz) */
#define FILTER_CUTOFF_FREQ  5.0f
#define FILTER_SAMPLE_FREQ  100.0f

/** 最大期望速度（编码器计数/10ms），对应100%速度 */
#define MAX_TARGET_SPEED  42.0f

/** 最大百分比限制（绝对值） */
#define MAX_PERCENT       100.0f

/* ==================== 静态变量 ==================== */

static DecayMode currentDecayMode = SLOW_DECAY;  /**< 当前衰减模式 */
static PID motor_pid;                             /**< PID控制器实例 */
static PT1Filter_t motor_filter;                  /**< 低通滤波器实例 */
static float current_speed = 0.0f;                /**< 当前测量速度（编码器计数/10ms） */
static float current_rpm = 0.0f;                   /**< 当前测量RPM */
static float pid_adjusted_speed = 0.0f;            /**< PID调整后的目标速度（编码器计数/10ms） */
static float final_pwm_output = 0.0f;             /**< 最终PWM输出值 */
static float target_percent = 0.0f;               /**< 目标速度百分比（-100~+100） */

/* ==================== 内部辅助函数 ==================== */

/**
 * @brief 将百分比转换为实际速度值
 * @param percent 速度百分比（-100.0 ~ +100.0）
 * @return 对应的编码器计数值/10ms（正负表示方向）
 */
static inline float PercentToSpeed(float percent)
{
    // 限幅保护
    if (percent < -MAX_PERCENT) percent = -MAX_PERCENT;
    if (percent > MAX_PERCENT) percent = MAX_PERCENT;

    // 线性映射：-100% -> -MAX_TARGET_SPEED, 0% -> 0, +100% -> +MAX_TARGET_SPEED
    return (percent / 100.0f) * MAX_TARGET_SPEED;
}

/**
 * @brief 底层PWM设置函数（支持正反转）
 * @param pwm_value PWM绝对值（0 ~ MAX_PWM）
 * @param direction 方向：1=正转，-1=反转
 */
static inline void SetMotorPWMWithDirection(uint16_t pwm_value, int8_t direction)
{
    // 硬件限幅保护
    if (pwm_value > MAX_PWM) {
        pwm_value = MAX_PWM;
    }

    // 根据方向和衰减模式设置PWM信号
    if (direction >= 0) {
        // 正转
        if (currentDecayMode == FAST_DECAY) {
            // 快衰减模式：IN1=PWM, IN2=0
            __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH_IN1, pwm_value);
            __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH_IN2, 0);
        } else {
            // 慢衰减模式：IN1=MAX, IN2=MAX-PWM
            __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH_IN1, MAX_PWM);
            __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH_IN2, MAX_PWM - pwm_value);
        }
    } else {
        // 反转
        if (currentDecayMode == FAST_DECAY) {
            // 快衰减模式：IN1=0, IN2=PWM
            __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH_IN1, 0);
            __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH_IN2, pwm_value);
        } else {
            // 慢衰减模式：IN1=MAX-PWM, IN2=MAX
            __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH_IN1, MAX_PWM - pwm_value);
            __HAL_TIM_SET_COMPARE(PWM_TIM, PWM_CH_IN2, MAX_PWM);
        }
    }
}

/**
 * @brief 底层PWM设置函数（兼容旧接口）
 * @param pwm_value PWM值（0 ~ MAX_PWM）
 */
static inline void SetMotorPWM(uint16_t pwm_value)
{
    // 默认正转
    SetMotorPWMWithDirection(pwm_value, 1);
}

/**
 * @brief 读取并滤波电机速度
 * @return 滤波后的速度值（编码器计数/10ms）
 */
static float ReadMotorSpeed(void)
{
    // 读取编码器计数值（有符号，支持正反转）
    int16_t raw_count = (int16_t)__HAL_TIM_GET_COUNTER(ENCODER_TIM);
    float speed = (float)raw_count;

    // 应用低通滤波
    speed = PT1Filter_Apply(&motor_filter, speed);

    // 清零计数器（为下一个周期做准备）
    __HAL_TIM_SET_COUNTER(ENCODER_TIM, 0);

    return speed;
}

/* ==================== 公开API函数 ==================== */

/**
 * @brief 初始化DRV8833电机驱动
 */
void DRV8833_Init(void)
{
    // 启动PWM输出
    HAL_TIM_PWM_Start(PWM_TIM, PWM_CH_IN1);
    HAL_TIM_PWM_Start(PWM_TIM, PWM_CH_IN2);

    // 启动编码器接口
    HAL_TIM_Encoder_Start(ENCODER_TIM, TIM_CHANNEL_ALL);

    // 初始化低通滤波器
    PT1Filter_InitWithFreq(&motor_filter, FILTER_CUTOFF_FREQ, FILTER_SAMPLE_FREQ);

    // 初始化PID控制器
    PID_init(&motor_pid, PID_KP, PID_KI, PID_KD, PID_DT, PID_KI_LIMIT);
    motor_pid.target = 0.0f;

    // 初始化状态变量
    current_speed = 0.0f;
    final_pwm_output = 0.0f;
    target_percent = 0.0f;

    // 初始状态：电机停止
    SetMotorPWM(0);
}

/**
 * @brief 设置衰减模式
 */
void DRV8833_SetDecayMode(DecayMode mode)
{
    currentDecayMode = mode;
}

/**
 * @brief 设置电机目标速度（百分比）
 * @param percent 速度百分比（-100.0 ~ +100.0），正值为正转，负值为反转
 */
void DRV8833_SetTargetSpeed(float percent)
{
    // 限幅保护
    if (percent < -MAX_PERCENT) percent = -MAX_PERCENT;
    if (percent > MAX_PERCENT) percent = MAX_PERCENT;

    // 保存百分比值
    target_percent = percent;

    // 转换为实际速度值并设置给PID
    motor_pid.target = PercentToSpeed(percent);
}
/**
 * @brief 获取当前电机实际RPM
 * @return 实际转速（RPM）
 */
float DRV8833_GetCurrentRPM(void)
{
    // 将编码器计数/10ms转换为RPM
    return COUNT_PER_10MS_TO_RPM(current_speed);
}


/**
 * @brief 获取当前目标速度百分比
 */
float DRV8833_GetTargetSpeed(void)
{
    return target_percent;
}

/**
 * @brief 获取当前实际速度
 */
float DRV8833_GetCurrentSpeed(void)
{
    return current_speed;
}

/**
 * @brief 获取当前PWM输出值
 */
float DRV8833_GetPWMOutput(void)
{
    return final_pwm_output;
}

/**
 * @brief PID控制周期调用函数（需在定时器中断中调用，建议10ms周期）
 */
void DRV8833_PID_ControlLoop(void)
{
    // 第1步：读取当前速度
    float measured_speed = ReadMotorSpeed();
    current_speed = measured_speed;
    
    // 更新当前RPM值
    current_rpm = COUNT_PER_10MS_TO_RPM(measured_speed);

    // 第2步：执行PID计算
    float pid_output = PID_location(&motor_pid, measured_speed);

    // 第3步：计算总控制量（前馈 + PID反馈）
    // 前馈系数 = MAX_PWM / MAX_TARGET_SPEED = 999 / 42 ≈ 23.79
    // 前馈提供基础驱动，PID进行微调
    // PID输出单位是编码器计数/10ms，需要转换为PWM单位
    float feedforward = motor_pid.target * ((float)MAX_PWM / MAX_TARGET_SPEED);
    float pid_pwm = pid_output * ((float)MAX_PWM / MAX_TARGET_SPEED);
    float control_input = feedforward + pid_pwm;

    // 第4步：软件限幅保护（防止溢出，支持正负）
    if (control_input < -(float)MAX_PWM) {
        control_input = -(float)MAX_PWM;
    }
    if (control_input > (float)MAX_PWM) {
        control_input = (float)MAX_PWM;
    }

    // 第5步：保存PWM值供外部查询
    final_pwm_output = control_input;
    
    // 保存PID调整后的目标速度（前馈+PID输出转换回速度单位）
    pid_adjusted_speed = control_input / ((float)MAX_PWM / MAX_TARGET_SPEED);

    // 第6步：输出PWM到电机（根据控制量符号决定方向）
    int8_t direction = (control_input >= 0) ? 1 : -1;
    uint16_t pwm_abs = (uint16_t)((control_input >= 0) ? control_input : -control_input);
    SetMotorPWMWithDirection(pwm_abs, direction);
}

/**
 * @brief 获取PID调整后的目标速度
 * @return PID调整后的目标速度（编码器计数/10ms）
 * @note 这是PID计算后需要调整到的转速，可以输出到串口1
 */
float DRV8833_GetPIDAdjustedSpeed(void)
{
    return pid_adjusted_speed;
}

/**
 * @brief 获取当前目标转速（编码器计数/10ms）
 * @return 目标转速值
 */
float DRV8833_GetTargetRPM(void)
{
    return motor_pid.target;
}

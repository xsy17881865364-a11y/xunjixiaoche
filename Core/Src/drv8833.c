/**
 * @file drv8833.c
 * @brief DRV8833双电机驱动实现 - 基于PID闭环控制
 */

#include "drv8833.h"
#include "dianjiPID.h"
#include "filter.h"
#include "tim.h"

/* ==================== 硬件配置宏定义 ==================== */

/** PWM定时器配置 */
#define PWM_TIM         &htim2

/** 编码器定时器配置 */
#define ENCODER_TIM_LEFT    &htim4   /**< 左轮编码器：TIM4 (PD12/PD13) */
#define ENCODER_TIM_RIGHT   &htim1   /**< 右轮编码器：TIM1 (PE9/PE11) */

/** PWM通道配置 */
#define PWM_CH_LEFT_IN1     TIM_CHANNEL_3   /**< 左轮IN1：TIM2 CH3 (PA2) */
#define PWM_CH_LEFT_IN2     TIM_CHANNEL_4   /**< 左轮IN2：TIM2 CH4 (PA3) */
#define PWM_CH_RIGHT_IN1    TIM_CHANNEL_1   /**< 右轮IN1：TIM2 CH1 (PA5) */
#define PWM_CH_RIGHT_IN2    TIM_CHANNEL_2   /**< 右轮IN2：TIM2 CH2 (PA1) */

/** PWM最大值（对应TIM2的Period=999） */
#define MAX_PWM         999

/** PID控制参数 */
#define PID_KP          0.5f    /**< 比例系数（安全值） */
#define PID_KI          0.1f    /**< 积分系数（安全值） */
#define PID_KD          0.0f    /**< 微分系数（先关闭） */
#define PID_DT          0.01f   /**< 采样时间10ms */
#define PID_KI_LIMIT    100.0f  /**< 积分限幅 */

/** 滤波器截止频率(Hz)和采样频率(Hz) */
#define FILTER_CUTOFF_FREQ  5.0f
#define FILTER_SAMPLE_FREQ  100.0f

/** 最大期望速度（编码器计数/10ms），对应100%速度 */
#define MAX_TARGET_SPEED  35.0f  /**< 基于带载测试调整（原值42.0为空载值） */

/** 最大百分比限制（绝对值） */
#define MAX_PERCENT       100.0f

/** 编码器相关参数 */
#define ENCODER_MAX_COUNT   65535  /**< 编码器定时器最大计数值 */
#define ENCODER_CPR         13     /**< 编码器线数（每转脉冲数）*/
#define ENCODER_GEAR_RATIO  30     /**< 减速比 */
#define ENCODER_TOTAL_CPR   (ENCODER_CPR * ENCODER_GEAR_RATIO * 4)  /**< 每转总计数（考虑4倍频） */
#define RPM_TO_COUNT_PER_10MS(rpm) ((rpm) * ENCODER_TOTAL_CPR / 6000.0f)  /**< RPM转编码器计数/10ms */
#define COUNT_PER_10MS_TO_RPM(cnt) ((cnt) * 6000.0f / ENCODER_TOTAL_CPR)  /**< 编码器计数/10ms转RPM */

/* ==================== 静态变量 ==================== */

static DecayMode currentDecayMode = SLOW_DECAY;  /**< 当前衰减模式 */
static MotorController motor_left;               /**< 左电机控制器 */
static MotorController motor_right;              /**< 右电机控制器 */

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
 * @param ch_in1 PWM通道1
 * @param ch_in2 PWM通道2
 */
static inline void SetMotorPWMWithDirection(uint16_t pwm_value, int8_t direction, uint32_t ch_in1, uint32_t ch_in2)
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
            __HAL_TIM_SET_COMPARE(PWM_TIM, ch_in1, pwm_value);
            __HAL_TIM_SET_COMPARE(PWM_TIM, ch_in2, 0);
        } else {
            // 慢衰减模式：IN1=MAX, IN2=MAX-PWM
            __HAL_TIM_SET_COMPARE(PWM_TIM, ch_in1, MAX_PWM);
            __HAL_TIM_SET_COMPARE(PWM_TIM, ch_in2, MAX_PWM - pwm_value);
        }
    } else {
        // 反转
        if (currentDecayMode == FAST_DECAY) {
            // 快衰减模式：IN1=0, IN2=PWM
            __HAL_TIM_SET_COMPARE(PWM_TIM, ch_in1, 0);
            __HAL_TIM_SET_COMPARE(PWM_TIM, ch_in2, pwm_value);
        } else {
            // 慢衰减模式：IN1=MAX-PWM, IN2=MAX
            __HAL_TIM_SET_COMPARE(PWM_TIM, ch_in1, MAX_PWM - pwm_value);
            __HAL_TIM_SET_COMPARE(PWM_TIM, ch_in2, MAX_PWM);
        }
    }
}

/**
 * @brief 读取并滤波电机速度
 * @param encoder_tim 编码器定时器句柄
 * @param filter 滤波器指针
 * @param encoder_direction 编码器方向（1=正常，-1=反向）
 * @return 滤波后的速度值（编码器计数/10ms）
 */
static float ReadMotorSpeed(TIM_HandleTypeDef* encoder_tim, PT1Filter_t* filter, int8_t encoder_direction)
{
    // 读取编码器计数值（有符号，支持正反转）
    int16_t raw_count = (int16_t)__HAL_TIM_GET_COUNTER(encoder_tim);
    float speed = (float)raw_count;
    
    // 应用编码器方向修正
    speed *= encoder_direction;

    // 应用低通滤波
    speed = PT1Filter_Apply(filter, speed);

    // 清零计数器（为下一个周期做准备）
    __HAL_TIM_SET_COUNTER(encoder_tim, 0);

    return speed;
}

/**
 * @brief 单个电机PID控制循环
 * @param motor 电机控制器指针
 */
static void MotorPIDControlLoop(MotorController* motor)
{
    // 第1步：读取当前速度
    float measured_speed = ReadMotorSpeed(motor->encoder_tim, &motor->filter, motor->encoder_direction);
    motor->current_speed = measured_speed;
    
    // 更新当前RPM值
    motor->current_rpm = COUNT_PER_10MS_TO_RPM(measured_speed);

    // 第2步：执行PID计算
    float pid_output = PID_location(&motor->pid, measured_speed);

    // 第3步：计算总控制量（前馈 + PID反馈）
    // 前馈系数 = MAX_PWM / MAX_TARGET_SPEED = 999 / 42 ≈ 23.79
    // 前馈提供基础驱动，PID进行微调
    // PID输出单位是编码器计数/10ms，需要转换为PWM单位
    float feedforward = motor->pid.target * ((float)MAX_PWM / MAX_TARGET_SPEED);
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
    motor->final_pwm_output = control_input;
    
    // 保存PID调整后的目标速度（前馈+PID输出转换回速度单位）
    motor->pid_adjusted_speed = control_input / ((float)MAX_PWM / MAX_TARGET_SPEED);

    // 第6步：输出PWM到电机（根据控制量符号决定方向）
    int8_t direction = (control_input >= 0) ? 1 : -1;
    uint16_t pwm_abs = (uint16_t)((control_input >= 0) ? control_input : -control_input);
    SetMotorPWMWithDirection(pwm_abs, direction, motor->pwm_ch_in1, motor->pwm_ch_in2);
}

/* ==================== 公开API函数 ==================== */

/**
 * @brief 初始化DRV8833双电机驱动
 */
void DRV8833_Init(void)
{
    // 启动PWM输出（四个通道）
    HAL_TIM_PWM_Start(PWM_TIM, PWM_CH_LEFT_IN1);
    HAL_TIM_PWM_Start(PWM_TIM, PWM_CH_LEFT_IN2);
    HAL_TIM_PWM_Start(PWM_TIM, PWM_CH_RIGHT_IN1);
    HAL_TIM_PWM_Start(PWM_TIM, PWM_CH_RIGHT_IN2);

    // 启动编码器接口（两个编码器）
    HAL_TIM_Encoder_Start(ENCODER_TIM_LEFT, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(ENCODER_TIM_RIGHT, TIM_CHANNEL_ALL);
    
    // 清零编码器计数器（避免初始值导致PID误判）
    __HAL_TIM_SET_COUNTER(ENCODER_TIM_LEFT, 0);
    __HAL_TIM_SET_COUNTER(ENCODER_TIM_RIGHT, 0);

    // 初始化左电机
    motor_left.encoder_tim = ENCODER_TIM_LEFT;
    motor_left.pwm_ch_in1 = PWM_CH_LEFT_IN1;
    motor_left.pwm_ch_in2 = PWM_CH_LEFT_IN2;
    motor_left.encoder_direction = 1;   // 正向（根据开环测试修正）
    PT1Filter_InitWithFreq(&motor_left.filter, FILTER_CUTOFF_FREQ, FILTER_SAMPLE_FREQ);
    PID_init(&motor_left.pid, PID_KP, PID_KI, PID_KD, PID_DT, PID_KI_LIMIT);
    motor_left.pid.target = 0.0f;
    motor_left.current_speed = 0.0f;
    motor_left.current_rpm = 0.0f;
    motor_left.pid_adjusted_speed = 0.0f;
    motor_left.final_pwm_output = 0.0f;
    motor_left.target_percent = 0.0f;

    // 初始化右电机
    motor_right.encoder_tim = ENCODER_TIM_RIGHT;
    motor_right.pwm_ch_in1 = PWM_CH_RIGHT_IN1;
    motor_right.pwm_ch_in2 = PWM_CH_RIGHT_IN2;
    motor_right.encoder_direction = 1;  // 正向（根据开环测试修正）
    PT1Filter_InitWithFreq(&motor_right.filter, FILTER_CUTOFF_FREQ, FILTER_SAMPLE_FREQ);
    PID_init(&motor_right.pid, PID_KP, PID_KI, PID_KD, PID_DT, PID_KI_LIMIT);
    motor_right.pid.target = 0.0f;
    motor_right.current_speed = 0.0f;
    motor_right.current_rpm = 0.0f;
    motor_right.pid_adjusted_speed = 0.0f;
    motor_right.final_pwm_output = 0.0f;
    motor_right.target_percent = 0.0f;

    // 初始状态：电机停止
    SetMotorPWMWithDirection(0, 1, PWM_CH_LEFT_IN1, PWM_CH_LEFT_IN2);
    SetMotorPWMWithDirection(0, 1, PWM_CH_RIGHT_IN1, PWM_CH_RIGHT_IN2);
}

/**
 * @brief 设置衰减模式
 */
void DRV8833_SetDecayMode(DecayMode mode)
{
    currentDecayMode = mode;
}

/**
 * @brief 设置编码器方向
 */
void DRV8833_SetEncoderDirection(MotorSelect motor, int8_t direction)
{
    // 参数检查：方向只能是1或-1
    if (direction != 1 && direction != -1) {
        return;  // 无效参数，不做任何操作
    }
    
    if (motor == MOTOR_LEFT) {
        motor_left.encoder_direction = direction;
    } else if (motor == MOTOR_RIGHT) {
        motor_right.encoder_direction = direction;
    }
}

/**
 * @brief 设置左电机目标速度
 */
void DRV8833_SetLeftSpeed(float percent)
{
    // 限幅保护
    if (percent < -MAX_PERCENT) percent = -MAX_PERCENT;
    if (percent > MAX_PERCENT) percent = MAX_PERCENT;

    // 保存百分比值
    motor_left.target_percent = percent;

    // 转换为实际速度值并设置给PID
    motor_left.pid.target = PercentToSpeed(percent);
}

/**
 * @brief 设置右电机目标速度
 */
void DRV8833_SetRightSpeed(float percent)
{
    // 限幅保护
    if (percent < -MAX_PERCENT) percent = -MAX_PERCENT;
    if (percent > MAX_PERCENT) percent = MAX_PERCENT;

    // 保存百分比值
    motor_right.target_percent = percent;

    // 转换为实际速度值并设置给PID
    motor_right.pid.target = PercentToSpeed(percent);
}

/**
 * @brief 设置双电机差速（用于巡线控制）
 */
void DRV8833_SetDifferential(float base_speed, float differential)
{
    // 限幅保护
    if (base_speed < -MAX_PERCENT) base_speed = -MAX_PERCENT;
    if (base_speed > MAX_PERCENT) base_speed = MAX_PERCENT;
    if (differential < -MAX_PERCENT) differential = -MAX_PERCENT;
    if (differential > MAX_PERCENT) differential = MAX_PERCENT;

    // 计算左右轮速度
    float left_speed = base_speed + differential;
    float right_speed = base_speed - differential;

    // 限幅保护
    if (left_speed < -MAX_PERCENT) left_speed = -MAX_PERCENT;
    if (left_speed > MAX_PERCENT) left_speed = MAX_PERCENT;
    if (right_speed < -MAX_PERCENT) right_speed = -MAX_PERCENT;
    if (right_speed > MAX_PERCENT) right_speed = MAX_PERCENT;

    // 设置左右轮速度
    DRV8833_SetLeftSpeed(left_speed);
    DRV8833_SetRightSpeed(right_speed);
}

/**
 * @brief 获取左电机实际RPM
 */
float DRV8833_GetLeftRPM(void)
{
    return COUNT_PER_10MS_TO_RPM(motor_left.current_speed);
}

/**
 * @brief 获取右电机实际RPM
 */
float DRV8833_GetRightRPM(void)
{
    return COUNT_PER_10MS_TO_RPM(motor_right.current_speed);
}

/**
 * @brief 获取左电机实际速度
 */
float DRV8833_GetLeftSpeed(void)
{
    return motor_left.current_speed;
}

/**
 * @brief 获取右电机实际速度
 */
float DRV8833_GetRightSpeed(void)
{
    return motor_right.current_speed;
}

/**
 * @brief 获取左电机目标速度
 */
float DRV8833_GetLeftTargetSpeed(void)
{
    return motor_left.target_percent;
}

/**
 * @brief 获取右电机目标速度
 */
float DRV8833_GetRightTargetSpeed(void)
{
    return motor_right.target_percent;
}

/**
 * @brief 获取左电机PID调整后的目标速度
 */
float DRV8833_GetLeftAdjustedSpeed(void)
{
    return motor_left.pid_adjusted_speed;
}

/**
 * @brief 获取右电机PID调整后的目标速度
 */
float DRV8833_GetRightAdjustedSpeed(void)
{
    return motor_right.pid_adjusted_speed;
}

/**
 * @brief 获取左电机PWM输出值
 */
float DRV8833_GetLeftPWMOutput(void)
{
    return motor_left.final_pwm_output;
}

/**
 * @brief 获取右电机PWM输出值
 */
float DRV8833_GetRightPWMOutput(void)
{
    return motor_right.final_pwm_output;
}

/**
 * @brief PID控制周期调用函数（处理双电机）
 */
void DRV8833_PID_ControlLoop(void)
{
    // 分别控制左右电机
    MotorPIDControlLoop(&motor_left);
    MotorPIDControlLoop(&motor_right);
}

/**
 * @brief 获取左电机目标转速（编码器计数/10ms）
 */
float DRV8833_GetLeftTargetRPM(void)
{
    return motor_left.pid.target;
}

/**
 * @brief 获取右电机目标转速（编码器计数/10ms）
 */
float DRV8833_GetRightTargetRPM(void)
{
    return motor_right.pid.target;
}

// 向后兼容的旧接口（单电机）
float DRV8833_GetCurrentRPM(void) { return DRV8833_GetLeftRPM(); }
float DRV8833_GetCurrentSpeed(void) { return DRV8833_GetLeftSpeed(); }
float DRV8833_GetTargetSpeed(void) { return DRV8833_GetLeftTargetSpeed(); }
float DRV8833_GetPWMOutput(void) { return DRV8833_GetLeftPWMOutput(); }
float DRV8833_GetPIDAdjustedSpeed(void) { return DRV8833_GetLeftAdjustedSpeed(); }
float DRV8833_GetTargetRPM(void) { return DRV8833_GetLeftTargetRPM(); }
void DRV8833_SetTargetSpeed(float percent) { DRV8833_SetLeftSpeed(percent); }
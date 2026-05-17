/**
  ******************************************************************************
  * @file    steering.c
  * @brief   转向控制模块实现
  ******************************************************************************
  */

#include "steering.h"
#include "drv8833.h"
#include "jy61p.h"
#include <math.h>

/* ==================== 全局变量定义 ==================== */

// 当前转向差速（供调试打印）
float g_turn = 0.0f;

/* ==================== 接口函数实现 ==================== */

/**
 * @brief 初始化转向控制
 * @note 初始化电机驱动
 */
void Steering_Init(void)
{
    // 初始化DRV8833电机驱动
    DRV8833_Init();
    
    // 初始化转向差速为0
    g_turn = 0.0f;
}

/**
 * @brief 转向控制（每10ms调用）
 * @param error 误差值，来自 g_error（范围约 -3.5 ~ +3.5）
 * @note 内部调用 DRV8833_SetDifferential 设置差速
 * 
 * 算法说明：
 * - 无滤波，直接使用原始误差，响应最快
 * - 死区处理：|error| < STEER_DEAD 时，turn = 0
 * - P + 平方P：turn = KP*error + KPP*error*|error|
 * - D项：KD * d(error)/dt
 * - 平方项用于大弯时增加增益
 * - 限幅到 ±STEER_MAX_DIFF
 */
void Steering_Control(float error)
{
    float turn;
    static float last_error = 0.0f;
    
    // ========== 死区处理 ==========
    // 误差小于死区阈值时，不转向
    if (fabsf(error) < STEER_DEAD)
    {
        turn = 0.0f;
        last_error = 0.0f;
    }
    else
    {
        // ========== P + 平方P 控制 ==========
        // 线性项：KP * error
        // 平方项：KPP * error * |error|（大弯增益更大）
        turn = STEER_KP * error + STEER_KPP * error * fabsf(error);
        
        // ========== D项控制 ==========
        // 用原始误差的变化率
        float d_term = (error - last_error) / 0.01f;  // 10ms周期
        turn += STEER_KD * d_term;
        
        last_error = error;
    }
    
    // ========== 陀螺仪阻尼 ==========
    // 与旋转方向相反的阻力，抑制过冲和直线摆动
    turn -= STEER_KDAMP * gyro_z;
    
    // ========== 限幅 ==========
    // 限制最大差速，防止电机输出饱和
    if (turn > STEER_MAX_DIFF)
    {
        turn = STEER_MAX_DIFF;
    }
    if (turn < -STEER_MAX_DIFF)
    {
        turn = -STEER_MAX_DIFF;
    }
    
    // 保存到全局变量（供调试打印）
    g_turn = turn;
    
    // ========== 调用底层差速接口 ==========
    // base_speed: 基础速度
    // turn: 差速（正值为左快右慢，负值为左慢右快）
    DRV8833_SetDifferential(STEER_BASE, turn);
}

/**
 * @brief 获取当前转向差速
 * @return 当前差速值
 */
float Steering_GetTurn(void)
{
    return g_turn;
}

/**
  ******************************************************************************
  * @file    error_pid.c
  * @brief   数字量误差计算模块实现
  ******************************************************************************
  */

#include "error_pid.h"

/* ==================== 全局变量定义 ==================== */

// 当前偏差，约 -3.5 ~ +3.5
float g_error = 0.0f;

// 丢线标志：1=当前丢线，0=正常
uint8_t g_lost = 0;

/* ==================== 内部变量 ==================== */

// 上次有效偏差值（丢线时使用）
static float last_error = 0.0f;

// 传感器物理坐标（等间距排列，相对坐标）
// 8个传感器位置：-3.5, -2.5, -1.5, -0.5, 0.5, 1.5, 2.5, 3.5
static const float sensor_pos[8] = {-4.7f, -3.5f, -1.5f, -0.5f, 0.5f, 1.5f, 3.5f, 4.7f};

/* ==================== 接口函数实现 ==================== */

/**
 * @brief 数字量质心计算函数
 * @param digital 输入8通道数字量数据（0=白，1=黑）
 * @return 位置偏差，范围约 -3.5 ~ +3.5，0代表黑线在正中间
 * @note 使用加权质心算法，无黑线时返回上次有效值
 */
float Error_Get_Digital(uint8_t digital[8])
{
    // 计算加权和与总和
    float sum = 0.0f;
    float weighted = 0.0f;
    
    for (int i = 0; i < 8; i++)
    {
        // 黑线(0)权重1，白底(1)权重0
        float weight = (digital[i] == 0) ? 1.0f : 0.0f;
        sum += weight;
        weighted += sensor_pos[i] * weight;
    }
    
    // 判断是否检测到黑线
    if (sum > 0.0f)
    {
        // 有线，清除丢线标志
        g_lost = 0;
        
        // 有效检测，计算质心位置
        float error = weighted / sum;
        
        // 保存为上次有效值
        last_error = error;
        
        return error;
    }
    else
    {
        // 丢线，置位标志
        g_lost = 1;
        
        // 返回上次有效值
        // 如果从未有过有效值，last_error 初始为 0.0f
        return last_error;
    }
}

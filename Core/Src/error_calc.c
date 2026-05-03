/**
  ******************************************************************************
  * @file    error_calc.c
  * @brief   归一化误差计算模块实现
  ******************************************************************************
  */

#include "error_calc.h"
#include "calibrate.h"

/* ==================== 全局变量定义 ==================== */

// 当前偏差，约 -3.5 ~ +3.5
float g_error = 0.0f;

// 当前8通道归一化值，0~10连续值
float g_value[8] = {0.0f};

// 当前黑度总和（用于判断丢线）
float g_sum = 0.0f;

/* ==================== 内部变量 ==================== */

// 上次有效偏差值（丢线时使用）
static float last_error = 0.0f;

// 传感器物理坐标（等间距排列，相对坐标）
// 8个传感器位置：-3.5, -2.5, -1.5, -0.5, 0.5, 1.5, 2.5, 3.5
static const float sensor_pos[8] = {-3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f};

/* ==================== 接口函数实现 ==================== */

/**
 * @brief 归一化函数
 * @param adc   输入8通道原始ADC值
 * @param value 输出归一化值 0~10（连续值）
 * @note 公式：value[i] = (adc[i] - white_min[i]) / (range[i] / 10)
 *       全白→0，全黑→10
 */
void Error_Normalize(uint16_t adc[8], float value[8])
{
    for (int i = 0; i < 8; i++)
    {
        // 如果未校准，输出0
        if (g_calib_done == 0)
        {
            value[i] = 0.0f;
            continue;
        }
        
        // 计算该通道的动态范围
        float range = (float)(g_black_max[i] - g_white_min[i]);
        
        // 防止范围过小（最小10，避免除零）
        if (range < 10.0f)
        {
            range = 10.0f;
        }
        
        // 计算单位像素刻度（range / 10）
        float unit = range / 10.0f;
        
        // 归一化计算：(adc - white_min) / unit
        value[i] = ((float)adc[i] - (float)g_white_min[i]) / unit;
        
        // 限幅到 0~10
        if (value[i] < 0.0f)
        {
            value[i] = 0.0f;
        }
        if (value[i] > 10.0f)
        {
            value[i] = 10.0f;
        }
    }
}

/**
 * @brief 加权质心计算函数
 * @param value 输入归一化值数组 0~10
 * @return 位置偏差，范围约 -3.5 ~ +3.5，0代表黑线在正中间
 * @note sum > 0.3 时计算质心，否则返回上次有效值（丢线处理）
 */
float Error_CalcPosition(float value[8])
{
    // 计算加权和与总和
    float sum = 0.0f;
    float weighted = 0.0f;
    
    for (int i = 0; i < 8; i++)
    {
        sum += value[i];
        weighted += sensor_pos[i] * value[i];
    }
    
    // 保存总和到全局变量（供调试）
    g_sum = sum;
    
    // 判断是否检测到黑线
    if (sum > 0.3f)
    {
        // 有效检测，计算质心位置
        float error = weighted / sum;
        
        // 保存为上次有效值
        last_error = error;
        
        return error;
    }
    else
    {
        // 丢线，返回上次有效值
        // 如果从未有过有效值，last_error 初始为 0.0f
        return last_error;
    }
}

/**
 * @brief 综合接口函数（一步得到偏差）
 * @param adc 输入8通道原始ADC值
 * @return 位置偏差，范围约 -3.5 ~ +3.5
 * @note 内部调用 Normalize + CalcPosition，结果存入全局变量
 */
float Error_Get(uint16_t adc[8])
{
    // 临时数组存储归一化值
    float temp_value[8];
    
    // 步骤1：归一化
    Error_Normalize(adc, temp_value);
    
    // 步骤2：计算质心偏差
    float error = Error_CalcPosition(temp_value);
    
    // 步骤3：将归一化值存入全局变量（供调试打印）
    for (int i = 0; i < 8; i++)
    {
        g_value[i] = temp_value[i];
    }
    
    // 返回偏差值
    return error;
}

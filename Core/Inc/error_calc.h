/**
  ******************************************************************************
  * @file    error_calc.h
  * @brief   归一化误差计算模块
  ******************************************************************************
  * @attention
  * 
  * 功能说明：
  * - 将8路红外ADC值归一化为0~10连续值
  * - 使用加权质心计算黑线位置偏差
  * - 输出偏差范围约 -3.5 ~ +3.5
  * 
  * 前置条件：
  * - 已完成校准，g_calib_done == 1
  * - g_white_min[8] 和 g_black_max[8] 有效
  * 
  ******************************************************************************
  */

#ifndef __ERROR_CALC_H
#define __ERROR_CALC_H

#include <stdint.h>

/* ==================== 全局变量声明 ==================== */

// 当前偏差，约 -3.5 ~ +3.5，0代表黑线在正中间
extern float g_error;

// 当前8通道归一化值，0~10连续值
extern float g_value[8];

// 当前黑度总和（用于判断丢线，>0.3表示有效）
extern float g_sum;

/* ==================== 接口函数声明 ==================== */

/**
 * @brief 归一化函数
 * @param adc   输入8通道原始ADC值
 * @param value 输出归一化值 0~10（连续值）
 * @note 公式：value[i] = (adc[i] - white_min[i]) / (range[i] / 10)
 *       全白→0，全黑→10
 */
void Error_Normalize(uint16_t adc[8], float value[8]);

/**
 * @brief 加权质心计算函数
 * @param value 输入归一化值数组 0~10
 * @return 位置偏差，范围约 -3.5 ~ +3.5，0代表黑线在正中间
 * @note sum > 0.3 时计算质心，否则返回上次有效值（丢线处理）
 */
float Error_CalcPosition(float value[8]);

/**
 * @brief 综合接口函数（一步得到偏差）
 * @param adc 输入8通道原始ADC值
 * @return 位置偏差，范围约 -3.5 ~ +3.5
 * @note 内部调用 Normalize + CalcPosition，结果存入全局变量
 */
float Error_Get(uint16_t adc[8]);

#endif /* __ERROR_CALC_H */

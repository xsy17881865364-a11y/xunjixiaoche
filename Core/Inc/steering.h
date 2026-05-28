/**
  ******************************************************************************
  * @file    steering.h
  * @brief   转向控制模块（基于误差的差速控制）
  ******************************************************************************
  * @attention
  * 
  * 功能说明：
  * - 根据误差值计算转向差速
  * - 使用 P + 平方P 控制算法
  * - 调用 drv8833 的差速接口
  * 
  * 前置条件：
  * - 已完成校准，g_error 可用
  * - drv8833 模块已初始化
  * 
  ******************************************************************************
  */

#ifndef __STEERING_H
#define __STEERING_H

#include <stdint.h>

/* ==================== 可调参数 ==================== */

#define STEER_KP       0.35f     // 线性比例系数
#define STEER_KPP      0.025f     // 平方项系数（大弯增益）
#define STEER_KD       0.012f     // 微分项系数
#define STEER_DEAD     5.0f    // 死区阈值
#define STEER_BASE     55.0f    // 基础速度百分比
#define STEER_MAX_DIFF 80.0f    // 最大差速百分比
#define STEER_KDAMP    0.0750f    // 陀螺仪阻尼系数，抑制过冲和摆动

/* ==================== 全局变量声明 ==================== */

// 当前转向差速（供调试打印）
extern float g_turn;

/* ==================== 接口函数声明 ==================== */

/**
 * @brief 初始化转向控制
 * @note 初始化电机驱动
 */
void Steering_Init(void);

/**
 * @brief 转向控制（每10ms调用）
 * @param error 误差值，来自 g_error（范围约 -35.0 ~ +35.0）
 * @note 内部调用 DRV8833_SetDifferential 设置差速
 */
void Steering_Control(float error);

/**
 * @brief 获取当前转向差速
 * @return 当前差速值
 */
float Steering_GetTurn(void);

#endif /* __STEERING_H */

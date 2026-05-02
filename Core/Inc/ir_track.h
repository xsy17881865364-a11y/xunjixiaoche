/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    ir_track.h
  * @brief   8路红外循迹模块驱动头文件
  ******************************************************************************
  * @attention
  * 适用于8路红外循迹模块，通过串口通信
  * 数据格式：
  *   - 数字量: $D,x1:0,x2:1,x3:0,x4:0,x5:0,x6:0,x7:0,x8:0#
  *   - 模拟量: $A,x1:4096,x2:2048,x3:0,x4:4096...x8:4096#
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __IR_TRACK_H__
#define __IR_TRACK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 红外探头数量 */
#define IR_SENSOR_COUNT 8

/* 接收缓冲区大小 */
#define IR_PACKAGE_SIZE 100

/* 数据类型定义 */
typedef struct {
    uint8_t digital[IR_SENSOR_COUNT];   // 数字量数据 (0=白线, 1=黑线)
    uint16_t analog[IR_SENSOR_COUNT];   // 模拟量数据 (0~4096)
    uint8_t digital_valid;              // 数字量数据有效标志
    uint8_t analog_valid;               // 模拟量数据有效标志
} IR_SensorData_t;

/* 全局变量声明 */
extern uint8_t g_new_package_flag;      // 接收到新数据包标志
extern uint8_t g_Dmode_Data;            // 数字型数据标志
extern uint8_t g_Amode_Data;            // 模拟型数据标志
extern uint8_t IR_Data_number[];        // 数字值数组
extern uint16_t IR_Data_Anglo[];        // 模拟值数组

/* 初始化红外循迹模块 */
void IR_Track_Init(void);

/* 发送控制命令启动数据上报 */
void IR_Track_SendControl(uint8_t adjust, uint8_t aData, uint8_t dData);

/* 处理接收到的单字节数据 (在串口中断中调用) */
void IR_Track_ProcessByte(uint8_t rxtemp);

/* 处理数字型数据包 */
void IR_Track_DealDigitalData(void);

/* 处理模拟型数据包 */
void IR_Track_DealAnalogData(void);

/* 获取传感器数据结构 */
IR_SensorData_t* IR_Track_GetData(void);

/* 获取黑线位置 (-4~4, 0为中心, 负数偏左, 正数偏右) */
int8_t IR_Track_GetLinePosition(void);

/* 检查是否有黑线检测 */
uint8_t IR_Track_HasLine(void);

/* 将数据转发到调试串口 */
void IR_Track_ForwardToDebug(void);

#ifdef __cplusplus
}
#endif

#endif /* __IR_TRACK_H__ */

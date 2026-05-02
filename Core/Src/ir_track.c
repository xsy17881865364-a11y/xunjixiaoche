/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    ir_track.c
  * @brief   8路红外循迹模块驱动实现
  ******************************************************************************
  */
/* USER CODE END Header */

#include "ir_track.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* 接收缓冲区 */
static uint8_t rx_buff[IR_PACKAGE_SIZE];
static uint8_t new_package[IR_PACKAGE_SIZE];

/* 全局变量 */
uint8_t g_new_package_flag = 0;    // 接收到新数据包标志
uint8_t g_Dmode_Data = 0;          // 数字型数据标志
uint8_t g_Amode_Data = 0;          // 模拟型数据标志
uint8_t IR_Data_number[IR_SENSOR_COUNT];   // 数字值数组
uint16_t IR_Data_Anglo[IR_SENSOR_COUNT];   // 模拟值数组

/* 传感器数据结构 */
static IR_SensorData_t sensor_data;

/* 接收字节变量 (非static，供main.c的串口中断使用) */
uint8_t ir_rx_byte;

/**
  * @brief  初始化红外循迹模块
  */
void IR_Track_Init(void) {
    // 清零所有数据
    memset(rx_buff, 0, sizeof(rx_buff));
    memset(new_package, 0, sizeof(new_package));
    memset(IR_Data_number, 0, sizeof(IR_Data_number));
    memset(IR_Data_Anglo, 0, sizeof(IR_Data_Anglo));
    memset(&sensor_data, 0, sizeof(sensor_data));
    
    g_new_package_flag = 0;
    g_Dmode_Data = 0;
    g_Amode_Data = 0;
    
    // 启动串口接收中断 (使用USART3连接红外模块)
    HAL_UART_Receive_IT(&huart3, &ir_rx_byte, 1);
}

/**
  * @brief  发送控制命令
  * @param  adjust: 1=校准, 0=不校准
  * @param  aData: 1=使能模拟量, 0=禁用
  * @param  dData: 1=使能数字量, 0=禁用
  */
void IR_Track_SendControl(uint8_t adjust, uint8_t aData, uint8_t dData) {
    uint8_t send_buf[8] = "$0,0,0#";
    
    if (adjust == 1) {
        send_buf[1] = '1';
    }
    
    if (aData == 1) {
        send_buf[3] = '1';
        g_Amode_Data = 1;
    } else {
        g_Amode_Data = 0;
    }
    
    if (dData == 1) {
        send_buf[5] = '1';
        g_Dmode_Data = 1;
    } else {
        g_Dmode_Data = 0;
    }
    
    // 发送命令到红外模块 (USART3)
    HAL_UART_Transmit(&huart3, send_buf, 7, 100);
}

/**
  * @brief  处理接收到的单字节数据 (在串口中断中调用)
  * @param  rxtemp: 接收到的字节
  */
void IR_Track_ProcessByte(uint8_t rxtemp) {
    static uint8_t g_start = 0;
    static uint8_t step = 0;
    
    if (rxtemp == '$') {
        // 开始接收
        g_start = 1;
        rx_buff[0] = rxtemp;
        step = 1;
    } else {
        if (g_start == 0) {
            return;
        } else {
            rx_buff[step] = rxtemp;
            step++;
            
            if (rxtemp == '#') {
                // 接收结束
                g_start = 0;
                step = 0;
                // 复制数据包
                memcpy(new_package, rx_buff, IR_PACKAGE_SIZE);
                g_new_package_flag = 1;
                // 清空接收缓冲区
                memset(rx_buff, 0, IR_PACKAGE_SIZE);
            }
            
            if (step >= IR_PACKAGE_SIZE) {
                // 数据异常，重置
                g_start = 0;
                step = 0;
                memset(rx_buff, 0, IR_PACKAGE_SIZE);
            }
        }
    }
}

/**
  * @brief  处理数字型数据包
  *         数据格式: $D,x1:0,x2:0,x3:0,x4:0,x5:0,x6:0,x7:0,x8:0#
  */
void IR_Track_DealDigitalData(void) {
    if (new_package[1] != 'D') {
        return;  // 不是数字型数据
    }
    
    // 解析数字值: x1:0,x2:1,... 位置在 6, 11, 16, 21, 26, 31, 36, 41
    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
        IR_Data_number[i] = (new_package[6 + i * 5] - '0');
        sensor_data.digital[i] = IR_Data_number[i];
    }
    
    sensor_data.digital_valid = 1;
    memset(new_package, 0, IR_PACKAGE_SIZE);
}

/**
  * @brief  处理模拟型数据包
  *         数据格式: $A,x1:1000,x2:3450,x3:40,x4:450,x5:110,x6:4096,x7:780,x8:80#
  */
void IR_Track_DealAnalogData(void) {
    if (new_package[1] != 'A') {
        return;  // 不是模拟型数据
    }
    
    // 以逗号分割解析
    char *token;
    char temp_buf[IR_PACKAGE_SIZE];
    
    // 复制数据，去掉结尾的 '#'
    memset(temp_buf, 0, sizeof(temp_buf));
    strncpy(temp_buf, (char*)new_package, strlen((char*)new_package) - 1);
    
    // 跳过 "$A,"
    token = strtok(temp_buf, ",");
    if (token == NULL) return;
    
    // 解析每个 xN:value
    for (int i = 0; i < IR_SENSOR_COUNT; i++) {
        token = strtok(NULL, ",");
        if (token == NULL) break;
        
        // 查找冒号
        char *colon = strchr(token, ':');
        if (colon != NULL) {
            IR_Data_Anglo[i] = atoi(colon + 1);
            sensor_data.analog[i] = IR_Data_Anglo[i];
        }
    }
    
    sensor_data.analog_valid = 1;
    memset(new_package, 0, IR_PACKAGE_SIZE);
}

/**
  * @brief  获取传感器数据结构
  * @return 传感器数据指针
  */
IR_SensorData_t* IR_Track_GetData(void) {
    return &sensor_data;
}

/**
  * @brief  获取黑线位置
  * @return -4~4, 0为中心, 负数偏左, 正数偏右
  */
int8_t IR_Track_GetLinePosition(void) {
    if (!sensor_data.digital_valid) {
        return 0;
    }
    
    // 计算加权位置
    int32_t weighted_sum = 0;
    int32_t count = 0;
    
    for (int i = 0; i < IR_SENSOR_COUNT; i++) {
        if (sensor_data.digital[i]) {
            // 位置权重: -4, -3, -2, -1, 1, 2, 3, 4
            int8_t pos = (i < 4) ? (i - 4) : (i - 3);
            weighted_sum += pos;
            count++;
        }
    }
    
    if (count == 0) {
        return 0;
    }
    
    return (int8_t)(weighted_sum / count);
}

/**
  * @brief  检查是否有黑线检测
  * @return 1=有黑线, 0=无黑线
  */
uint8_t IR_Track_HasLine(void) {
    if (!sensor_data.digital_valid) {
        return 0;
    }
    
    for (int i = 0; i < IR_SENSOR_COUNT; i++) {
        if (sensor_data.digital[i]) {
            return 1;
        }
    }
    
    return 0;
}

/**
  * @brief  将数据转发到调试串口 (USART1)
  */
void IR_Track_ForwardToDebug(void) {
    // 输出数字量数据
    if (sensor_data.digital_valid) {
        printf("Digital: x1:%d,x2:%d,x3:%d,x4:%d,x5:%d,x6:%d,x7:%d,x8:%d\r\n",
               IR_Data_number[0], IR_Data_number[1], IR_Data_number[2], IR_Data_number[3],
               IR_Data_number[4], IR_Data_number[5], IR_Data_number[6], IR_Data_number[7]);
    }
    
    // 输出模拟量数据
    if (sensor_data.analog_valid) {
        printf("Analog:  x1:%d,x2:%d,x3:%d,x4:%d,x5:%d,x6:%d,x7:%d,x8:%d\r\n",
               IR_Data_Anglo[0], IR_Data_Anglo[1], IR_Data_Anglo[2], IR_Data_Anglo[3],
               IR_Data_Anglo[4], IR_Data_Anglo[5], IR_Data_Anglo[6], IR_Data_Anglo[7]);
    }
    
    // 输出黑线位置
    if (sensor_data.digital_valid) {
        int8_t pos = IR_Track_GetLinePosition();
        printf("Line Position: %d (", pos);
        if (pos < 0) {
            printf("偏左");
        } else if (pos > 0) {
            printf("偏右");
        } else {
            printf("中心");
        }
        printf(")\r\n");
    }
}

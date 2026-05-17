/**
  ******************************************************************************
  * @file    gray_sensor.c
  * @brief   新灰度传感器模块实现（偏航量模式）
  ******************************************************************************
  */

#include "gray_sensor.h"

/* ==================== 全局变量定义 ==================== */
int16_t g_offset = 0;       // 偏航量，范围 -820 ~ +820
uint8_t g_digital = 0;      // 数字量，8路探头状态
uint8_t g_gray_ready = 0;   // 新数据帧就绪标志
float g_error = 0.0f;       // 归一化后的偏差

/* ==================== 内部变量 ==================== */
static uint8_t gray_rx_buf[8];
static uint8_t gray_rx_index = 0;
static uint8_t gray_rx_state = 0;

/* ==================== 接口函数实现 ==================== */

void GraySensor_Init(void)
{
    g_offset = 0;
    g_digital = 0;
    g_gray_ready = 0;
    g_error = 0.0f;
    gray_rx_index = 0;
    gray_rx_state = 0;
}

void GraySensor_ProcessByte(uint8_t byte)
{
    // ========== 帧头检测 ==========
    if (gray_rx_state == 0)
    {
        if (byte == 0x7E)
        {
            gray_rx_buf[0] = byte;
            gray_rx_index = 1;
            gray_rx_state = 1;
        }
        return;
    }
    else if (gray_rx_state == 1)
    {
        if (byte == 0x7E)
        {
            gray_rx_buf[1] = byte;
            gray_rx_index = 2;
            gray_rx_state = 2;
        }
        else
        {
            gray_rx_state = 0;
            gray_rx_index = 0;
        }
        return;
    }
    
    // ========== 数据接收（state == 2） ==========
    gray_rx_buf[gray_rx_index] = byte;
    gray_rx_index++;
    
    if (gray_rx_index >= 8)
    {
        if (gray_rx_buf[6] == 0xE7 && gray_rx_buf[7] == 0xE7)
        {
            uint8_t mode = gray_rx_buf[2];
            
            if (mode & 0x01)
            {
                g_offset = (int16_t)((uint16_t)gray_rx_buf[4] << 8 | (uint16_t)gray_rx_buf[3]);
            }
            
            g_digital = gray_rx_buf[5];
            g_gray_ready = 1;
        }
        
        gray_rx_state = 0;
        gray_rx_index = 0;
    }
}

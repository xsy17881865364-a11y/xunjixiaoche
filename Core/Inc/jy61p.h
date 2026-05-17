#ifndef __JY61P_H
#define __JY61P_H

#include "main.h" 

void jy61p_ReceiveData(uint8_t RxData);

extern float Roll,Pitch,Yaw;
extern float gyro_z;  // Z轴角速度，单位：°/s

#endif

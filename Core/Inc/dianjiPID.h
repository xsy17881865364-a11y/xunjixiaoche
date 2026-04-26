#ifndef __dianjiPID_H
#define __dianjiPID_H

//PID结构体
typedef struct {
  //基础参数
  float kp;
  float ki;
  float kd;

  float ki_limit;//积分限幅

  float dt;      //采样时间(s)

  float target;         //目标速度（你想要的速度）
  float LastError;      //上一次误差
  float PrevError;     //上上一次误差
  float integral;      // 积分值
  float current;        // 当前值
  float error;          // 当前误差f
  float out;            //输出
}PID;

void PID_init(PID *pid, float kp, float ki, float kd, float dt, float ki_limit);//pid初始化
float  PID_location(PID* pid, float current_value);//位置式PID

#endif


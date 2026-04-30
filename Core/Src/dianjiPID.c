#include "dianjiPID.h"
#include "math.h"
/*
PID:传入PID对象
kp：比例
ki: 积分
kd: 微分
dt: 执行频率
ki_limit:积分限幅
*/
void PID_init(PID *pid, float kp, float ki, float kd, float dt, float ki_limit)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->dt = dt; // 时间间隔

    pid->ki_limit = ki_limit; // 积分限幅

    pid->target = 0.0f;
    pid->LastError = 0;
    pid->PrevError = 0;
    pid->integral = 0.0f;
    pid->current = 0.0f;
    pid->error = 0.0f;
    pid->out   = 0.0f;
}

/*位置式PID
PID:PID对象
current_value:当前值
*/
/*位置式PID
PID:PID对象
current_value:当前值
*/
float PID_location(PID* pid, float current_value) {
  // 计算当前误差
  pid->current = current_value;
  pid->error = pid->target - current_value;

  // 积分项累加（误差 × 时间）
  pid->integral += pid->error * pid->dt;

  // 抗积分饱和：限制积分项的范围
  if(pid->integral >= pid->ki_limit) {
    pid->integral = pid->ki_limit;
  } else if(pid->integral <= -pid->ki_limit) {
    pid->integral = -pid->ki_limit;
  }

  // 计算微分项（误差变化率）
  float derivative = (pid->error - pid->LastError) / pid->dt;
  pid->out = pid->kp * pid->error + pid->ki * pid->integral + pid->kd * derivative;
  pid->LastError = pid->error;

  return pid->out;
}


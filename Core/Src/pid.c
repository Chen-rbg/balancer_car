#include "pid.h"
void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_max, float int_max)
{
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->out_max = out_max;
  pid->int_max = int_max;
  PID_Reset(pid);
}
void PID_Reset(PID_t *pid)
{
    pid->err=0;
    pid->err_last=0;
    pid->integral=0;
    pid->output=0;
    pid->target=0;
    pid->actual=0;
}
float PID_Calc(PID_t *pid, float target, float actual, float dt)
{
    float derr;// 微分
    if (dt<=0.0f) return pid->output; // 避免除零
    pid->target=target;
    pid->actual=actual;
    pid->err=pid->target-pid->actual;
    pid->integral+=pid->err*dt;
    // 积分限幅
    if (pid->integral>pid->int_max) pid->integral=pid->int_max;
    else if (pid->integral<-pid->int_max) pid->integral=-pid->int_max;
    derr=(pid->err-pid->err_last)/dt;// 微分
    pid->err_last=pid->err;// 保存上次误差
    pid->output = pid->kp*pid->err + pid->ki*pid->integral + pid->kd*derr;// 三项加权求和
    // 输出限幅
    if(pid->output>pid->out_max) pid->output=pid->out_max;
    if(pid->output<-pid->out_max) pid->output=-pid->out_max;
    return pid->output;
}
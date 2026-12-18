#ifndef __PID_H
#define __PID_H
#include "main.h"
// PID控制器结构体
typedef struct {
    float target; // 目标值
    float actual; // 当前反馈值
    float kp; // 比例系数
    float ki; // 积分系数
    float kd; // 微分系数
    float err; // 当前误差
    float err_last; // 上次误差
    float integral; // 误差累积
    float output; // 本次输出
    float out_max; // 输出限幅绝对值
    float int_max; // 积分限幅绝对值
} PID_t;
// 初始化:填参数并清零内部状态
void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_max, float int_max);
// 计算:传入目标和反馈,返回输出
float PID_Calc(PID_t *pid, float target, float actual, float dt);
// 清零累积状态(切换或倾倒保护时用)
void PID_Reset(PID_t *pid);
#endif

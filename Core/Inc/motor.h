#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

// 输入范围：-1000q全速反转 ~ +1000 全速正转，0停止
#define MOTOR_MAX  1000

void Motor_Init(void);
void Motor_Set(int16_t left, int16_t right);
void Motor_Stop(void);

#endif

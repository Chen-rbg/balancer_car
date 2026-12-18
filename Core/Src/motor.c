#include "motor.h"
#include "tim.h"
// 左轮：DIR = PB0(AIN1) PWM = PA6(TIM3_CH1)
// 右轮：DIR = PB1(AIN2) PWM = PA7(TIM3_CH2)
static void set_one(int16_t speed, uint16_t dir_pin, uint32_t channel)
{
    uint16_t duty;
    if (speed>MOTOR_MAX) speed=MOTOR_MAX;
    if (speed<-MOTOR_MAX) speed=-MOTOR_MAX;
    if (speed>=0) {
        HAL_GPIO_WritePin(GPIOB, dir_pin, GPIO_PIN_SET);
        duty=(uint16_t)(speed*7199/MOTOR_MAX);
    } else {
        HAL_GPIO_WritePin(GPIOB, dir_pin, GPIO_PIN_RESET);
        duty=(uint16_t)(-speed*7199/MOTOR_MAX);
    }
    __HAL_TIM_SET_COMPARE(&htim3, channel, duty);
}
void Motor_Init(void)
{
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
}
void Motor_Set(int16_t left, int16_t right)
{
    set_one(left, AIN1_Pin, TIM_CHANNEL_1);
    set_one(right, AIN2_Pin, TIM_CHANNEL_2);
}
void Motor_Stop(void)
{
    Motor_Set(0, 0);
}

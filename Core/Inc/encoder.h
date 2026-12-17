#ifndef __ENCODER_H
#define __ENCODER_H

#include "main.h"

// 电机参数
#define ENCODER_PPR       11       // 编码器 A 相线数(每圈脉冲数)
#define ENCODER_4X        4        // 四倍频，固定 4
#define GEAR_RATIO        35.5f    // 减速比 1:35.5
#define WHEEL_DIAMETER_M  0.065f   // 轮子直径(米)

// 轮子转一圈对应的编码器计数
#define COUNTS_PER_REV    ((float)(ENCODER_PPR * ENCODER_4X) * GEAR_RATIO)

// 方向修正：正转读到负速度就把对应的 1 改成 -1
#define ENC_LEFT_DIR     1
#define ENC_RIGHT_DIR    1

typedef struct {
    int16_t  delta;      // 本周期脉冲增量(带符号)
    int32_t  total;      // 累计脉冲(带符号)
    float    speed_rps;  // 转速，转/秒
    float    speed_mps;  // 线速度，m/s
    uint16_t last;       // 上次计数器值
} Encoder_t;

extern Encoder_t g_enc_left;   // 左轮：TIM1 CH1/CH2 = PA8/PA9
extern Encoder_t g_enc_right;  // 右轮：TIM2 CH1/CH2 = PA0/PA1

// 启动计数，外设初始化后调用一次
void Encoder_Init(void);

// 每控制周期调用：读CNT算增量和速度；dt为周期秒数(5ms传0.005f)
void Encoder_Update(Encoder_t *enc, TIM_HandleTypeDef *htim, int8_t dir, float dt);

#endif

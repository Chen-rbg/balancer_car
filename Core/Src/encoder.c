#include "encoder.h"
#include "tim.h"

Encoder_t g_enc_left;
Encoder_t g_enc_right;

static void enc_reset(Encoder_t *enc)
{
    enc->delta = 0;
    enc->total = 0;
    enc->speed_rps = 0.0f;
    enc->speed_mps = 0.0f;
    enc->last = 0;
}

void Encoder_Init(void)
{
    enc_reset(&g_enc_left);
    enc_reset(&g_enc_right);

    // 启动编码器计数（CHANNEL_ALL 对编码器模式即可）
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
}

void Encoder_Update(Encoder_t *enc, TIM_HandleTypeDef *htim, int8_t dir, float dt)
{
    // 读当前计数值，强转 int16_t 后与上次相减。
    // 即使 65535 跳到 0，int16_t 运算也能自动得到正确的 +1。
    uint16_t raw = __HAL_TIM_GET_COUNTER(htim);
    int16_t  cur  = (int16_t)raw;
    int16_t  diff = (int16_t)(cur - (int16_t)enc->last);
    enc->last = raw;

    enc->delta  = (int16_t)(diff * dir);
    enc->total += enc->delta;

    // 电机轴转速 = 每周期脉冲 / 每圈脉冲 / 周期秒数
    enc->speed_rps = (float)enc->delta / COUNTS_PER_REV / dt;
    // 线速度 = 角速度 × π × 轮径
    enc->speed_mps = enc->speed_rps * 3.14159265f * WHEEL_DIAMETER_M;
}

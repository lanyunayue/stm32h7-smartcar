/**
 * @file encoder.c
 * @brief 编码器测速：每 10ms 读取一次 TIM3/TIM4 计数差并换算成 cm/s
 */

#include "encoder.h"

#define ENCODER_DT_S   0.01f

extern TIM_HandleTypeDef htim3;   /* 左轮编码器 */
extern TIM_HandleTypeDef htim4;   /* 右轮编码器 */

static uint16_t s_last_left = 0;
static uint16_t s_last_right = 0;
static float s_left_speed = 0.0f;
static float s_right_speed = 0.0f;

static float counts_to_cm_s(uint16_t now, uint16_t last, float cpr)
{
    int16_t delta = (int16_t)(now - last);
    float circumference = 3.1415926f * WHEEL_DIAMETER_CM;
    return ((float)delta / cpr) * circumference / ENCODER_DT_S;
}

void Encoder_Init(void)
{
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    s_last_left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    s_last_right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    s_left_speed = 0.0f;
    s_right_speed = 0.0f;
}

void Encoder_Update(void)
{
    uint16_t now_left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    uint16_t now_right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

    s_left_speed = counts_to_cm_s(now_left, s_last_left, ENCODER_LEFT_CPR);
    s_right_speed = counts_to_cm_s(now_right, s_last_right, ENCODER_RIGHT_CPR);
    s_last_left = now_left;
    s_last_right = now_right;
}

float Encoder_GetLeftSpeed(void)
{
    return s_left_speed;
}

float Encoder_GetRightSpeed(void)
{
    return s_right_speed;
}

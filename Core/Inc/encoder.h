/**
 * @file encoder.h
 * @brief 增量式编码器测速（TIM3 左轮 / TIM4 右轮，编码器模式）
 */

#ifndef __ENCODER_H
#define __ENCODER_H

#include "main.h"

/* 按实际电机和轮径修改：编码器线数 × 减速比 × 4（四倍频） */
#define ENCODER_LEFT_CPR       1320.0f
#define ENCODER_RIGHT_CPR      1320.0f
#define WHEEL_DIAMETER_CM      6.5f

void Encoder_Init(void);
void Encoder_Update(void);
float Encoder_GetLeftSpeed(void);
float Encoder_GetRightSpeed(void);

#endif /* __ENCODER_H */

/**
 * @file motor.h
 * @brief 电机驱动接口（PWM + 方向 GPIO）
 */

#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

typedef enum {
    MOTOR_STOP = 0,
    MOTOR_FORWARD,
    MOTOR_BACKWARD
} MotorDir_t;

typedef enum {
    MOTOR_LEFT = 0,
    MOTOR_RIGHT = 1
} MotorID_t;

typedef struct {
    TIM_HandleTypeDef *htim_pwm;
    uint32_t pwm_channel;
    GPIO_TypeDef *dir_port1;
    uint16_t dir_pin1;
    GPIO_TypeDef *dir_port2;
    uint16_t dir_pin2;
} MotorConfig_t;

void Motor_Init(void);
/* 设置占空比大小 0~100，方向由 Motor_SetDirection 决定 */
void Motor_SetSpeed(MotorID_t motor, float speed_percent);
void Motor_SetDirection(MotorID_t motor, MotorDir_t dir);
void Motor_Stop(MotorID_t motor);
void Motor_StopAll(void);
/* 带符号占空比：正数前进，负数后退，范围 -100~+100 */
void Motor_Drive(float left_percent, float right_percent);

#endif /* __MOTOR_H */

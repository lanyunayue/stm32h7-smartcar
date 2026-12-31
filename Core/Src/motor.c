/**
 * @file motor.c
 * @brief 双路电机驱动：TIM2 CH1/CH2 PWM + PA2~PA5 方向 GPIO
 */

#include "motor.h"

extern TIM_HandleTypeDef htim2;

#define MOTOR_LEFT_IN1_PORT    GPIOA
#define MOTOR_LEFT_IN1_PIN     GPIO_PIN_2
#define MOTOR_LEFT_IN2_PORT    GPIOA
#define MOTOR_LEFT_IN2_PIN     GPIO_PIN_3
#define MOTOR_RIGHT_IN1_PORT   GPIOA
#define MOTOR_RIGHT_IN1_PIN    GPIO_PIN_4
#define MOTOR_RIGHT_IN2_PORT   GPIOA
#define MOTOR_RIGHT_IN2_PIN    GPIO_PIN_5

static MotorDir_t s_direction[2] = {MOTOR_STOP, MOTOR_STOP};

static void Motor_WriteDirectionPins(MotorID_t motor, MotorDir_t dir)
{
    GPIO_TypeDef *port1 = (motor == MOTOR_LEFT) ? MOTOR_LEFT_IN1_PORT : MOTOR_RIGHT_IN1_PORT;
    uint16_t pin1 = (motor == MOTOR_LEFT) ? MOTOR_LEFT_IN1_PIN : MOTOR_RIGHT_IN1_PIN;
    GPIO_TypeDef *port2 = (motor == MOTOR_LEFT) ? MOTOR_LEFT_IN2_PORT : MOTOR_RIGHT_IN2_PORT;
    uint16_t pin2 = (motor == MOTOR_LEFT) ? MOTOR_LEFT_IN2_PIN : MOTOR_RIGHT_IN2_PIN;

    if (dir == MOTOR_FORWARD) {
        HAL_GPIO_WritePin(port1, pin1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(port2, pin2, GPIO_PIN_RESET);
    } else if (dir == MOTOR_BACKWARD) {
        HAL_GPIO_WritePin(port1, pin1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port2, pin2, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(port1, pin1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port2, pin2, GPIO_PIN_RESET);
    }
}

static void Motor_WriteDuty(MotorID_t motor, float duty_percent)
{
    uint32_t channel = (motor == MOTOR_LEFT) ? TIM_CHANNEL_1 : TIM_CHANNEL_2;
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim2) + 1U;
    uint32_t compare;

    if (duty_percent < 0.0f) {
        duty_percent = 0.0f;
    }
    if (duty_percent > 100.0f) {
        duty_percent = 100.0f;
    }
    compare = (uint32_t)((duty_percent / 100.0f) * (float)period);
    __HAL_TIM_SET_COMPARE(&htim2, channel, compare);
}

void Motor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    Motor_StopAll();
}

void Motor_SetDirection(MotorID_t motor, MotorDir_t dir)
{
    if (motor > MOTOR_RIGHT) {
        return;
    }
    s_direction[motor] = dir;
    Motor_WriteDirectionPins(motor, dir);
}

void Motor_SetSpeed(MotorID_t motor, float speed_percent)
{
    if (motor > MOTOR_RIGHT) {
        return;
    }
    if (speed_percent < 0.0f) {
        speed_percent = 0.0f;
    }
    if (speed_percent > 100.0f) {
        speed_percent = 100.0f;
    }
    if (speed_percent == 0.0f) {
        Motor_WriteDuty(motor, 0.0f);
        return;
    }
    Motor_WriteDuty(motor, speed_percent);
}

void Motor_Stop(MotorID_t motor)
{
    if (motor > MOTOR_RIGHT) {
        return;
    }
    s_direction[motor] = MOTOR_STOP;
    Motor_WriteDuty(motor, 0.0f);
    Motor_WriteDirectionPins(motor, MOTOR_STOP);
}

void Motor_StopAll(void)
{
    Motor_Stop(MOTOR_LEFT);
    Motor_Stop(MOTOR_RIGHT);
}

void Motor_Drive(float left_percent, float right_percent)
{
    float cmd[2];
    uint8_t i;

    cmd[0] = left_percent;
    cmd[1] = right_percent;

    for (i = 0; i < 2; i++) {
        MotorID_t motor = (i == 0) ? MOTOR_LEFT : MOTOR_RIGHT;
        if (cmd[i] > 0.5f) {
            Motor_SetDirection(motor, MOTOR_FORWARD);
            Motor_SetSpeed(motor, cmd[i]);
        } else if (cmd[i] < -0.5f) {
            Motor_SetDirection(motor, MOTOR_BACKWARD);
            Motor_SetSpeed(motor, -cmd[i]);
        } else {
            Motor_Stop(motor);
        }
    }
}

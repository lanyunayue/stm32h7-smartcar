/**
 * @file main.h
 * @brief STM32H7 智能车全局状态与公共声明
 */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx_hal.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#define SYSTEM_CLOCK_FREQ     480000000U
#define SYSTICK_FREQ          1000U

typedef enum {
    MODE_IDLE = 0,
    MODE_TRACE,
    MODE_OBSTACLE_AVOID,
    MODE_BLUETOOTH,
    MODE_CRUISE
} RunMode_t;

typedef struct {
    RunMode_t mode;
    float speed_left;      /* cm/s */
    float speed_right;     /* cm/s */
    float speed_target;    /* cm/s */
    float battery_volt;    /* V，当前未接电池采样，保留占位 */
    float pitch;           /* deg */
    float roll;            /* deg */
    float yaw;             /* deg，当前未做融合 */
    float distance_front;  /* cm */
    float distance_left;   /* cm */
    float distance_right;  /* cm */
    uint8_t trace_status;
    bool system_ready;
} SmartCar_t;

extern SmartCar_t g_car;

void SystemClock_Config(void);
void Error_Handler(void);
void Mode_Switch(RunMode_t new_mode);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

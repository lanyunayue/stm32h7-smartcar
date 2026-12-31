/**
 * @file line_sensor.h
 * @brief 五路红外循迹传感器（GPIO 输入）
 */

#ifndef __LINE_SENSOR_H
#define __LINE_SENSOR_H

#include "main.h"

/* 传感器从左到右的权重：负值偏左，正值偏右 */
#define LINE_SENSOR_COUNT       5
#define LINE_SENSOR_WEIGHT_SCALE 50

/* 多数数字红外模块检测到黑线输出低电平；若你的模块相反，改成 GPIO_PIN_SET */
#define LINE_SENSOR_ACTIVE_LEVEL GPIO_PIN_RESET

void LineSensor_Init(void);
uint8_t LineSensor_ReadMask(void);
int32_t LineSensor_ReadPosition(void);

#endif /* __LINE_SENSOR_H */

/**
 * @file line_sensor.c
 * @brief 五路红外循迹：PB0/PB1/PB12/PB13/PB14 依次为左 -> 右
 */

#include "line_sensor.h"

#define LINE_SENSOR_PORT   GPIOB

static const uint16_t s_pins[LINE_SENSOR_COUNT] = {
    GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_12, GPIO_PIN_13, GPIO_PIN_14
};
static const int8_t s_weights[LINE_SENSOR_COUNT] = {-2, -1, 0, 1, 2};
static int32_t s_last_position = 0;

void LineSensor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(LINE_SENSOR_PORT, &GPIO_InitStruct);
    s_last_position = 0;
}

uint8_t LineSensor_ReadMask(void)
{
    uint8_t mask = 0;
    uint8_t i;

    for (i = 0; i < LINE_SENSOR_COUNT; i++) {
        if (HAL_GPIO_ReadPin(LINE_SENSOR_PORT, s_pins[i]) == LINE_SENSOR_ACTIVE_LEVEL) {
            mask |= (uint8_t)(1U << i);
        }
    }
    return mask;
}

int32_t LineSensor_ReadPosition(void)
{
    uint8_t mask = LineSensor_ReadMask();
    uint8_t count = 0;
    int32_t sum = 0;
    int32_t position;
    uint8_t i;

    for (i = 0; i < LINE_SENSOR_COUNT; i++) {
        if (mask & (uint8_t)(1U << i)) {
            sum += s_weights[i];
            count++;
        }
    }

    if (count == 0) {
        return s_last_position;               /* 丢线：保持上一次位置 */
    }
    if (count == LINE_SENSOR_COUNT) {
        s_last_position = 0;
        return 0;                             /* 十字交叉 */
    }

    position = (sum * LINE_SENSOR_WEIGHT_SCALE) / count;
    if (position > 100) position = 100;
    if (position < -100) position = -100;
    s_last_position = position;
    return position;
}

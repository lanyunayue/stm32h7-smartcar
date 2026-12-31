/**
 * @file ultrasonic.c
 * @brief 三路 HC-SR04 类超声波测距（阻塞式，DWT 微秒计时）
 *
 * 引脚：前 PE0/PE1，左 PE2/PE3，右 PE4/PE5（TRIG/ECHO）。
 * 注意：阻塞测距最坏会占用十几毫秒，产品代码建议改成输入捕获或非阻塞状态机。
 */

#include "ultrasonic.h"

#define US_PORT           GPIOE
#define US_TRIG_LEFT      GPIO_PIN_0
#define US_ECHO_LEFT      GPIO_PIN_1
#define US_TRIG_FRONT     GPIO_PIN_2
#define US_ECHO_FRONT     GPIO_PIN_3
#define US_TRIG_RIGHT     GPIO_PIN_4
#define US_ECHO_RIGHT     GPIO_PIN_5

#define US_TRIG_PULSE_US  10U
#define US_ECHO_START_TIMEOUT_US  6000U
#define US_ECHO_MAX_PULSE_US      25000U
#define US_OUT_OF_RANGE_CM        400.0f

static const uint16_t s_trig_pins[US_SENSOR_COUNT] = {US_TRIG_FRONT, US_TRIG_LEFT, US_TRIG_RIGHT};
static const uint16_t s_echo_pins[US_SENSOR_COUNT] = {US_ECHO_FRONT, US_ECHO_LEFT, US_ECHO_RIGHT};
static float s_last_distance[US_SENSOR_COUNT] = {US_OUT_OF_RANGE_CM, US_OUT_OF_RANGE_CM, US_OUT_OF_RANGE_CM};

static void Ultrasonic_DwtInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void Ultrasonic_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - start) < ticks) {
        __NOP();
    }
}

void Ultrasonic_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    uint8_t i;

    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitStruct.Pin = US_TRIG_LEFT | US_TRIG_FRONT | US_TRIG_RIGHT;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(US_PORT, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = US_ECHO_LEFT | US_ECHO_FRONT | US_ECHO_RIGHT;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(US_PORT, &GPIO_InitStruct);

    for (i = 0; i < US_SENSOR_COUNT; i++) {
        HAL_GPIO_WritePin(US_PORT, s_trig_pins[i], GPIO_PIN_RESET);
        s_last_distance[i] = US_OUT_OF_RANGE_CM;
    }
    Ultrasonic_DwtInit();
}

float Ultrasonic_Read(US_Position_t pos)
{
    uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    uint32_t start_cycles;
    uint32_t echo_start;
    uint32_t echo_cycles;
    float pulse_us;
    float distance;

    if ((uint8_t)pos >= US_SENSOR_COUNT || cycles_per_us == 0U) {
        return US_OUT_OF_RANGE_CM;
    }

    HAL_GPIO_WritePin(US_PORT, s_trig_pins[pos], GPIO_PIN_RESET);
    Ultrasonic_DelayUs(2U);
    HAL_GPIO_WritePin(US_PORT, s_trig_pins[pos], GPIO_PIN_SET);
    Ultrasonic_DelayUs(US_TRIG_PULSE_US);
    HAL_GPIO_WritePin(US_PORT, s_trig_pins[pos], GPIO_PIN_RESET);

    start_cycles = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(US_PORT, s_echo_pins[pos]) == GPIO_PIN_RESET) {
        if ((DWT->CYCCNT - start_cycles) > (US_ECHO_START_TIMEOUT_US * cycles_per_us)) {
            s_last_distance[pos] = US_OUT_OF_RANGE_CM;
            return US_OUT_OF_RANGE_CM;
        }
    }

    echo_start = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(US_PORT, s_echo_pins[pos]) == GPIO_PIN_SET) {
        if ((DWT->CYCCNT - echo_start) > (US_ECHO_MAX_PULSE_US * cycles_per_us)) {
            s_last_distance[pos] = US_OUT_OF_RANGE_CM;
            return US_OUT_OF_RANGE_CM;
        }
    }
    echo_cycles = DWT->CYCCNT - echo_start;
    pulse_us = (float)echo_cycles / (float)cycles_per_us;
    distance = pulse_us * 0.0343f / 2.0f;   /* 声速约 343m/s，往返除以 2 */

    if (distance < 2.0f || distance > US_OUT_OF_RANGE_CM) {
        distance = US_OUT_OF_RANGE_CM;
    }
    s_last_distance[pos] = distance;
    return distance;
}

void Ultrasonic_ReadAll(float *distances)
{
    uint8_t i;

    if (distances == NULL) {
        return;
    }
    for (i = 0; i < US_SENSOR_COUNT; i++) {
        distances[i] = Ultrasonic_Read((US_Position_t)i);
    }
}

float Ultrasonic_GetDistance(US_Position_t pos)
{
    if ((uint8_t)pos >= US_SENSOR_COUNT) {
        return US_OUT_OF_RANGE_CM;
    }
    return s_last_distance[pos];
}

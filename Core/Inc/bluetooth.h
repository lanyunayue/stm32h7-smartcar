/**
 * @file bluetooth.h
 * @brief HC-05 蓝牙模块串口驱动（单字符命令）
 *
 * 串口参数：9600 8N1。命令字符：
 *   F 前进 / B 后退 / L 左转 / R 右转 / S 停止
 *   T 循迹模式 / A 避障模式 / + 加速 / - 减速
 */

#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "main.h"

#define BT_RX_BUF_SIZE     64
#define BT_CMD_BUF_SIZE    32

typedef enum {
    BT_CMD_NONE = 0,
    BT_CMD_FORWARD,
    BT_CMD_BACKWARD,
    BT_CMD_LEFT,
    BT_CMD_RIGHT,
    BT_CMD_STOP,
    BT_CMD_SPEED_UP,
    BT_CMD_SPEED_DOWN,
    BT_CMD_MODE_TRACE,
    BT_CMD_MODE_AVOID
} BT_Cmd_t;

void Bluetooth_Init(UART_HandleTypeDef *huart);
void Bluetooth_SendString(const char *str);
void Bluetooth_SendStatus(void);
BT_Cmd_t Bluetooth_GetCommand(void);
void Bluetooth_IRQHandler(void);

#endif /* __BLUETOOTH_H */

/**
 * @file bluetooth.c
 * @brief HC-05 串口命令接收与解析（中断接收 + 环形缓冲）
 */

#include "bluetooth.h"

static UART_HandleTypeDef *s_uart = NULL;
static uint8_t s_rx_byte = 0;
static volatile uint8_t s_cmd_buf[BT_CMD_BUF_SIZE];
static volatile uint8_t s_head = 0;
static volatile uint8_t s_tail = 0;

void Bluetooth_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL) {
        return;
    }
    s_uart = huart;
    s_head = 0;
    s_tail = 0;
    (void)HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1);
}

void Bluetooth_SendString(const char *str)
{
    if (s_uart == NULL || str == NULL) {
        return;
    }
    (void)HAL_UART_Transmit(s_uart, (uint8_t *)str, (uint16_t)strlen(str), 100);
}

void Bluetooth_SendStatus(void)
{
    char buf[96];
    (void)snprintf(buf, sizeof(buf),
                   "MODE=%d L=%.1f R=%.1f P=%.1f R=%.1f\r\n",
                   (int)g_car.mode, g_car.speed_left, g_car.speed_right,
                   g_car.pitch, g_car.roll);
    Bluetooth_SendString(buf);
}

BT_Cmd_t Bluetooth_GetCommand(void)
{
    uint8_t ch;

    if (s_tail == s_head) {
        return BT_CMD_NONE;
    }
    ch = s_cmd_buf[s_tail];
    s_tail = (uint8_t)((s_tail + 1U) % BT_CMD_BUF_SIZE);

    switch (ch) {
        case 'F': case 'f': return BT_CMD_FORWARD;
        case 'B': case 'b': return BT_CMD_BACKWARD;
        case 'L': case 'l': return BT_CMD_LEFT;
        case 'R': case 'r': return BT_CMD_RIGHT;
        case 'S': case 's': return BT_CMD_STOP;
        case '+': return BT_CMD_SPEED_UP;
        case '-': return BT_CMD_SPEED_DOWN;
        case 'T': case 't': return BT_CMD_MODE_TRACE;
        case 'A': case 'a': return BT_CMD_MODE_AVOID;
        default: return BT_CMD_NONE;
    }
}

void Bluetooth_IRQHandler(void)
{
    if (s_uart != NULL) {
        HAL_UART_IRQHandler(s_uart);
    }
}

/* HAL 串口接收完成回调（弱符号覆盖） */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == s_uart) {
        uint8_t next = (uint8_t)((s_head + 1U) % BT_CMD_BUF_SIZE);
        if (next != s_tail) {
            s_cmd_buf[s_head] = s_rx_byte;
            s_head = next;
        }
        (void)HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1);
    }
}

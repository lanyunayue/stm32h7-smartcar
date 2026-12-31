/**
 * @file main.c
 * @brief STM32H7 智能车软件框架主程序
 *
 * 主控：STM32H743VIT6（按 25MHz HSE 的 480MHz 时钟模板，见 SystemClock_Config）
 * 调度：10ms 传感器 / 20ms 控制 / 50ms 蓝牙 / 100ms 显示
 */

#include "main.h"
#include "pid.h"
#include "kalman.h"
#include "mpu6050.h"
#include "motor.h"
#include "ultrasonic.h"
#include "oled.h"
#include "bluetooth.h"
#include "encoder.h"
#include "line_sensor.h"

SmartCar_t g_car;

static PID_t g_pid_speed_left;
static PID_t g_pid_speed_right;
static PID_t g_pid_steer;
static KalmanAngle_t g_kalman_pitch;
static KalmanAngle_t g_kalman_roll;

static float g_bt_left_duty = 0.0f;
static float g_bt_right_duty = 0.0f;
static volatile uint32_t g_tick_count = 0;

extern I2C_HandleTypeDef hi2c1;
extern UART_HandleTypeDef huart1;

static void System_Init(void);
static void Sensor_Task(void);
static void Control_Task(void);
static void Display_Task(void);
static void Bluetooth_Task(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    System_Init();

    OLED_ShowSplash();
    HAL_Delay(1500);
    OLED_Clear();

    while (1) {
        Sensor_Task();

        if ((g_tick_count % 2U) == 0U) {
            Control_Task();
        }
        if ((g_tick_count % 5U) == 0U) {
            Bluetooth_Task();
        }
        if ((g_tick_count % 10U) == 0U) {
            Display_Task();
        }

        HAL_Delay(10);
        g_tick_count++;
    }
}

static void System_Init(void)
{
    memset(&g_car, 0, sizeof(SmartCar_t));
    g_car.mode = MODE_IDLE;
    g_car.speed_target = 30.0f;
    g_car.system_ready = false;

    (void)MPU6050_Init(&hi2c1, GYRO_RANGE_500, ACCEL_RANGE_2G);
    Motor_Init();
    Ultrasonic_Init();
    OLED_Init(&hi2c1);
    Bluetooth_Init(&huart1);
    Encoder_Init();
    LineSensor_Init();

    /* 速度环：输入 cm/s，输出 PWM 占空比 0~100% */
    PID_Init(&g_pid_speed_left, 0.8f, 0.3f, 0.1f, 100.0f, 50.0f);
    PID_Init(&g_pid_speed_right, 0.8f, 0.3f, 0.1f, 100.0f, 50.0f);

    /* 转向环：输入位置偏差 -100~+100，输出左右轮目标速度差 cm/s */
    PID_Init(&g_pid_steer, 0.5f, 0.0f, 0.1f, 50.0f, 20.0f);

    KalmanAngle_Init(&g_kalman_pitch, 0.001f, 0.003f, 0.03f);
    KalmanAngle_Init(&g_kalman_roll, 0.001f, 0.003f, 0.03f);

    g_car.system_ready = true;
}

static void Sensor_Task(void)
{
    static MPU6050_t mpu_data;
    float distances[US_SENSOR_COUNT];
    const float dt = 0.01f;

    MPU6050_ReadAll(&hi2c1, &mpu_data);
    MPU6050_CalcAngle(&mpu_data);

    g_car.pitch = KalmanAngle_Update(&g_kalman_pitch, mpu_data.pitch, mpu_data.gyro_y, dt);
    g_car.roll  = KalmanAngle_Update(&g_kalman_roll, mpu_data.roll, mpu_data.gyro_x, dt);

    Ultrasonic_ReadAll(distances);
    g_car.distance_front = distances[US_FRONT];
    g_car.distance_left  = distances[US_LEFT];
    g_car.distance_right = distances[US_RIGHT];

    Encoder_Update();
    g_car.speed_left = Encoder_GetLeftSpeed();
    g_car.speed_right = Encoder_GetRightSpeed();
}

static void Control_Task(void)
{
    float left_output = 0.0f;
    float right_output = 0.0f;
    float left_target;
    float right_target;
    float turn;
    int32_t position;

    if (!g_car.system_ready) {
        return;
    }

    switch (g_car.mode) {
        case MODE_TRACE:
            g_car.trace_status = LineSensor_ReadMask();
            position = LineSensor_ReadPosition();
            turn = PID_Calc_Position(&g_pid_steer, (float)position);

            /* 位置偏右(正) -> turn 为负 -> 左轮目标变大、右轮变小 -> 向右修正 */
            left_target = g_car.speed_target - turn;
            right_target = g_car.speed_target + turn;
            if (left_target < 0.0f) left_target = 0.0f;
            if (left_target > 100.0f) left_target = 100.0f;
            if (right_target < 0.0f) right_target = 0.0f;
            if (right_target > 100.0f) right_target = 100.0f;

            PID_SetTarget(&g_pid_speed_left, left_target);
            PID_SetTarget(&g_pid_speed_right, right_target);
            left_output = PID_Calc_Position(&g_pid_speed_left, g_car.speed_left);
            right_output = PID_Calc_Position(&g_pid_speed_right, g_car.speed_right);
            Motor_Drive(left_output, right_output);
            break;

        case MODE_OBSTACLE_AVOID:
            if (g_car.distance_front < 20.0f) {
                if (g_car.distance_left > g_car.distance_right) {
                    Motor_Drive(-30.0f, 30.0f);   /* 原地左转：左退右进 */
                } else {
                    Motor_Drive(30.0f, -30.0f);   /* 原地右转：左进右退 */
                }
            } else {
                Motor_Drive(35.0f, 35.0f);        /* 开环低速前进 */
            }
            break;

        case MODE_BLUETOOTH:
            Motor_Drive(g_bt_left_duty, g_bt_right_duty);
            break;

        case MODE_CRUISE:
            PID_SetTarget(&g_pid_speed_left, g_car.speed_target);
            PID_SetTarget(&g_pid_speed_right, g_car.speed_target);
            left_output = PID_Calc_Position(&g_pid_speed_left, g_car.speed_left);
            right_output = PID_Calc_Position(&g_pid_speed_right, g_car.speed_right);
            Motor_Drive(left_output, right_output);
            break;

        case MODE_IDLE:
        default:
            Motor_StopAll();
            break;
    }
}

static void Display_Task(void)
{
    OLED_ShowMainPage();
}

static void Bluetooth_Task(void)
{
    BT_Cmd_t cmd = Bluetooth_GetCommand();

    switch (cmd) {
        case BT_CMD_FORWARD:
            g_bt_left_duty = 40.0f;
            g_bt_right_duty = 40.0f;
            Mode_Switch(MODE_BLUETOOTH);
            break;
        case BT_CMD_BACKWARD:
            g_bt_left_duty = -40.0f;
            g_bt_right_duty = -40.0f;
            Mode_Switch(MODE_BLUETOOTH);
            break;
        case BT_CMD_LEFT:
            g_bt_left_duty = -30.0f;
            g_bt_right_duty = 30.0f;
            Mode_Switch(MODE_BLUETOOTH);
            break;
        case BT_CMD_RIGHT:
            g_bt_left_duty = 30.0f;
            g_bt_right_duty = -30.0f;
            Mode_Switch(MODE_BLUETOOTH);
            break;
        case BT_CMD_STOP:
            g_bt_left_duty = 0.0f;
            g_bt_right_duty = 0.0f;
            Mode_Switch(MODE_IDLE);
            Motor_StopAll();
            break;
        case BT_CMD_SPEED_UP:
            if (g_car.speed_target < 100.0f) g_car.speed_target += 10.0f;
            break;
        case BT_CMD_SPEED_DOWN:
            if (g_car.speed_target > 10.0f) g_car.speed_target -= 10.0f;
            break;
        case BT_CMD_MODE_TRACE:
            Mode_Switch(MODE_TRACE);
            break;
        case BT_CMD_MODE_AVOID:
            Mode_Switch(MODE_OBSTACLE_AVOID);
            break;
        default:
            break;
    }
}

void Mode_Switch(RunMode_t new_mode)
{
    if (new_mode == g_car.mode) {
        return;
    }

    PID_Reset(&g_pid_speed_left);
    PID_Reset(&g_pid_speed_right);
    PID_Reset(&g_pid_steer);
    Motor_StopAll();
    g_car.mode = new_mode;
}

/**
 * @brief 系统时钟：HSE 25MHz -> PLL1 -> SYSCLK 480MHz / HCLK 240MHz / APB 120MHz
 * @note  仅为 CubeMX 配置模板；若板子晶振不是 25MHz，请用 CubeMX 重新生成此函数。
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    while (__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY) == 0U) {
    }

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 5;
    RCC_OscInitStruct.PLL.PLLN = 192;
    RCC_OscInitStruct.PLL.PLLP = 2;
    RCC_OscInitStruct.PLL.PLLQ = 2;
    RCC_OscInitStruct.PLL.PLLR = 2;
    RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
    RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    RCC_OscInitStruct.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                                  RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}

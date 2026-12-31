# STM32H7 智能车软件框架（学习版）

[English](README.md) | [简体中文](README.zh-CN.md)

> **项目状态：** 这是一个学习型软件框架，不是完成品或已经上板验证的实车项目。仓库**不包含** CubeMX `.ioc`、HAL/CMSIS 库、启动文件、链接脚本和 Keil/CMake 工程，clone 后不能直接编译烧录。接入方法见下文。

本仓库是一套面向两轮差速智能车的模块化 C 固件骨架，主控按 **STM32H743VIT6** 编写，重点展示如何用 10 ms 时间片调度把传感器采集、姿态滤波、PID 控制、运行模式和 OLED 调试界面组织清楚。

## 软件结构

```mermaid
flowchart TD
    T["主循环 — 10 ms tick"] --> S["Sensor_Task（10 ms）\nMPU6050 + 卡尔曼、3 路超声波、编码器"]
    T --> C["Control_Task（20 ms）\n模式状态机 + PID"]
    T --> B["Bluetooth_Task（50 ms）\n串口单字符命令"]
    T --> D["Display_Task（100 ms）\nSSD1306 主界面"]
    C --> M["Motor_Drive()\nPWM + 方向 GPIO"]
```

**运行模式**

| 模式 | 行为 |
|---|---|
| `MODE_IDLE` | 电机停止 |
| `MODE_TRACE` | 5 路红外加权位置 → 转向 PID → 左右轮目标速度 → 速度 PID → PWM |
| `MODE_OBSTACLE_AVOID` | 前方小于 20 cm 时向空间更大的一侧原地转；否则低速前进 |
| `MODE_BLUETOOTH` | 按串口指令直接给左右轮占空比 |
| `MODE_CRUISE` | 根据编码器反馈做速度闭环 |

**串口命令**（9600 8N1）：`F` 前进、`B` 后退、`L` 左转、`R` 右转、`S` 停止、`T` 循迹、`A` 避障、`+` / `-` 加减速。

## 模块清单

| 文件 | 职责 |
|---|---|
| `Core/Src/main.c` | 初始化、时间片调度、模式状态机、25 MHz HSE 时钟模板 |
| `Core/Src/pid.c` | 位置式 / 增量式 PID、输出与积分限幅 |
| `Core/Src/kalman.c` | 一维卡尔曼与二阶角度卡尔曼（加速度计 + 陀螺仪） |
| `Core/Src/mpu6050.c` | MPU6050 I2C 驱动与 pitch / roll 解算 |
| `Core/Src/motor.c` | TIM2 PWM + 方向 GPIO 电机驱动 |
| `Core/Src/ultrasonic.c` | 3 路 HC-SR04 类超声波，DWT 周期计数器计时 |
| `Core/Src/oled.c` | SSD1306 128×64 I2C 驱动，1 KB 帧缓冲与 6×8 点阵字体 |
| `Core/Src/bluetooth.c` | 串口中断接收、环形缓冲与命令解析 |
| `Core/Src/encoder.c` | TIM3 / TIM4 正交编码器测速 |
| `Core/Src/line_sensor.c` | 5 路红外状态掩码与加权位置计算 |

## 默认引脚与外设规划

| 功能 | 引脚 / 外设 |
|---|---|
| 电机 PWM | PA0 / PA1 — TIM2_CH1 / TIM2_CH2 |
| 电机方向 | PA2–PA5 — GPIO 输出 |
| 左右编码器 | PA6 / PA7 — TIM3；PB6 / PB7 — TIM4 |
| I2C1：MPU6050 + OLED | PB8 = SCL，PB9 = SDA，400 kHz（OLED 地址字节 `0x78`） |
| USART1：HC-05 蓝牙 | PA9 = TX，PA10 = RX，9600 8N1，开全局中断 |
| 5 路红外循迹 | PB0、PB1、PB12、PB13、PB14 — 上拉输入，默认低电平有效 |
| 超声波 | 前 PE0/PE1，左 PE2/PE3，右 PE4/PE5（TRIG / ECHO） |

更完整的 CubeMX 参数见 [`docs/cubemx_setup.md`](docs/cubemx_setup.md)。

## 接入 CubeMX

1. 在 CubeMX 新建 STM32H743VIT6 工程，按 [`docs/cubemx_setup.md`](docs/cubemx_setup.md) 配置时钟和外设。
2. 生成 Keil MDK 或 CMake 工程，保留 CubeMX 生成的 `Drivers/`、启动文件、链接脚本、`stm32h7xx_it.c`、`stm32h7xx_hal_msp.c`，以及 `main.c` 中的全局外设句柄和 `MX_*_Init()`。
3. 把本仓库 `Core/Inc`、`Core/Src` 的驱动文件复制过去，再将本仓库 `main.c` 中的 `System_Init()`、任务函数、`Mode_Switch()` 和 `while (1)` 主循环合并到 CubeMX 的 `main.c`。**不要整文件覆盖 `main.c`**，否则 `stm32h7xx_it.c` 和 MSP 文件会找不到 `hi2c1`、`huart1`、`htim2/3/4`。
4. 烧录前核对 HSE 频率、PWM 周期、编码器线数和轮径宏。`SystemClock_Config()` 按 **25 MHz HSE** 编写，实际晶振不同时请用 CubeMX 重新生成。

## 验证情况

- **已检查：** `Core/Src` 下 10 个 `.c` 文件配最小 HAL 桩头文件，通过 `gcc -std=c11 -Wall -Wextra -fsyntax-only` 语法检查。
- **未检查：** 未做完整 HAL/CMSIS 编译，无 CubeMX 工程，无实物板测试和实车跑线；驱动、引脚和时钟模板需要在自己的板子上核对。

## 已知限制

- 超声波采用阻塞式 DWT 计时，单次最坏可能阻塞十几毫秒，实际产品建议改为定时器输入捕获或非阻塞状态机。
- 未实现偏航角估计；蓝牙是单字符协议，没有帧格式和校验。
- 引脚分配分散在各驱动的宏里，换板子需要同步修改代码和 CubeMX。
- `System_Init()` 里的 PID 参数只是初值，需要实车整定。

## 延伸阅读

- [`docs/cubemx_setup.md`](docs/cubemx_setup.md) — 引脚表、外设参数、接入说明和上电顺序
- [`docs/learning-path.md`](docs/learning-path.md)、[`docs/debug-notes.md`](docs/debug-notes.md)、[`docs/references.md`](docs/references.md)

相关仓库：[`smart-car-hardware`](https://github.com/lanyunayue/smart-car-hardware) 是另一份 STM32F103C8T6 硬件方案笔记，不是本 H7 固件的配套主板。

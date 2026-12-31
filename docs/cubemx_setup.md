# CubeMX 配置与引脚表

> 本仓库不含 `.ioc` 和 HAL 库，请用 CubeMX 生成工程后再把本仓库的应用代码合并进去。下面是代码默认假设的资源配置，板子不同请统一修改代码和 CubeMX。

## 1. 芯片与时钟

- MCU：**STM32H743VIT6**（Cortex-M7，LQFP100）
- RCC：HSE 使用外部晶振（`main.c` 的 `SystemClock_Config()` 按 **25MHz HSE** 配置到 480MHz；若板子是 8MHz 晶振，请让 CubeMX 重新生成时钟配置）。
- SYS：Serial Wire（SWD），PA13 = SWDIO，PA14 = SWCLK。
- 时钟树目标：SYSCLK 480MHz，HCLK 240MHz，APB1/2/3/4 120MHz，Flash latency 由 CubeMX 自动给出。

## 2. 引脚分配

| 外设/功能 | 引脚 | CubeMX 配置 | 说明 |
|---|---|---|---|
| 电机 PWM 左 | PA0 | TIM2_CH1 PWM | 20kHz 左右 |
| 电机 PWM 右 | PA1 | TIM2_CH2 PWM | 20kHz 左右 |
| 左电机方向 | PA2 / PA3 | GPIO Output | AIN1 / AIN2 |
| 右电机方向 | PA4 / PA5 | GPIO Output | BIN1 / BIN2 |
| 左编码器 | PA6 / PA7 | TIM3 Encoder Mode TI1/TI2 | 16 位计数器 |
| 右编码器 | PB6 / PB7 | TIM4 Encoder Mode TI1/TI2 | 16 位计数器 |
| I2C1（MPU6050 + OLED） | PB8 = SCL，PB9 = SDA | I2C1，400kHz，开漏 | 外部 4.7kΩ 上拉到 3.3V |
| USART1（HC-05） | PA9 = TX，PA10 = RX | USART1 异步，9600 8N1，开全局中断 | TX/RX 交叉接蓝牙 |
| 5 路红外循迹 | PB0、PB1、PB12、PB13、PB14 | GPIO Input，上拉 | 从左到右；默认低电平=检测到黑线，可在 `line_sensor.h` 修改 |
| 超声波 前 | PE0 = TRIG，PE1 = ECHO | TRIG 推挽输出，ECHO 输入 | HC-SR04 类模块 |
| 超声波 左 | PE2 = TRIG，PE3 = ECHO | 同上 | |
| 超声波 右 | PE4 = TRIG，PE5 = ECHO | 同上 | |

> 引脚冲突核对：PB6/PB7 用于 TIM4 编码器，所以 I2C1 改用 PB8/PB9；PB12/PB13/PB14 用于红外，不要同时分给按键；PA0/PA1 用于 TIM2 PWM，不再作普通 GPIO。

## 3. 外设参数建议

### TIM2 PWM
- 模式：PWM Generation CH1/CH2
- 计数频率建议 1MHz 左右，ARR 设为 49 → 20kHz；或 ARR=999、PSC 使 PWM 约 20kHz。
- 驱动中按 `ARR+1` 自动换算占空比，改 ARR 不需要改 `motor.c`。

### TIM3 / TIM4 编码器
- Combined Channels：Encoder Mode
- 计数模式：TI1 and TI2（四倍频）
- Input Filter 可设 4~8 抑制毛刺。
- `encoder.h` 里的 `ENCODER_LEFT_CPR`、`ENCODER_RIGHT_CPR` 和 `WHEEL_DIAMETER_CM` 按实际电机/轮径修改。

### I2C1
- Speed Mode：Fast Mode 400kHz（不稳可降 100kHz）。
- 7 位地址：MPU6050 = 0x68（AD0 接地），SSD1306 OLED 常用 0x3C（代码里发送地址字节 0x78）。
- 两个模块共用 PB8/PB9，各自有上拉或板上已有 4.7kΩ 上拉即可。

### USART1
- 波特率 9600、8 数据位、无校验、1 停止位（HC-05 常见默认值）。
- 开启 USART1 全局中断（`bluetooth.c` 使用 `HAL_UART_Receive_IT`）。
- 如果 CubeMX 生成的 `stm32h7xx_it.c` 已调用 `HAL_UART_IRQHandler(&huart1)`，不需要再手动调用 `Bluetooth_IRQHandler()`。

## 4. 生成工程后的文件对应关系

- 保留 CubeMX 生成的 `Drivers/`、启动文件 `startup_stm32h743xx.s`、链接脚本、`system_stm32h7xx.c`、`stm32h7xx_it.c`、`stm32h7xx_hal_msp.c`。
- 复制本仓库其余 `Core/Inc`、`Core/Src` 驱动文件；**不要直接覆盖 CubeMX 的 `main.c`**。CubeMX 的 `main.c` 里有全局外设句柄定义（`hi2c1`、`huart1`、`htim2`、`htim3`、`htim4`）和 `MX_GPIO_Init()`、`MX_I2C1_Init()`、`MX_USART1_UART_Init()`、`MX_TIM2_Init()` 等初始化函数，`stm32h7xx_it.c` 和 MSP 文件依赖这些符号。
- 正确做法：把本仓库 `main.c` 里的 `System_Init()`、`Sensor_Task()`、`Control_Task()`、`Display_Task()`、`Bluetooth_Task()`、`Mode_Switch()` 和 `while (1)` 主循环合并到 CubeMX 的 `main.c`，并在 `SystemClock_Config()` 和所有 `MX_*_Init()` 之后调用 `System_Init()`。
- 如果偏好使用本仓库的 `main.c` 作为主文件，就要把 CubeMX 生成的全局句柄定义和 `MX_*_Init()` 函数原样复制进去，否则会出现 `undefined reference to hi2c1 / huart1 / htim2` 等链接错误。
- 复制本仓库 `Core/Inc/main.h` 前先备份 CubeMX 原 `main.h`：如果原 `main.c` 或 MSP 文件引用了 CubeMX 自动生成的引脚标签宏（如 `LED_Pin`），需要把这些宏补到新 `main.h` 或改成直接使用 `GPIO_PIN_x`。
- CubeMX 生成的 `stm32h7xx_hal_msp.c` 会初始化 I2C/USART/TIM 的底层引脚；不要在应用代码里重复初始化同一外设的 MSP。
- 若 CubeMX 配置了 `HAL_UART_RxCpltCallback` 或其他回调，请确保整个工程只保留一份定义（本仓库的 `bluetooth.c` 里有一份回调定义）。

## 5. 上电调试顺序

1. 先用限流电源供电，不接电机，测量 3.3V/5V 正常。
2. 烧录后接 OLED 和串口，确认 I2C 能读写、串口能打印/收命令。
3. 接 MPU6050，静止观察 Pitch/Roll 是否稳定。
4. 接编码器，手动转轮看速度符号和数值是否合理。
5. 再接电机，先低占空比测试方向，最后上 PID。

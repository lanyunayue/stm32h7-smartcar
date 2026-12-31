# STM32H7 智能车软件框架（学习版）

> **项目状态（2026-12 更新）**
>
> - 这是一个**学习型软件框架 / 代码骨架**，不是已经完成并上板验证的实车项目。
> - 本仓库**不包含** STM32CubeMX `.ioc`、HAL/CMSIS 库、启动文件、链接脚本和 Keil/CMake 工程，clone 后不能直接编译烧录。
> - 使用方式：按 [docs/cubemx_setup.md](docs/cubemx_setup.md) 用 CubeMX 生成一个 STM32H743VIT6 工程，保留 CubeMX 生成的外设句柄定义、`MX_*_Init()` 和 `stm32h7xx_hal_msp.c`，再把本仓库的驱动文件和应用主循环合并进去（不要直接覆盖 CubeMX 的 `main.c`）。
> - 应用层源码已补齐：主循环调度、PID、卡尔曼滤波、MPU6050、电机、超声波、OLED、蓝牙、编码器和五路红外循迹。驱动层按 STM32 HAL 编写，**尚未在实物板上验证**。
> - 旧版 README 里没有仓库证据的实测指标和获奖描述（如 1kHz 姿态输出、±5mm 循迹精度、2m/s、校级二等奖、全部硬件制作等）已移除；仓库里也没有 `Hardware/` 目录。
> - `smart-car-hardware` 是另一份 **STM32F103C8T6 硬件方案笔记**，不是本 H7 工程的配套主板。

## 项目定位

用一块 STM32H743VIT6 学习两轮差速智能车的软件结构：传感器采集、姿态融合、PID 速度/转向控制、几种运行模式和调试显示。代码尽量保持模块化，方便按 [docs/cubemx_setup.md](docs/cubemx_setup.md) 接入 CubeMX 工程。

## 目录结构

```
stm32h7-smartcar/
├── Core/
│   ├── Inc/
│   │   ├── main.h          # 全局状态、运行模式
│   │   ├── pid.h           # 位置式/增量式 PID
│   │   ├── kalman.h        # 一维卡尔曼 + 角度卡尔曼
│   │   ├── mpu6050.h       # 六轴传感器
│   │   ├── motor.h         # 电机 PWM + 方向控制
│   │   ├── ultrasonic.h    # 3 路超声波
│   │   ├── oled.h          # SSD1306 I2C OLED
│   │   ├── bluetooth.h     # HC-05 串口命令
│   │   ├── encoder.h       # 编码器测速
│   │   └── line_sensor.h   # 5 路红外循迹
│   └── Src/
│       ├── main.c          # 初始化、时间片轮询、模式状态机
│       ├── pid.c
│       ├── kalman.c
│       ├── mpu6050.c
│       ├── motor.c
│       ├── ultrasonic.c
│       ├── oled.c
│       ├── bluetooth.c
│       ├── encoder.c
│       └── line_sensor.c
├── docs/
│   ├── cubemx_setup.md     # CubeMX 配置与引脚表（新增）
│   ├── learning-path.md    # 学习路线笔记
│   ├── debug-notes.md      # 调试笔记
│   └── references.md       # 参考资料
└── README.md
```

## 软件结构

- **时间片轮询**：主循环每 10ms 执行一次传感器任务；20ms 控制任务；50ms 蓝牙任务；100ms 显示任务。
- **传感器任务**：读取 MPU6050 并用卡尔曼滤波更新 Pitch/Roll；读取三路超声波；更新编码器速度。
- **控制任务**：
  - `MODE_IDLE`：电机停止；
  - `MODE_TRACE`：五路红外加权位置 → 转向 PID → 左右轮速度目标 → 速度 PID → PWM；
  - `MODE_OBSTACLE_AVOID`：前方 < 20cm 时按左右距离差原地转向；
  - `MODE_BLUETOOTH`：按蓝牙指令直接给左右轮占空比；
  - `MODE_CRUISE`：左右轮速度闭环。
- **蓝牙串口命令**（9600 8N1，单字符）：`F` 前进、`B` 后退、`L` 左转、`R` 右转、`S` 停止、`T` 循迹、`A` 避障、`+` 加速、`-` 减速。

## 在 CubeMX 中构建

1. 新建 STM32H743VIT6 工程，按 [docs/cubemx_setup.md](docs/cubemx_setup.md) 配置时钟、I2C1、USART1、TIM2 PWM、TIM3/TIM4 编码器模式和 GPIO。
2. 生成 Keil MDK 或 CMake 工程。
3. 保留 CubeMX 生成的 `main.c` 中的全局外设句柄（`hi2c1`/`huart1`/`htim2~4`）、`MX_*_Init()` 和 `stm32h7xx_hal_msp.c`；把本仓库 `Core/Inc`、`Core/Src` 里的驱动文件复制过去，并把本仓库 `main.c` 中的 `System_Init()`、任务函数、`Mode_Switch()` 和主循环合并到 CubeMX 的 `main.c` 中（不要整文件覆盖 `main.c`，否则 `stm32h7xx_it.c` 会链接不到 `htim*`/`huart1`）。
4. 编译前核对：板子 HSE 晶振频率（`main.c` 里的 `SystemClock_Config()` 按 **25MHz HSE** 写，若实际是 8MHz 请用 CubeMX 重新生成时钟配置）、电机 PWM 周期、编码器每转脉冲数和轮径宏。
5. 先不接电机，烧录后确认 OLED、MPU6050、串口正常，再逐步接电机调试。

## 已知限制

- 没有实物验证记录，驱动和时钟配置均要在自己的板子上核对后再使用。
- 超声波采用阻塞式 DWT 计时，单次最坏会占用约十几毫秒；实际产品建议改为定时器输入捕获或非阻塞状态机。
- 未实现偏航角（Yaw）融合；蓝牙命令是单字符协议，没有校验。
- 电机 PWM、方向引脚和传感器引脚使用宏/固定引脚写在驱动中，板子不同要同步修改驱动和 CubeMX 配置。

## 参考资料

见 [docs/references.md](docs/references.md) 和 [docs/learning-path.md](docs/learning-path.md)。

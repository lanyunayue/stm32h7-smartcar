# STM32H7 Smart Car Firmware Framework (Learning Edition)

[English](README.md) | [简体中文](README.zh-CN.md)

> **Project status:** a learning-oriented firmware framework, not a finished or board-verified vehicle. It does **not** include a CubeMX `.ioc`, HAL/CMSIS libraries, startup file, linker script or Keil/CMake project, so the repository cannot be built and flashed on its own. See [Integration with CubeMX](#integration-with-cubemx).

The project is a modular C firmware skeleton for a two-wheel differential smart car based on an **STM32H743VIT6**. It shows how sensor acquisition, attitude estimation, PID control, several operating modes and a small OLED debug UI can be organized with a 10 ms time-slice scheduler.

## Architecture

```mermaid
flowchart TD
    T["Main loop — 10 ms tick"] --> S["Sensor_Task (10 ms)\nMPU6050 + Kalman, 3x ultrasonic, encoders"]
    T --> C["Control_Task (20 ms)\nMode state machine + PID"]
    T --> B["Bluetooth_Task (50 ms)\nUART single-character commands"]
    T --> D["Display_Task (100 ms)\nSSD1306 main page"]
    C --> M["Motor_Drive()\nPWM + direction GPIO"]
```

**Operating modes**

| Mode | Behaviour |
|---|---|
| `MODE_IDLE` | Motors stopped |
| `MODE_TRACE` | 5-channel weighted line position → steering PID → left/right speed targets → speed PID → PWM |
| `MODE_OBSTACLE_AVOID` | Front distance < 20 cm: pivot toward the side with more clearance; otherwise drive forward slowly |
| `MODE_BLUETOOTH` | Direct left/right duty commands from UART |
| `MODE_CRUISE` | Closed-loop speed control with encoder feedback |

**UART command set** (9600 8N1): `F` forward, `B` backward, `L` left, `R` right, `S` stop, `T` line tracking, `A` obstacle avoidance, `+` / `-` speed step.

## Firmware modules

| File | Responsibility |
|---|---|
| `Core/Src/main.c` | Initialization, time-slice scheduler, mode state machine, 25 MHz HSE clock template |
| `Core/Src/pid.c` | Positional/incremental PID, output and integral clamping |
| `Core/Src/kalman.c` | 1-D Kalman filter and 2-state angle Kalman filter (accelerometer + gyroscope) |
| `Core/Src/mpu6050.c` | MPU6050 I2C driver and pitch/roll calculation |
| `Core/Src/motor.c` | TIM2 PWM + direction GPIO motor driver |
| `Core/Src/ultrasonic.c` | Three HC-SR04-style ultrasonic channels with DWT cycle counter timing |
| `Core/Src/oled.c` | SSD1306 128×64 I2C driver with 1 KB framebuffer and 6×8 ASCII font |
| `Core/Src/bluetooth.c` | UART interrupt receive, ring buffer and command parser |
| `Core/Src/encoder.c` | TIM3/TIM4 quadrature encoder speed measurement |
| `Core/Src/line_sensor.c` | 5-channel IR sensor mask and weighted position estimation |

## Default pin and peripheral plan

| Function | Pins / peripheral |
|---|---|
| Motor PWM | PA0 / PA1 — TIM2_CH1 / TIM2_CH2 |
| Motor direction | PA2–PA5 — GPIO outputs |
| Left / right encoders | PA6 / PA7 — TIM3; PB6 / PB7 — TIM4 |
| I2C1: MPU6050 + OLED | PB8 = SCL, PB9 = SDA, 400 kHz (OLED address byte `0x78`) |
| USART1: HC-05 Bluetooth | PA9 = TX, PA10 = RX, 9600 8N1, global interrupt enabled |
| 5-channel IR line sensor | PB0, PB1, PB12, PB13, PB14 — inputs with pull-up, active-low by default |
| Ultrasonic sensors | Front PE0/PE1, left PE2/PE3, right PE4/PE5 (TRIG / ECHO) |

Detailed CubeMX settings are in [`docs/cubemx_setup.md`](docs/cubemx_setup.md).

## Integration with CubeMX

The repository intentionally omits generated HAL code. To build it:

1. Create an STM32H743VIT6 project in CubeMX and configure clocks and peripherals as described in [`docs/cubemx_setup.md`](docs/cubemx_setup.md).
2. Generate a Keil MDK or CMake project and keep the generated `Drivers/`, startup file, linker script, `stm32h7xx_it.c`, `stm32h7xx_hal_msp.c` and the global peripheral handles/MX init functions in `main.c`.
3. Copy the driver files from `Core/Inc` and `Core/Src` into the generated project, then merge `System_Init()`, the task functions, `Mode_Switch()` and the `while (1)` loop from this `main.c` into the CubeMX `main.c`. Do **not** overwrite `main.c` wholesale: `stm32h7xx_it.c` and the MSP files reference `hi2c1`, `huart1`, `htim2`, `htim3` and `htim4`.
4. Check the HSE frequency, PWM period, encoder CPR and wheel diameter macros before flashing. `SystemClock_Config()` assumes a **25 MHz HSE**; regenerate it with CubeMX if your board uses a different crystal.

## Verification status

- **Checked:** all 10 files under `Core/Src` pass `gcc -std=c11 -Wall -Wextra -fsyntax-only` against a minimal STM32H7 HAL stub header.
- **Not checked:** no full HAL/CMSIS build, no CubeMX project, no real-board test, no real-car run. Drivers, pin mappings and the clock template must be verified on the actual hardware.

## Known limitations

- Ultrasonic ranging uses blocking DWT cycle timing; the worst case can block for roughly ten milliseconds per reading. A timer input-capture or non-blocking state machine is preferable for production.
- Yaw estimation is not implemented; the Bluetooth protocol is single-character without framing or checksum.
- Pin assignments are compile-time macros spread across drivers; a different board requires coordinated changes in code and CubeMX.
- PID gains in `System_Init()` are starting values only and require tuning on the real vehicle.

## Further reading

- [`docs/cubemx_setup.md`](docs/cubemx_setup.md) — pin table, peripheral settings, integration notes and bring-up order
- [`docs/learning-path.md`](docs/learning-path.md), [`docs/debug-notes.md`](docs/debug-notes.md), [`docs/references.md`](docs/references.md)

Related repository: [`smart-car-hardware`](https://github.com/lanyunayue/smart-car-hardware) is a separate STM32F103C8T6 hardware-notes repository, not the companion board for this H7 firmware.

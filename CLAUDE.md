# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

STM32F103xB (Cortex-M3) two-axis gimbal stabilization controller. An IMU measures orientation, PID controllers compute corrections, and two PWM servos (pitch + roll) drive the gimbal to point a target vector in world coordinates. Target vectors are updated in real-time via USART1 binary commands.

## Build

```bash
cmake --preset Debug -B build/Debug
cmake --build build/Debug
# or: cmake --build --preset Debug
```

Requires `arm-none-eabi-gcc` on PATH. Build generates `build/Debug/test04.elf`, `.map`, `.hex`, `.bin`.

Toolchain config: [cmake/gcc-arm-none-eabi.cmake](cmake/gcc-arm-none-eabi.cmake). Linker script: [STM32F103XX_FLASH.ld](STM32F103XX_FLASH.ld).

There is no test suite — validation is done on-hardware.

## Architecture

### Hardware pin map

| Peripheral | Pins | Function |
|---|---|---|
| TIM3_CH1 | PA6 (AF_PP) | Pitch servo PWM (50Hz, 500–2500μs → 0–180°) |
| TIM3_CH2 | PA7 (AF_PP) | Roll servo PWM (50Hz, 500–2500μs → 0–180°) |
| USART1 | PA9 (TX), PA10 (RX) | Command input (115200 8N1, DMA TX, interrupt RX) |
| USART2 | PA2 (TX), PA3 (RX) | Debug output (115200 8N1, blocking) |
| USART3 | PB10 (TX), PB11 (RX) | IMU data input (115200 8N1, interrupt RX) |

### Data flow

```
USART3 (IMU) ──irq──▶ IMU_RxCallback() ──▶ ring buffer ──▶ IMU_Parse()
                                                              │
                                                      IMU_Data_t (roll/pitch/yaw)
                                                              │
USART1 (cmd) ──irq──▶ UartCmd_RxCallback() ──▶ 9-byte frame    │
                      UartCmd_ParseLine() ──▶ Target_t (x,y,z)  │
                                                              │
                                                              ▼
                                            Gimbal_Stabilize(target, imu, dt)
                                                              │
                                                              ▼
                                          Servo_SetAngle(pitch) / Servo2_SetAngle(roll)
                                                              │
                                                              ▼
                                          USART1 DMA printf (telemetry out)
```

### Module roles (`lib/`)

- [lib/src/servo.c](lib/src/servo.c) — PWM servo driver. Two channels on TIM3: `Servo_SetAngle` (CH1, pitch), `Servo2_SetAngle` (CH2, roll). Uses `__HAL_TIM_SET_COMPARE` directly (no HAL PWM API calls after init). Assumes 72MHz TIMCLK, PSC=71, ARR=19999.

- [lib/src/imu.c](lib/src/imu.c) — IMU protocol parser for USART3. Supports three frame types (16/40/130 bytes) with 0xAB header + checksum. Parses into `IMU_Data_t` (roll, pitch, yaw, pressure, temperature, acc, gyro, mag). Ring-buffer based, called from main loop.

- [lib/src/pid.c](lib/src/pid.c) — PID controller + gimbal stabilization math. Key function is `Gimbal_Stabilize()` which: (1) normalizes target vector, (2) transforms world→body coords using Euler-angle rotation matrix Rᵀ, (3) computes error angles β=arcsin(a) for pitch and α=atan2(-b,c) for roll, (4) runs two independent PIDs, (5) maps output to servo angles. Includes hysteresis freeze/release to suppress small oscillations.

- [lib/src/uart_cmd.c](lib/src/uart_cmd.c) — Bidirectional USART1: DMA-based non-blocking printf (`UartCmd_Printf`) + interrupt-drive 9-byte binary frame receiver. Frame format: `0xAC 0x01 X_lo X_hi Y_lo Y_hi Z_lo Z_hi checksum` (int16 LE / 100 = float).

### CubeMX-generated code (`Core/`)

All files under `Core/Src/` and `Core/Inc/` follow the STM32CubeMX convention: USER CODE BEGIN/END markers delimit user-editable sections. When re-generating from the `.ioc` file, only code within these markers is preserved.

Key generated files:
- [Core/Src/main.c](Core/Src/main.c) — Entry point, main loop, `HAL_UART_RxCpltCallback` (dispatches UART IRQ bytes to IMU and UART command modules), `HAL_UART_ErrorCallback`
- [Core/Src/usart.c](Core/Src/usart.c) — USART1/2/3 init + MSP (GPIO, DMA, NVIC)
- [Core/Src/tim.c](Core/Src/tim.c) — TIM3 init for 50Hz PWM on CH1 and CH2
- [Core/Src/stm32f1xx_it.c](Core/Src/stm32f1xx_it.c) — ISR handlers for DMA1_CH4/CH5, USART1/3

### Important constraints

- **CubeMX re-generation**: When modifying `.ioc` in STM32CubeMX and re-generating, only code between `USER CODE BEGIN/END` blocks is preserved. User code outside these blocks will be overwritten. User libraries in `lib/` and the root `CMakeLists.txt` are not touched by re-generation.
- **Clock**: 72MHz from HSE (8MHz) × PLLMUL9. APB1=36MHz, APB2=72MHz.
- **Float printf**: Linker flags include `-u _printf_float` to enable float formatting in `snprintf`.
- **New user sources**: Must be added manually to `target_sources()` in the root [CMakeLists.txt](CMakeLists.txt) and optionally to `CMakePresets.json`.

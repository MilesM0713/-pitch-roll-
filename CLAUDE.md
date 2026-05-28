# test04 — STM32F103 二轴云台自稳系统

## 项目概述

基于 STM32F103XB (Cortex-M3) 的二轴舵机云台自稳控制系统。通过 IMU 实时获取姿态角，PID 闭环控制两个舵机（pitch/roll），使云台承载的 Z 轴指向世界坐标系中的目标方向向量。

## 硬件平台

- **MCU**: STM32F103XB (主频 72MHz, HSE + PLL×9)
- **工具链**: GCC ARM None-Eabi (`cmake/gcc-arm-none-eabi.cmake`)
- **构建系统**: CMake 3.22 + Ninja
- **HAL**: STM32CubeMX 生成 (STM32F1xx HAL Driver)

## 外设分配

| 外设 | 功能 | 模式 |
|------|------|------|
| TIM3 CH1 | Pitch 舵机 PWM | 50Hz, 0.5–2.5ms |
| TIM3 CH2 | Roll 舵机 PWM | 50Hz, 0.5–2.5ms |
| USART1 | 上位机双向通信 | DMA TX + 中断 RX |
| USART2 | 调试日志输出 | 阻塞 TX |
| USART3 | IMU 传感器数据接收 | 中断 RX |

## 目录结构

```
├── Core/                    # STM32CubeMX 生成的 HAL 配置代码
│   ├── Inc/                 # 外设头文件 (gpio.h, tim.h, usart.h, dma.h, main.h...)
│   └── Src/                 # 外设初始化 + main.c
├── Drivers/                 # CMSIS + STM32F1xx HAL 库（不修改）
├── lib/                     # 用户功能模块
│   ├── inc/                 # servo.h, imu.h, pid.h, uart_cmd.h
│   └── src/                 # servo.c, imu.c, pid.c, uart_cmd.c
├── cmake/                   # CMake 工具链脚本
├── CMakeLists.txt           # 顶层构建配置
├── CMakePresets.json        # CMake 预设 (Debug/Release, Ninja)
├── test04.ioc               # STM32CubeMX 工程文件
└── build/                   # 编译输出目录（已 gitignore）
```

## 构建与烧录

```bash
# 配置（Debug）
cmake --preset Debug

# 编译
cmake --build build/Debug

# 或一键
cmake --preset Debug && cmake --build build/Debug
```

编译产物：`build/Debug/test04.elf`，通过 `.ld` 链接脚本生成 `.hex`/`.bin` 用于烧录。

## 通信协议

### IMU 数据 (USART3 输入)

- 帧头 `0xAB`，支持 3 种帧类型：basic (16B)、raw (40B)、chain (130B)
- 累加校验，小端序 int16 编码（角度/100、温度/10、气压&times;100）
- IMU 安装方向：pitch 轴物理翻转 180°，代码中通过 `IMU_PITCH_180_CORRECTION` 补偿（`a=-a; c=-c`）
- yaw 符号：旋转矩阵中使用 `y = yaw_deg * DEG_TO_RAD`（不做取反）

### 上位机命令 (USART1 输入)

- 9 字节二进制帧：`0xAC` + `0x01` + X(int16 LE) + Y(int16 LE) + Z(int16 LE) + 校验和
- 坐标真实值 = raw / 100
- 收到有效帧后重置 PID，并通过 USART2 打印确认

### 遥测输出 (USART1 DMA TX)

- 文本格式：`R<roll> P<pitch> Y<yaw> T<tx> <ty> <tz>\r\n`

## 控制算法 ([lib/src/pid.c](lib/src/pid.c))

1. 目标方向向量变换到机体坐标系：`T_body = Rᵀ · T̂`
2. 由 T_body 计算误差角：`β = arcsin(a)` (pitch), `α = atan2(-b, c)` (roll)
3. 两路独立 PID 将误差收敛到 0
4. 输出 ±60° 限幅，映射到舵机角度 (中位 90°)
5. 滞回控制：误差 < 1° 冻结舵机，> 2° 恢复，防微小抖动

## 代码风格约定

- STM32CubeMX 生成的代码段（`USER CODE BEGIN/END` 标记内）可修改
- 标记外的生成代码不可修改（重新生成时会覆盖）
- 用户模块位于 `lib/`，与 CubeMX 生成代码隔离
- PID 参数通过宏定义在 `pid.c` 顶部，运行时也可通过 `Gimbal_GetRollPID()` / `Gimbal_GetPitchPID()` 获取指针调整

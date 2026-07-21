# 基于 STM32N647 的送货小车

> 四轮差速送货小车平台 —— 集成直流电机驱动、编码器测速、MPU9250 航向闭环、摄像头舵机云台、蓝牙遥控及可扩展串行总线舵机/步进电机协议栈。

---

## 目录

- [项目概述](#项目概述)
- [硬件平台](#硬件平台)
- [功能特性](#功能特性)
- [系统架构](#系统架构)
- [目录结构](#目录结构)
- [引脚分配](#引脚分配)
- [模块说明](#模块说明)
  - [电机驱动](#1-四通道直流电机驱动)
  - [编码器](#2-四路正交编码器)
  - [PID 控制器](#3-pid-控制器)
  - [小车底盘控制](#4-小车底盘控制)
  - [小车动作指令](#5-小车动作指令)
  - [摄像头舵机](#6-摄像头舵机云台)
  - [MPU9250 姿态传感器](#7-mpu9250-姿态传感器)
  - [蓝牙遥控](#8-蓝牙遥控通信)
  - [调试串口](#9-调试串口)
  - [分层协议栈](#10-分层协议栈usera)
  - [PID 调参工具](#11-pid-调参工具)
- [控制模式](#控制模式)
- [蓝牙通信协议](#蓝牙通信协议)
- [构建与开发](#构建与开发)
- [启动流程](#启动流程)
- [版本历史](#版本历史)
- [待开发功能](#待开发功能)

---

## 项目概述

本项目是基于 **STM32N647**（Cortex-M55，600MHz）的**四轮送货小车**嵌入式固件平台。小车通过四路直流电机驱动、正交编码器速度反馈、MPU9250 九轴 IMU 航向闭环，实现精确的速度控制和角度转向；搭载 ES08MA II 摄像头舵机云台，可在转弯时自动反向补偿以保持摄像头视野稳定；支持蓝牙文本指令和二进制数据包双模遥控；并预留了串行总线舵机与步进电机的分层协议栈，具备良好的可扩展性。

- **开发板：** 正点原子 ATK-DNN647
- **MCU：** STM32N647X0HxQ（Cortex-M55, ARMv8.1-M, TrustZone）
- **主频：** PLL1 600MHz（HSE 48MHz → PLL → 600MHz）
- **工具链：** STM32CubeMX 6.17.0 + CMake + Ninja + GCC ARM (`arm-none-eabi-gcc`)

---

## 硬件平台

| 组件 | 型号/规格 | 接口 |
|---|---|---|
| 主控 | STM32N647X0HxQ (VFBGA264) | — |
| 电机驱动 | 四路直流有刷电机驱动板 | TIM8 四通道 PWM + 8× GPIO 方向 + STBY |
| 编码器 | 四路正交编码器 (1320 线/圈) | 8× GPIO EXTI 双边沿 |
| 车轮 | 轮周长 204.203 mm | — |
| IMU | MPU9250 九轴传感器 | I2C2 (400kHz) |
| 舵机 | ES08MA II | TIM9 CH1 PWM |
| 蓝牙 | HC-05 / 同类串口蓝牙模块 | USART3 (9600 8N1) |
| 调试 | USB 转串口 | USART1 (115200 8N1) |
| 按键 | KEY0, KEY1, KEY2, KEY_UP | GPIO 输入 |

---

## 功能特性

- ✅ **四通道直流电机驱动** — 正转/反转/刹车/滑行，20kHz PWM，带死区补偿
- ✅ **四路正交编码器测速** — 软件正交解码（4× 分辨率），10ms 周期速度计算
- ✅ **速度 PID 闭环控制** — 位置式 PID，带积分分离、积分限幅、微分低通滤波
- ✅ **航向角闭环转向** — MPU9250 陀螺仪 Z 轴积分偏航角，PD 控制器 ±90° 精确转向
- ✅ **偏航保持直行** — 基于陀螺仪的直线行走修正
- ✅ **摄像头舵机云台** — 0°–170° 范围，转弯时自动反向补偿保持视野
- ✅ **蓝牙遥控** — 文本指令 + 二进制数据包双模，带校验和超时保护
- ✅ **调试串口** — printf 风格输出，偏航数据捕获与回放
- ✅ **分层协议栈** — 支持串行总线舵机（兼容 legacy 0x55 / HX 0xFF 协议）和步进电机
- ✅ **TrustZone 安全隔离** — RIF 安全引脚属性配置
- ✅ **PC 端 PID 调参工具** — Python 上位机，实时遥测与参数下发

---

## 系统架构

```
┌─────────────────────────────────────────────────────┐
│                   PC 端调参工具                       │
│         (packet_client.py / PID 调参)                │
└──────────────────┬──────────────────────────────────┘
                   │ USB 串口 (USART1)
┌──────────────────▼──────────────────────────────────┐
│                  蓝牙模块 (USART3)                    │
│          文本指令 / 二进制数据包                      │
└──────────────────┬──────────────────────────────────┘
                   │
┌──────────────────▼──────────────────────────────────┐
│              小车控制层 (car_control)                  │
│  ┌──────────┐ ┌──────────┐ ┌───────────────────┐   │
│  │ 速度 PID  │ │ 角度 PD  │ │ 偏航保持 修正量    │   │
│  │ (每轮)   │ │ (转向)   │ │ (直行)            │   │
│  └────┬─────┘ └────┬─────┘ └────────┬──────────┘   │
│       │             │               │               │
│  ┌────▼─────────────▼───────────────▼───────────┐   │
│  │              PWM 输出 (TIM8)                  │   │
│  │         Motor A/B/C/D → 四轮驱动              │   │
│  └──────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────┘
                   │
┌──────────────────▼──────────────────────────────────┐
│              传感器反馈层                              │
│  ┌──────────────┐  ┌──────────────┐                 │
│  │ 编码器 ×4    │  │ MPU9250 IMU │                  │
│  │ (EXTI 测速)  │  │ (I2C2 偏航) │                  │
│  └──────────────┘  └──────────────┘                 │
└─────────────────────────────────────────────────────┘
```

### TrustZone 双固件架构

| 固件 | 起始地址 | 大小 | 功能 |
|---|---|---|---|
| **FSBL** (一级引导) | `0x34180400` | 255 KB Flash / 256 KB RAM | 时钟初始化、缓存使能、跳转至 Appli |
| **Appli** (安全应用) | `0x34000400` | 511 KB Flash / 1536 KB RAM | 主应用固件，全部外设与控制逻辑 |

---

## 目录结构

```
stm32n647/
├── README.md                        ← 本文件
├── PROJECT_FUNCTIONS.md             ← 英文功能说明
├── 舵机.md                          ← 舵机需求说明
├── stm32n647.ioc                    ← CubeMX 项目配置
├── CMakeLists.txt                   ← 根 CMake
├── CMakePresets.json                ← Debug/Release 预设
├── gcc-arm-none-eabi.cmake          ← GCC 工具链文件
├── starm-clang.cmake                ← ST ARM Clang 工具链文件
│
├── Appli/                           ← 安全应用固件
│   └── Core/
│       ├── Inc/                     ← 头文件
│       │   ├── main.h, gpio.h, i2c.h, usart.h, tim.h
│       │   ├── stm32n6xx_hal_conf.h, stm32n6xx_it.h
│       │   ├── motor_driver.h       ← 电机驱动
│       │   ├── encoder.h            ← 编码器
│       │   ├── pid.h                ← PID 控制器
│       │   ├── car_control.h        ← 底盘控制
│       │   ├── car_action.h         ← 动作指令
│       │   ├── camera_servo.h       ← 摄像头舵机
│       │   ├── mpu9250.h            ← IMU 传感器
│       │   └── debug_uart.h         ← 调试串口
│       └── Src/                     ← 源文件（对应上述 .h）
│
├── FSBL/                            ← 一级引导固件
│   └── Core/{Inc,Src,Startup}/
│
├── Drivers/                         ← STM32 HAL/CMSIS 库
│   ├── CMSIS/
│   └── STM32N6xx_HAL_Driver/
│
├── User/                            ← 分层应用框架（扩展）
│   ├── System/                      ← 任务调度层
│   │   ├── chassis_task.h           ← 底盘任务
│   │   ├── communication_task.h     ← 通信任务
│   │   ├── packet_task.h            ← 数据包任务
│   │   ├── serial_servo_task.h      ← 串行舵机任务
│   │   └── stepper_task.h           ← 步进电机任务
│   ├── Peripherals/                 ← 设备逻辑层（无 HAL 依赖）
│   │   ├── encoder_motor_peripherals.h
│   │   ├── serial_servo_peripherals.h
│   │   └── stepper_motor_peripherals.h
│   ├── Protocol/                    ← 协议解析层
│   │   ├── command_protocol.h
│   │   ├── packet_protocol.h
│   │   └── serial_servo_protocol.h
│   ├── Portings/                    ← HAL 适配层
│   │   ├── uart_porting.h
│   │   ├── encoder_motor_porting.h
│   │   ├── stepper_motor_porting.h
│   │   ├── serial_servo_porting.h
│   │   └── internal_flash_porting.h
│   └── Utils/                       ← 工具算法（PID、滤波等）
│
├── User/Tools/                      ← PC 端工具
│   ├── PID调参/                     ← Python PID 调参工具
│   │   ├── packet_client.py
│   │   ├── config.json
│   │   ├── requirements.txt
│   │   ├── PID调参说明.md
│   │   └── PID调试方法.md
│   ├── float_to_hex_tool.c          ← 浮点数转十六进制
│   └── packet_checksum_tool.c       ← 数据包校验和工具
│
└── Secure_nsclib/                   ← 非安全可调用库
```

---

## 引脚分配

### 电机驱动

| 信号 | 引脚 | 功能 |
|---|---|---|
| PWMA | PQ3 | Motor A PWM (TIM8_CH1) |
| PWMB | PQ5 | Motor B PWM (TIM8_CH2) |
| PWMC | PQ7 | Motor C PWM (TIM8_CH3) |
| PWMD | PG14 | Motor D PWM (TIM8_CH4) |
| AIN1 | PC1 | Motor A 方向 1 |
| AIN2 | PF2 | Motor A 方向 2 |
| BIN1 | PG8 | Motor B 方向 1 |
| BIN2 | PD6 | Motor B 方向 2 |
| CIN1 | PB13 | Motor C 方向 1 |
| CIN2 | PQ1 | Motor C 方向 2 |
| DIN1 | PQ4 | Motor D 方向 1 |
| DIN2 | PQ6 | Motor D 方向 2 |
| STBY | PH7 | 电机驱动板使能 |

### 编码器

| 信号 | 引脚 | EXTI 中断 |
|---|---|---|
| E1A | PA0 | EXTI0 |
| E1B | PA1 | EXTI1 |
| E2A | PB4 | EXTI4 |
| E2B | PB5 | EXTI5 |
| E3A | PA8 | EXTI8 |
| E3B | PA9 | EXTI9 |
| E4A | PA10 | EXTI10 |
| E4B | PA11 | EXTI11 |

### 传感器与外设

| 信号 | 引脚 | 功能 |
|---|---|---|
| I2C2_SDA | PD4 | MPU9250 数据线 |
| I2C2_SCL | PD14 | MPU9250 时钟线 |
| TIM9_CH1 | PF7 | 摄像头舵机 PWM |
| USART1_TX | PE5 | 调试串口发送 |
| USART1_RX | PE6 | 调试串口接收 |
| USART3_TX | PC10 | 蓝牙模块发送 |
| USART3_RX | PC11 | 蓝牙模块接收 |

### 按键

| 信号 | 引脚 | 模式 |
|---|---|---|
| KEY0 | PC6 | 上拉输入 |
| KEY1 | PD1 | 上拉输入 |
| KEY2 | PG11 | 上拉输入 |
| KEY_UP | PC13 | 下拉输入 |

---

## 模块说明

### 1. 四通道直流电机驱动

**文件：** [`motor_driver.c`](Appli/Core/Src/motor_driver.c) / [`motor_driver.h`](Appli/Core/Inc/motor_driver.h)

- 基于 TIM8 四通道 PWM（20kHz, 预分频=0, 周期=19999）
- 四种工作模式：**滑行 (COAST)** / **正转 (FORWARD)** / **反转 (REVERSE)** / **刹车 (BRAKE)**
- STBY 引脚控制驱动板功率级使能
- API：`MotorDriver_Init()`, `SetMode()`, `SetDuty()`, `SetSpeed()`, `Stop()`, `Brake()`, `StopAll()`, `SetPwmPulse()`

### 2. 四路正交编码器

**文件：** [`encoder.c`](Appli/Core/Src/encoder.c) / [`encoder.h`](Appli/Core/Inc/encoder.h)

- 8× GPIO EXTI 双边沿中断，软件状态转移表实现 4× 分辨率正交解码
- 编码器规格：**1320 线/圈**，轮周长 **204.203 mm**
- `Encoder_GetSpeedMmS()` 每 10ms 计算速度 (mm/s)
- 支持每路独立配置正反转方向

### 3. PID 控制器

**文件：** [`pid.c`](Appli/Core/Src/pid.c) / [`pid.h`](Appli/Core/Inc/pid.h)

- 位置式 PID 算法
- 特性：积分分离、积分限幅、微分低通滤波 (α=0.3)、输出限幅
- 默认参数（速度环）：Kp=0.5, Ki=0.3, Kd=0.002
- 默认参数（角度环）：Kp=11.0, Kd=0.8

### 4. 小车底盘控制

**文件：** [`car_control.c`](Appli/Core/Src/car_control.c) / [`car_control.h`](Appli/Core/Inc/car_control.h)

核心控制模块，支持五种工作模式：

| 模式 | 说明 |
|---|---|
| `CAR_MODE_STOP` | 全部停止 |
| `CAR_MODE_OPEN_PWM` | 开环 PWM 直驱 |
| `CAR_MODE_SPEED_PID` | 每轮独立速度 PID 闭环 |
| `CAR_MODE_TURN_ANGLE` | 陀螺仪偏航角 PD 闭环转向 |
| `CAR_MODE_YAW_HOLD_PWM` | 开环直行 + 陀螺仪偏航保持修正 |

- 车轮映射：左前=C, 右前=B, 左后=D, 右后=A
- 死区补偿：±1600 PWM 计数
- PWM 范围：±12000 / 19999
- `CarControl_10msTask()` 为 10ms 周期控制主循环

### 5. 小车动作指令

**文件：** [`car_action.c`](Appli/Core/Src/car_action.c) / [`car_action.h`](Appli/Core/Inc/car_action.h)

高层动作封装：
- `CarAction_StartStraight(pwm)` — 直行（默认 PWM=3500）
- `CarAction_Stop()` — 停止
- `CarAction_TurnLeft90()` / `CarAction_TurnRight90()` — 90° 转向
- `CarAction_ServoLookLeft()` / `CarAction_ServoLookRight()` / `CarAction_ServoLookCenter()` — 舵机视角控制

### 6. 摄像头舵机云台

**文件：** [`camera_servo.c`](Appli/Core/Src/camera_servo.c) / [`camera_servo.h`](Appli/Core/Inc/camera_servo.h)

- 型号：**ES08MA II**，TIM9 CH1 (PF7) PWM 控制
- 角度范围：**0°（左）~ 170°（右）**，中心 85°
- 脉宽范围：600μs (0°) ~ 2400μs (170°)，中点 1500μs
- 平滑步进：每 10ms 步进 1°
- **转弯自动补偿**：`CompensateCarLeftTurn()` — 左转时舵机右转，保持摄像头始终面向目标

### 7. MPU9250 姿态传感器

**文件：** [`mpu9250.c`](Appli/Core/Src/mpu9250.c) / [`mpu9250.h`](Appli/Core/Inc/mpu9250.h)

- I2C2 通信，自动探测地址（0x68 / 0x69），兼容多款 WHO_AM_I 值
- 配置：陀螺仪 ±250dps (131 LSB/dps)，DLPF 配置 3，采样率分频 9
- 陀螺仪 Z 轴静止校准（N 次采样平均求零偏）
- 偏航角梯形积分，归一化至 ±180°
- `MPU9250_Task10ms()` 每 10ms 更新陀螺仪和偏航角

### 8. 蓝牙遥控通信

**文件：** [`main.c`](Appli/Core/Src/main.c)（内联函数）

- USART3 中断接收，9600 baud
- **双协议支持：**

| 模式 | 格式 | 示例 |
|---|---|---|
| **文本模式** | 单 ASCII 字符 | `F`=前进, `S`=停止, `L`=左转, `R`=右转, `I`=舵机左, `O`=舵机右, `P`=舵机中 |
| **数据包模式** | `AA BB cmd len payload checksum` | `AA BB 01 08 ...` (电机控制) |

- 300ms 超时保护、校验和验证、缓冲区溢出保护

### 9. 调试串口

**文件：** [`debug_uart.c`](Appli/Core/Src/debug_uart.c) / [`debug_uart.h`](Appli/Core/Inc/debug_uart.h)

- USART1 115200 baud printf 风格输出
- 函数：`SendString()`, `SendInt32()`, `SendFloat2()`, `SendHex8()`, `SendHalStatus()`
- MPU 探测输出：`SendMpuProbe()`, `SendGyroZ()`
- 偏航数据捕获：50 采样点 ×100ms 间隔环形缓冲，指令 `Y` 回放

### 10. 分层协议栈（User/）

`User/` 目录采用分层架构，将应用与 HAL 解耦：

| 层级 | 目录 | 职责 | HAL 依赖 |
|---|---|---|---|
| **系统任务** | `System/` | FreeRTOS 任务入口、指令分发、控制循环 | 间接 |
| **设备逻辑** | `Peripherals/` | 编码器电机、串行舵机、步进电机状态逻辑 | ❌ 无 |
| **协议解析** | `Protocol/` | 字符串指令解析、二进制包编解码 | ❌ 无 |
| **硬件适配** | `Portings/` | STM32 HAL 绑定 (UART/TIM/GPIO/DMA/Flash) | ✅ 有 |
| **工具算法** | `Utils/` | PID、滤波器等可复用算法 | ❌ 无 |

**支持的扩展外设：**
- **串行总线舵机** — 兼容 legacy (0x55 头) 和 HX (0xFF 头) 协议，最多 9 路
- **步进电机** — 绝对位置控制 (0~665 步)

**二进制数据包协议**（详细规范见 `User/packet_protocol_spec.txt`）：

```
AA BB cmd length payload checksum
```

| 指令 | 代码 | 说明 |
|---|---|---|
| `MOTOR` | 0x01 | 四轮电机转速控制 |
| `STEPPER` | 0x02 | 步进电机位置控制 |
| `SET_PID` | 0x03 | PID 参数在线调节 |
| `BUS_SERVO` | 0x04 | 串行总线舵机控制 |
| `MOTOR_STATE` | 0x82 | 电机状态回传 |
| `STEPPER_STATE` | 0x83 | 步进电机状态回传 |
| `SERVO_STATE` | 0x84 | 舵机状态回传 |

> 负载采用 IEEE 754 单精度浮点数小端序。

### 11. PID 调参工具

**目录：** [`User/Tools/PID调参/`](User/Tools/PID调参/)

- **语言：** Python
- **通信：** COM7 @ 115200 串口
- **功能：** 实时下发 PID 参数、遥测数据采集、CSV 记录
- **配置文件：** `config.json`（各轮独立 PID 参数）
- **运行记录：** `runs/` 目录下保存多轮调参遥测 CSV

---

## 控制模式

小车支持以下控制模式，由 `car_control.c` 中的 `CarMode` 枚举定义：

```
         ┌──────────────────┐
         │   CAR_MODE_STOP   │  ← 初始 / 急停
         └────────┬─────────┘
                  │
     ┌────────────┼────────────┐
     ▼            ▼            ▼
┌─────────┐ ┌──────────┐ ┌──────────────┐
│OPEN_PWM │ │SPEED_PID │ │TURN_ANGLE    │
│开环驱动 │ │速度闭环  │ │角度闭环转向  │
└─────────┘ └──────────┘ └──────────────┘
                  │
                  ▼
         ┌──────────────┐
         │YAW_HOLD_PWM  │
         │偏航保持直行  │
         └──────────────┘
```

**角度转向流程：**
1. 记录当前偏航角作为目标参考
2. 如果是 90° 右转 → 目标 = 当前 + 90°；左转 → 目标 - 90°
3. PD 控制器根据角度误差计算 PWM 输出（两轮正转、两轮反转）
4. 到达目标角度 ± 容差范围内 → 停止

**偏航保持直行流程：**
1. 以开环 PWM 驱动四轮直行
2. 实时读取陀螺仪偏航角误差
3. PD 修正量叠加到左右轮 PWM 上，抵消跑偏

---

## 蓝牙通信协议

### 文本指令（单字符）

| 字符 | 功能 | 对应函数 |
|---|---|---|
| `F` | 前进 | `CarAction_StartStraight(3500)` |
| `S` | 停止 | `CarAction_Stop()` |
| `L` | 左转 90° | `CarAction_TurnLeft90()` |
| `R` | 右转 90° | `CarAction_TurnRight90()` |
| `I` | 舵机左转 | `CarAction_ServoLookLeft()` |
| `O` | 舵机右转 | `CarAction_ServoLookRight()` |
| `P` | 舵机居中 | `CarAction_ServoLookCenter()` |

### 二进制数据包

详见 [User/ 分层协议栈](#10-分层协议栈usera) 及 `User/packet_protocol_spec.txt`。

---

## 构建与开发

### 环境要求

- **CMake** ≥ 3.22
- **Ninja** 构建系统
- **GCC ARM** 工具链 (`arm-none-eabi-gcc`) 或 **ST ARM Clang** (`starm-clang`)
- **STM32CubeMX** 6.17.0（用于修改 `.ioc` 配置）

### 编译

```bash
# 配置 Debug 构建
cmake --preset Debug

# 编译
cmake --build --preset Debug

# 或使用 Release 预设
cmake --preset Release
cmake --build --preset Release
```

### 编译选项

```cmake
-mcpu=cortex-m55 -mfpu=fpv5-d16 -mfloat-abi=hard -mcmse
```

- C 标准：C11
- TrustZone CMSE 安全扩展已启用

### 烧录

使用 STM32CubeProgrammer 或 ST-LINK 工具，分别烧录 FSBL 和 Appli 固件到对应地址：

| 固件 | Flash 起始地址 |
|---|---|
| FSBL | `0x34180400` |
| Appli | `0x34000400` |

---

## 启动流程

```
系统上电
  │
  ▼
FSBL 启动 (0x34180400)
  ├── HAL_Init()
  ├── 系统时钟配置 (PLL1: HSE 48MHz → 600MHz)
  ├── I-Cache / D-Cache 使能
  └── 跳转至 Appli (0x34000400)
        │
        ▼
Appli 启动
  ├── HAL_Init()
  ├── MX_GPIO_Init()        ← GPIO 初始化
  ├── MX_TIM8_Init()        ← 电机 PWM 初始化
  ├── MX_I2C2_Init()        ← I2C2 初始化
  ├── MX_USART1_UART_Init() ← 调试串口初始化
  ├── MX_USART3_UART_Init() ← 蓝牙串口初始化
  ├── MX_TIM9_Init()        ← 舵机 PWM 初始化
  ├── SystemIsolation_Config() ← RIF 安全引脚配置
  ├── CarControl_Init()     ← 底盘控制初始化
  ├── CameraServo_Init()    ← 舵机初始化
  ├── MPU9250_Init()        ← IMU 初始化 + 陀螺仪校准
  ├── CarAction_Stop()      ← 安全停止
  ├── App_BluetoothStartReceive() ← 蓝牙接收就绪
  │
  └── 主循环 (无限循环)
        ├── CarControl_10msTask()   ← 底盘控制 (10ms)
        ├── CameraServo_Task10ms()  ← 舵机平滑步进 (10ms)
        ├── MPU9250_Task10ms()      ← IMU 数据更新 (10ms)
        ├── App_BluetoothTask()     ← 蓝牙指令处理
        └── DebugUart_Task()        ← 调试指令处理
```

---

## 版本历史

| 提交 | 说明 |
|---|---|
| `5e55e4f` | 仓库初始化 |
| `98546be` | 蓝牙模块调试完成 |
| `fdc1630` | 舵机 + 蓝牙功能联调 |
| `3924a46` | 舵机随小车转向联动补偿 |
| `49a6c5d` | **基本功能全部实现** — 摄像头舵机控制、小车动作控制、控制逻辑、其他功能 |

---

## 待开发功能

- [ ] FreeRTOS 任务调度集成（框架已搭建）
- [ ] 摄像头视觉处理与物体识别
- [ ] 自主导航与路径规划
- [ ] FSBL 安全启动校验（固件签名验证）
- [ ] 运行时故障上报与诊断
- [ ] OTA 固件升级
- [ ] 移动端 App 遥控（替代蓝牙文本指令）

---

## 参考文档

- [PROJECT_FUNCTIONS.md](PROJECT_FUNCTIONS.md) — 英文功能详细说明
- [舵机.md](舵机.md) — 舵机控制需求说明
- `ATK-DNN647 IO引脚分配表.xlsx` — 开发板完整引脚分配表
- `User/packet_protocol_spec.txt` — 二进制数据包协议规范
- `User/Tools/PID调参/PID调参说明.md` — PID 调参工具使用说明

---

> 开发平台：STM32CubeMX 6.17.0 · 工具链：GCC ARM / ST ARM Clang · 构建系统：CMake + Ninja · 主控：STM32N647 Cortex-M55 @ 600MHz

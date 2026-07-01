# STM32N647 Project Functions

## Project Overview

This repository is an STM32CubeMX/CMake project for the STM32N647 series. It is split into two firmware images:

- `FSBL`: first-stage bootloader project.
- `Appli`: secure application project.

The current application firmware focuses on low-level board bring-up and a four-channel DC motor driver. The motor driver provides PWM speed control, GPIO direction control, standby control, coast stop, and brake functions.

After startup, the current firmware runs a simple motor verification sequence: Motor A, Motor B, Motor C, and Motor D run one by one for 3 seconds each, then all motors stop.

## Implemented Functions

### 1. Four-Channel DC Motor Driver

The application includes a reusable motor driver module:

- Header: `Appli/Core/Inc/motor_driver.h`
- Source: `Appli/Core/Src/motor_driver.c`

It supports four motors:

| Motor ID | Direction pins | PWM output | TIM8 channel |
| --- | --- | --- | --- |
| Motor A | `AIN1`, `AIN2` | `PWMA` | `TIM_CHANNEL_1` |
| Motor B | `BIN1`, `BIN2` | `PWMB` | `TIM_CHANNEL_2` |
| Motor C | `CIN1`, `CIN2` | `PWMC` | `TIM_CHANNEL_3` |
| Motor D | `DIN1`, `DIN2` | `PWMD` | `TIM_CHANNEL_4` |

The driver exposes these functions:

- `MotorDriver_Init(TIM_HandleTypeDef *pwm_tim)`: initializes the driver, starts TIM PWM channels, stops all motors, then enables standby.
- `MotorDriver_SetStandby(uint8_t enabled)`: controls the motor driver's `STBY` pin.
- `MotorDriver_SetMode(MotorDriver_MotorId motor, MotorDriver_Mode mode)`: sets motor mode to coast, forward, reverse, or brake.
- `MotorDriver_SetDuty(MotorDriver_MotorId motor, uint8_t duty_percent)`: sets PWM duty cycle from 0% to 100%.
- `MotorDriver_SetSpeed(MotorDriver_MotorId motor, int8_t speed_percent)`: sets signed speed from -100% to +100%; positive is forward, negative is reverse, zero stops the motor.
- `MotorDriver_Stop(MotorDriver_MotorId motor)`: sets duty to 0% and puts the motor in coast mode.
- `MotorDriver_Brake(MotorDriver_MotorId motor)`: applies 100% PWM and sets both direction pins high.
- `MotorDriver_StopAll(void)`: stops all four motors.

### 2. Four-Motor Startup Test

After `MotorDriver_Init(&htim8)` succeeds, `Appli/Core/Src/main.c` runs a basic motor test:

1. Motor A runs forward for 3 seconds.
2. Motor A stops, then the firmware waits 200 ms.
3. Motor B runs forward for 3 seconds.
4. Motor B stops, then the firmware waits 200 ms.
5. Motor C runs forward for 3 seconds.
6. Motor C stops, then the firmware waits 200 ms.
7. Motor D runs forward for 3 seconds.
8. Motor D stops, then the firmware waits 200 ms.
9. `MotorDriver_StopAll()` is called.

The test parameters are defined in `Appli/Core/Src/main.c`:

```c
#define MOTOR_TEST_SPEED_PERCENT 50
#define MOTOR_TEST_RUN_TIME_MS   3000U
#define MOTOR_TEST_PAUSE_MS      200U
```

The current test speed is 50% PWM duty cycle. This is intended as a bring-up test for verifying motor wiring, direction pins, PWM outputs, and standby control.

### 3. TIM8 PWM Output

`Appli/Core/Src/main.c` configures TIM8 as a four-channel PWM generator:

- Prescaler: `0`
- Period: `19999`
- PWM mode: `TIM_OCMODE_PWM1`
- Initial pulse: `0`
- Channels enabled by the motor driver: CH1, CH2, CH3, CH4

PWM pins are configured in `HAL_TIM_MspPostInit()`:

| PWM signal | GPIO pin | Alternate function |
| --- | --- | --- |
| `PWMA` | `PQ3` | `TIM8_CH1` |
| `PWMB` | `PQ5` | `TIM8_CH2` |
| `PWMC` | `PQ7` | `TIM8_CH3` |
| `PWMD` | `PG14` | `TIM8_CH4` |

### 4. Motor Direction and Standby GPIO

The application configures GPIO outputs for motor direction and standby control.

| Signal | GPIO pin | Purpose |
| --- | --- | --- |
| `AIN1` | `PC1` | Motor A direction input 1 |
| `AIN2` | `PF2` | Motor A direction input 2 |
| `BIN1` | `PG8` | Motor B direction input 1 |
| `BIN2` | `PD6` | Motor B direction input 2 |
| `CIN1` | `PB13` | Motor C direction input 1 |
| `CIN2` | `PQ1` | Motor C direction input 2 |
| `DIN1` | `PQ4` | Motor D direction input 1 |
| `DIN2` | `PQ6` | Motor D direction input 2 |
| `STBY` | `PH7` | Motor driver standby enable |

At startup, all motor direction pins and `STBY` are reset. After `MotorDriver_Init()` succeeds, the driver enables `STBY`.

### 5. Encoder Input Interrupt Configuration

The application configures eight GPIO inputs as external interrupt lines for four quadrature encoder channels. These inputs use pull-up resistors and trigger on both rising and falling edges.

| Encoder signal | GPIO pin | EXTI IRQ |
| --- | --- | --- |
| `E1A` | `PA0` | `EXTI0_IRQn` |
| `E1B` | `PA1` | `EXTI1_IRQn` |
| `E2A` | `PB4` | `EXTI4_IRQn` |
| `E2B` | `PB5` | `EXTI5_IRQn` |
| `E3A` | `PA8` | `EXTI8_IRQn` |
| `E3B` | `PA9` | `EXTI9_IRQn` |
| `E4A` | `PA10` | `EXTI10_IRQn` |
| `E4B` | `PA11` | `EXTI11_IRQn` |

The interrupt handlers currently call `HAL_GPIO_EXTI_IRQHandler()` for each pin. Encoder counting or speed estimation logic has not been implemented yet.

### 6. I2C2 Peripheral Configuration

The application initializes I2C2:

- Instance: `I2C2`
- Addressing mode: 7-bit
- Timing register: `0x109035B7`
- Analog filter: enabled
- Digital filter: disabled

I2C2 pins:

| Signal | GPIO pin | Alternate function |
| --- | --- | --- |
| `I2C2_SDA` | `PD4` | `GPIO_AF4_I2C2` |
| `I2C2_SCL` | `PD14` | `GPIO_AF4_I2C2` |

No I2C device transaction logic is currently present in the main loop.

### 7. STM32N6 Security and Isolation Configuration

The application calls `SystemIsolation_Config()` to enable RIFSC clocking and configure required GPIO pins as secure, non-privileged pins by using:

```c
HAL_GPIO_ConfigPinAttributes(..., GPIO_PIN_SEC | GPIO_PIN_NPRIV);
```

This matches the secure application layout generated for the STM32N647 project.

### 8. FSBL Project

The `FSBL` project contains a minimal first-stage bootloader image generated by STM32CubeMX. It initializes HAL, configures clocks, initializes GPIOH, and then enters an empty loop.

At the moment, no custom boot or handoff logic has been added in `FSBL/Core/Src/main.c`.

## Current Application Flow

The application startup flow is:

1. Call `HAL_Init()`.
2. Initialize GPIO.
3. Initialize TIM8 PWM.
4. Initialize I2C2.
5. Configure system isolation attributes.
6. Initialize the four-channel motor driver with TIM8.
7. Run the four-motor startup test: A, B, C, and D each run forward for 3 seconds.
8. Stop all motors.
9. Enter an empty infinite loop.

Current `main()` only runs this one-time motor test. It does not yet read encoders, communicate over I2C, or run a closed-loop control loop.

## Build System

The project uses CMake presets with Ninja:

- Root project: `stm32n647`
- Application target: `stm32n647_Appli`
- FSBL target: `stm32n647_FSBL`
- Toolchain file: `gcc-arm-none-eabi.cmake`
- Main presets: `Debug`, `Release`

The application uses C11 and Cortex-M55 compile flags with TrustZone/CMSE enabled:

```cmake
-mcpu=cortex-m55 -mfpu=fpv5-d16 -mfloat-abi=hard -mcmse
```

## Not Yet Implemented

The following pieces are configured or scaffolded, but not fully implemented:

- Encoder count accumulation and quadrature decoding.
- Motor speed closed-loop control.
- I2C read/write transactions with external devices.
- Application-level state machine or command interface.
- FSBL custom boot handoff behavior.
- Runtime fault reporting beyond entering `Error_Handler()`.

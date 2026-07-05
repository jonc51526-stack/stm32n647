/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : motor_driver.h
  * @brief          : Four-channel DC motor driver interface.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef enum
{
  MOTOR_DRIVER_MOTOR_A = 0,
  MOTOR_DRIVER_MOTOR_B,
  MOTOR_DRIVER_MOTOR_C,
  MOTOR_DRIVER_MOTOR_D,
  MOTOR_DRIVER_MOTOR_COUNT
} MotorDriver_MotorId;

typedef enum
{
  MOTOR_DRIVER_COAST = 0,
  MOTOR_DRIVER_FORWARD,
  MOTOR_DRIVER_REVERSE,
  MOTOR_DRIVER_BRAKE
} MotorDriver_Mode;

HAL_StatusTypeDef MotorDriver_Init(TIM_HandleTypeDef *pwm_tim);
void MotorDriver_SetStandby(uint8_t enabled);
void MotorDriver_SetMode(MotorDriver_MotorId motor, MotorDriver_Mode mode);
void MotorDriver_SetDuty(MotorDriver_MotorId motor, uint8_t duty_percent);
void MotorDriver_SetSpeed(MotorDriver_MotorId motor, int8_t speed_percent);
void MotorDriver_SetPwmPulse(MotorDriver_MotorId motor, int16_t pwm_pulse);
void MotorDriver_Stop(MotorDriver_MotorId motor);
void MotorDriver_Brake(MotorDriver_MotorId motor);
void MotorDriver_StopAll(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_DRIVER_H */


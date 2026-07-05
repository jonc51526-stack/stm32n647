/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : motor_driver.c
  * @brief          : Four-channel DC motor driver implementation.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "motor_driver.h"

typedef struct
{
  GPIO_TypeDef *in1_port;
  uint16_t in1_pin;
  GPIO_TypeDef *in2_port;
  uint16_t in2_pin;
  uint32_t pwm_channel;
} MotorDriver_Channel;

static TIM_HandleTypeDef *motor_pwm_tim;

static const MotorDriver_Channel motor_channels[MOTOR_DRIVER_MOTOR_COUNT] =
{
  { AIN1_GPIO_Port, AIN1_Pin, AIN2_GPIO_Port, AIN2_Pin, TIM_CHANNEL_1 },
  { BIN1_GPIO_Port, BIN1_Pin, BIN2_GPIO_Port, BIN2_Pin, TIM_CHANNEL_2 },
  { CIN1_GPIO_Port, CIN1_Pin, CIN2_GPIO_Port, CIN2_Pin, TIM_CHANNEL_3 },
  { DIN1_GPIO_Port, DIN1_Pin, DIN2_GPIO_Port, DIN2_Pin, TIM_CHANNEL_4 }
};

static uint8_t MotorDriver_IsValidMotor(MotorDriver_MotorId motor)
{
  return ((uint32_t)motor < (uint32_t)MOTOR_DRIVER_MOTOR_COUNT);
}

static void MotorDriver_WritePins(const MotorDriver_Channel *channel,
                                  GPIO_PinState in1_state,
                                  GPIO_PinState in2_state)
{
  HAL_GPIO_WritePin(channel->in1_port, channel->in1_pin, in1_state);
  HAL_GPIO_WritePin(channel->in2_port, channel->in2_pin, in2_state);
}

static void MotorDriver_WriteCompare(const MotorDriver_Channel *channel,
                                     uint8_t duty_percent)
{
  uint32_t period;
  uint32_t pulse;

  if (motor_pwm_tim == NULL)
  {
    return;
  }

  if (duty_percent > 100U)
  {
    duty_percent = 100U;
  }

  period = __HAL_TIM_GET_AUTORELOAD(motor_pwm_tim);
  pulse = ((period + 1U) * (uint32_t)duty_percent) / 100U;
  if (pulse > period)
  {
    pulse = period;
  }

  __HAL_TIM_SET_COMPARE(motor_pwm_tim, channel->pwm_channel, pulse);
}

static void MotorDriver_WriteComparePulse(const MotorDriver_Channel *channel,
                                          uint32_t pulse)
{
  uint32_t period;

  if (motor_pwm_tim == NULL)
  {
    return;
  }

  period = __HAL_TIM_GET_AUTORELOAD(motor_pwm_tim);
  if (pulse > period)
  {
    pulse = period;
  }

  __HAL_TIM_SET_COMPARE(motor_pwm_tim, channel->pwm_channel, pulse);
}

HAL_StatusTypeDef MotorDriver_Init(TIM_HandleTypeDef *pwm_tim)
{
  HAL_StatusTypeDef status;

  if (pwm_tim == NULL)
  {
    return HAL_ERROR;
  }

  motor_pwm_tim = pwm_tim;
  MotorDriver_StopAll();

  for (uint32_t i = 0U; i < (uint32_t)MOTOR_DRIVER_MOTOR_COUNT; ++i)
  {
    status = HAL_TIM_PWM_Start(motor_pwm_tim, motor_channels[i].pwm_channel);
    if (status != HAL_OK)
    {
      motor_pwm_tim = NULL;
      MotorDriver_SetStandby(0U);
      return status;
    }
  }

  MotorDriver_SetStandby(1U);
  return HAL_OK;
}

void MotorDriver_SetStandby(uint8_t enabled)
{
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin,
                    (enabled != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void MotorDriver_SetMode(MotorDriver_MotorId motor, MotorDriver_Mode mode)
{
  const MotorDriver_Channel *channel;

  if (!MotorDriver_IsValidMotor(motor))
  {
    return;
  }

  channel = &motor_channels[motor];

  switch (mode)
  {
    case MOTOR_DRIVER_FORWARD:
      MotorDriver_WritePins(channel, GPIO_PIN_SET, GPIO_PIN_RESET);
      break;

    case MOTOR_DRIVER_REVERSE:
      MotorDriver_WritePins(channel, GPIO_PIN_RESET, GPIO_PIN_SET);
      break;

    case MOTOR_DRIVER_BRAKE:
      MotorDriver_WritePins(channel, GPIO_PIN_SET, GPIO_PIN_SET);
      break;

    case MOTOR_DRIVER_COAST:
    default:
      MotorDriver_WritePins(channel, GPIO_PIN_RESET, GPIO_PIN_RESET);
      break;
  }
}

void MotorDriver_SetDuty(MotorDriver_MotorId motor, uint8_t duty_percent)
{
  if (!MotorDriver_IsValidMotor(motor))
  {
    return;
  }

  MotorDriver_WriteCompare(&motor_channels[motor], duty_percent);
}

void MotorDriver_SetSpeed(MotorDriver_MotorId motor, int8_t speed_percent)
{
  uint8_t duty_percent;

  if (!MotorDriver_IsValidMotor(motor))
  {
    return;
  }

  if (speed_percent > 100)
  {
    speed_percent = 100;
  }
  else if (speed_percent < -100)
  {
    speed_percent = -100;
  }

  if (speed_percent == 0)
  {
    MotorDriver_Stop(motor);
    return;
  }

  if (speed_percent > 0)
  {
    duty_percent = (uint8_t)speed_percent;
    MotorDriver_SetMode(motor, MOTOR_DRIVER_FORWARD);
  }
  else
  {
    duty_percent = (uint8_t)(-speed_percent);
    MotorDriver_SetMode(motor, MOTOR_DRIVER_REVERSE);
  }

  MotorDriver_SetDuty(motor, duty_percent);
}

void MotorDriver_SetPwmPulse(MotorDriver_MotorId motor, int16_t pwm_pulse)
{
  int32_t signed_pulse;
  uint32_t pulse;

  if (!MotorDriver_IsValidMotor(motor))
  {
    return;
  }

  if (pwm_pulse == 0)
  {
    MotorDriver_Stop(motor);
    return;
  }

  signed_pulse = (int32_t)pwm_pulse;
  if (signed_pulse > 0)
  {
    MotorDriver_SetMode(motor, MOTOR_DRIVER_FORWARD);
    pulse = (uint32_t)signed_pulse;
  }
  else
  {
    MotorDriver_SetMode(motor, MOTOR_DRIVER_REVERSE);
    pulse = (uint32_t)(-signed_pulse);
  }

  MotorDriver_WriteComparePulse(&motor_channels[motor], pulse);
}

void MotorDriver_Stop(MotorDriver_MotorId motor)
{
  if (!MotorDriver_IsValidMotor(motor))
  {
    return;
  }

  MotorDriver_SetDuty(motor, 0U);
  MotorDriver_SetMode(motor, MOTOR_DRIVER_COAST);
}

void MotorDriver_Brake(MotorDriver_MotorId motor)
{
  if (!MotorDriver_IsValidMotor(motor))
  {
    return;
  }

  MotorDriver_SetDuty(motor, 100U);
  MotorDriver_SetMode(motor, MOTOR_DRIVER_BRAKE);
}

void MotorDriver_StopAll(void)
{
  for (uint32_t i = 0U; i < (uint32_t)MOTOR_DRIVER_MOTOR_COUNT; ++i)
  {
    MotorDriver_Stop((MotorDriver_MotorId)i);
  }
}


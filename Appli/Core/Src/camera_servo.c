#include "camera_servo.h"
#include <stddef.h>

#define CAMERA_SERVO_TIM_CHANNEL       TIM_CHANNEL_1
#define CAMERA_SERVO_MIN_PULSE_US      600U
#define CAMERA_SERVO_CENTER_PULSE_US   1500U
#define CAMERA_SERVO_MAX_PULSE_US      2400U
#define CAMERA_SERVO_PWM_PERIOD_US     20000U
#define CAMERA_SERVO_TASK_PERIOD_MS    10U
#define CAMERA_SERVO_STEP_DEG_10MS     1U

static TIM_HandleTypeDef *camera_servo_tim = NULL;
static uint8_t camera_servo_angle_deg = CAMERA_SERVO_CENTER_ANGLE_DEG;
static uint8_t camera_servo_target_angle_deg = CAMERA_SERVO_CENTER_ANGLE_DEG;
static uint32_t camera_servo_last_task_tick = 0U;

static uint16_t CameraServo_ClampPulseUs(uint16_t pulse_us)
{
  if (pulse_us < CAMERA_SERVO_MIN_PULSE_US)
  {
    return CAMERA_SERVO_MIN_PULSE_US;
  }

  if (pulse_us > CAMERA_SERVO_MAX_PULSE_US)
  {
    return CAMERA_SERVO_MAX_PULSE_US;
  }

  return pulse_us;
}

static uint32_t CameraServo_PulseUsToCompare(uint16_t pulse_us)
{
  uint32_t period_counts = __HAL_TIM_GET_AUTORELOAD(camera_servo_tim) + 1U;
  uint32_t compare = ((uint32_t)pulse_us * period_counts +
                      (CAMERA_SERVO_PWM_PERIOD_US / 2U)) /
                     CAMERA_SERVO_PWM_PERIOD_US;

  if (compare > __HAL_TIM_GET_AUTORELOAD(camera_servo_tim))
  {
    compare = __HAL_TIM_GET_AUTORELOAD(camera_servo_tim);
  }

  return compare;
}

HAL_StatusTypeDef CameraServo_Init(TIM_HandleTypeDef *pwm_tim)
{
  if (pwm_tim == NULL)
  {
    return HAL_ERROR;
  }

  camera_servo_tim = pwm_tim;
  CameraServo_SetAngle(CAMERA_SERVO_CENTER_ANGLE_DEG);
  camera_servo_target_angle_deg = CAMERA_SERVO_CENTER_ANGLE_DEG;
  camera_servo_last_task_tick = HAL_GetTick();

  return HAL_TIM_PWM_Start(camera_servo_tim, CAMERA_SERVO_TIM_CHANNEL);
}

void CameraServo_Task10ms(void)
{
  uint32_t now = HAL_GetTick();

  if ((now - camera_servo_last_task_tick) < CAMERA_SERVO_TASK_PERIOD_MS)
  {
    return;
  }
  camera_servo_last_task_tick += CAMERA_SERVO_TASK_PERIOD_MS;

  if (camera_servo_angle_deg < camera_servo_target_angle_deg)
  {
    uint8_t next_angle = (uint8_t)(camera_servo_angle_deg + CAMERA_SERVO_STEP_DEG_10MS);
    if (next_angle > camera_servo_target_angle_deg)
    {
      next_angle = camera_servo_target_angle_deg;
    }
    CameraServo_SetAngle(next_angle);
  }
  else if (camera_servo_angle_deg > camera_servo_target_angle_deg)
  {
    uint8_t next_angle;
    if ((camera_servo_angle_deg - camera_servo_target_angle_deg) <= CAMERA_SERVO_STEP_DEG_10MS)
    {
      next_angle = camera_servo_target_angle_deg;
    }
    else
    {
      next_angle = (uint8_t)(camera_servo_angle_deg - CAMERA_SERVO_STEP_DEG_10MS);
    }
    CameraServo_SetAngle(next_angle);
  }
}

void CameraServo_SetPulseUs(uint16_t pulse_us)
{
  if (camera_servo_tim == NULL)
  {
    return;
  }

  pulse_us = CameraServo_ClampPulseUs(pulse_us);
  __HAL_TIM_SET_COMPARE(camera_servo_tim,
                        CAMERA_SERVO_TIM_CHANNEL,
                        CameraServo_PulseUsToCompare(pulse_us));
}

void CameraServo_SetAngle(uint8_t angle_deg)
{
  uint32_t pulse_us;

  if (angle_deg > CAMERA_SERVO_RIGHT_ANGLE_DEG)
  {
    angle_deg = CAMERA_SERVO_RIGHT_ANGLE_DEG;
  }

  pulse_us = CAMERA_SERVO_MIN_PULSE_US +
             (((uint32_t)(CAMERA_SERVO_MAX_PULSE_US - CAMERA_SERVO_MIN_PULSE_US) *
               angle_deg) +
              (CAMERA_SERVO_RIGHT_ANGLE_DEG / 2U)) /
               CAMERA_SERVO_RIGHT_ANGLE_DEG;

  CameraServo_SetPulseUs((uint16_t)pulse_us);
  camera_servo_angle_deg = angle_deg;
}

void CameraServo_SetTargetAngle(uint8_t angle_deg)
{
  if (angle_deg > CAMERA_SERVO_RIGHT_ANGLE_DEG)
  {
    angle_deg = CAMERA_SERVO_RIGHT_ANGLE_DEG;
  }

  camera_servo_target_angle_deg = angle_deg;
}

void CameraServo_Center(void)
{
  CameraServo_SetTargetAngle(CAMERA_SERVO_CENTER_ANGLE_DEG);
}

void CameraServo_LookLeft(void)
{
  CameraServo_SetTargetAngle(CAMERA_SERVO_LEFT_ANGLE_DEG);
}

void CameraServo_LookRight(void)
{
  CameraServo_SetTargetAngle(CAMERA_SERVO_RIGHT_ANGLE_DEG);
}

void CameraServo_CompensateCarLeftTurn(void)
{
  CameraServo_LookRight();
}

void CameraServo_CompensateCarRightTurn(void)
{
  CameraServo_LookLeft();
}

uint8_t CameraServo_GetAngle(void)
{
  return camera_servo_angle_deg;
}

uint8_t CameraServo_GetTargetAngle(void)
{
  return camera_servo_target_angle_deg;
}

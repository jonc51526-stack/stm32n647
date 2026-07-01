#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef enum
{
  CAR_WHEEL_LF = 0,
  CAR_WHEEL_RF,
  CAR_WHEEL_LR,
  CAR_WHEEL_RR,
  CAR_WHEEL_COUNT
} CarWheel_Id;

typedef enum
{
  CAR_STOP_FREE = 0,
  CAR_STOP_BRAKE = 1
} CarStop_Mode;

HAL_StatusTypeDef CarControl_Init(TIM_HandleTypeDef *pwm_tim);
void CarControl_10msTask(void);
void CarControl_SetWheelSpeed(int16_t lf, int16_t rf, int16_t lr, int16_t rr);
void CarControl_SetOpenPwm(int16_t lf, int16_t rf, int16_t lr, int16_t rr);
void CarControl_Stop(CarStop_Mode mode);
void CarControl_ClearPid(void);
void CarControl_SetPid(float kp, float ki, float kd);
void CarControl_TurnAngle(float angle_deg);
uint8_t CarControl_TurnIsDone(void);
void CarControl_ForwardYawHold(int16_t base_pwm);
void CarControl_YawHoldDisable(void);
float CarControl_GetWheelSpeed(CarWheel_Id wheel);
int16_t CarControl_GetWheelPwm(CarWheel_Id wheel);

#ifdef __cplusplus
}
#endif

#endif

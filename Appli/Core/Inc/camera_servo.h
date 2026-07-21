#ifndef CAMERA_SERVO_H
#define CAMERA_SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define CAMERA_SERVO_LEFT_ANGLE_DEG    0U
#define CAMERA_SERVO_CENTER_ANGLE_DEG  85U
#define CAMERA_SERVO_RIGHT_ANGLE_DEG   170U

HAL_StatusTypeDef CameraServo_Init(TIM_HandleTypeDef *pwm_tim);
void CameraServo_Task10ms(void);
void CameraServo_SetAngle(uint8_t angle_deg);
void CameraServo_SetTargetAngle(uint8_t angle_deg);
void CameraServo_SetPulseUs(uint16_t pulse_us);
void CameraServo_Center(void);
void CameraServo_LookLeft(void);
void CameraServo_LookRight(void);
void CameraServo_CompensateCarLeftTurn(void);
void CameraServo_CompensateCarRightTurn(void);
uint8_t CameraServo_GetAngle(void);
uint8_t CameraServo_GetTargetAngle(void);

#ifdef __cplusplus
}
#endif

#endif

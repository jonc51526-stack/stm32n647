#include "car_action.h"
#include "car_control.h"
#include "camera_servo.h"
#include "debug_uart.h"
#include "mpu9250.h"
#include "usart.h"

void CarAction_StartStraight(void)
{
  DebugUart_SendString(&huart1, "[CAR] start straight\r\n");
  CameraServo_Center();
  CarControl_ForwardYawHold(CAR_STRAIGHT_BASE_PWM);
}

void CarAction_Stop(void)
{
  DebugUart_SendString(&huart1, "[CAR] stop\r\n");
  CarControl_Stop(CAR_STOP_BRAKE);
}

void CarAction_TurnLeft90(void)
{
  if (MPU9250_IsReady() == 0U)
  {
    CarAction_Stop();
    DebugUart_SendString(&huart1, "[CAR] left 90 skipped, MPU not ready\r\n");
    return;
  }

  DebugUart_SendString(&huart1, "[CAR] turn left 90\r\n");
  CarControl_TurnAngle(90.0f);
}

void CarAction_TurnRight90(void)
{
  if (MPU9250_IsReady() == 0U)
  {
    CarAction_Stop();
    DebugUart_SendString(&huart1, "[CAR] right 90 skipped, MPU not ready\r\n");
    return;
  }

  DebugUart_SendString(&huart1, "[CAR] turn right 90\r\n");
  CarControl_TurnAngle(-90.0f);
}

void CarAction_ServoLookLeft(void)
{
  DebugUart_SendString(&huart1, "[SERVO] look left\r\n");
  CameraServo_LookLeft();
}

void CarAction_ServoLookRight(void)
{
  DebugUart_SendString(&huart1, "[SERVO] look right\r\n");
  CameraServo_LookRight();
}

void CarAction_ServoCenter(void)
{
  DebugUart_SendString(&huart1, "[SERVO] center\r\n");
  CameraServo_Center();
}

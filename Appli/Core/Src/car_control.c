#include "car_control.h"
#include "camera_servo.h"
#include "encoder.h"
#include "motor_driver.h"
#include "mpu9250.h"
#include "pid.h"

#define CAR_TASK_PERIOD_MS       10U
#define CAR_PWM_DEADBAND         1600
#define CAR_PWM_MAX              12000
#define CAR_PID_KP_DEFAULT       0.5f
#define CAR_PID_KI_DEFAULT       0.3f
#define CAR_PID_KD_DEFAULT       0.002f

#define ANGLE_KP_TURN            11.0f
#define ANGLE_KI_TURN            0.0f
#define ANGLE_KD_TURN            0.8f
#define ANGLE_TURN_DIR_SIGN      (-1)
#define ANGLE_TURN_MAX_PWM       5500
#define ANGLE_TURN_MIN_PWM       3500
#define ANGLE_INTEGRAL_LIMIT     80.0f
#define ANGLE_STOP_BAND_DEG      0.55f
#define ANGLE_BRAKE_TIME_MS      80U

#define ANGLE_KP_HOLD            0.8f
#define ANGLE_KI_HOLD            0.0f
#define ANGLE_KD_HOLD            0.3f
#define ANGLE_HOLD_CORR_LIMIT    500.0f

#define CAMERA_TRACK_GAIN        -1.0f

typedef enum
{
  CAR_MODE_STOP = 0,
  CAR_MODE_OPEN_PWM,
  CAR_MODE_SPEED_PID,
  CAR_MODE_TURN_ANGLE,
  CAR_MODE_YAW_HOLD_PWM
} CarMode;

static PID_Position_t wheel_pid[CAR_WHEEL_COUNT];
static int16_t target_speed_mm_s[CAR_WHEEL_COUNT];
static int16_t target_open_pwm[CAR_WHEEL_COUNT];
static int16_t output_pwm[CAR_WHEEL_COUNT];
static float measured_speed_mm_s[CAR_WHEEL_COUNT];
static CarMode car_mode = CAR_MODE_STOP;
static uint32_t last_task_tick;

static float yaw_target_deg;
static float yaw_integral;
static float yaw_prev_error;
static uint8_t angle_done;
static uint32_t brake_start_tick;
static uint8_t brake_active;
static int8_t turn_dir;
static int16_t yaw_hold_base_pwm;

static const MotorDriver_MotorId wheel_to_motor[CAR_WHEEL_COUNT] =
{
  MOTOR_DRIVER_MOTOR_C,
  MOTOR_DRIVER_MOTOR_B,
  MOTOR_DRIVER_MOTOR_D,
  MOTOR_DRIVER_MOTOR_A
};

static const int8_t wheel_direction[CAR_WHEEL_COUNT] =
{
  -1,
  -1,
  1,
  1
};

static float Car_Abs(float value)
{
  return (value >= 0.0f) ? value : -value;
}

static float Car_ClampFloat(float value, float min_value, float max_value)
{
  if (value > max_value)
  {
    return max_value;
  }

  if (value < min_value)
  {
    return min_value;
  }

  return value;
}

static int16_t Car_ClampPwm(int32_t pwm)
{
  if (pwm > CAR_PWM_MAX)
  {
    return CAR_PWM_MAX;
  }

  if (pwm < -CAR_PWM_MAX)
  {
    return -CAR_PWM_MAX;
  }

  return (int16_t)pwm;
}

static float Car_Normalize180(float angle)
{
  while (angle > 180.0f)
  {
    angle -= 360.0f;
  }

  while (angle < -180.0f)
  {
    angle += 360.0f;
  }

  return angle;
}

static void Car_UpdateCameraServoByYaw(float yaw_deg)
{
  float servo_angle = (float)CAMERA_SERVO_CENTER_ANGLE_DEG +
                      yaw_deg * CAMERA_TRACK_GAIN;

  servo_angle = Car_ClampFloat(servo_angle,
                               (float)CAMERA_SERVO_LEFT_ANGLE_DEG,
                               (float)CAMERA_SERVO_RIGHT_ANGLE_DEG);
  CameraServo_SetAngle((uint8_t)(servo_angle + 0.5f));
}

static int16_t Car_ApplyDeadband(int16_t pwm)
{
  int32_t out;

  if (pwm > 0)
  {
    out = (int32_t)pwm + CAR_PWM_DEADBAND;
  }
  else if (pwm < 0)
  {
    out = (int32_t)pwm - CAR_PWM_DEADBAND;
  }
  else
  {
    out = 0;
  }

  return Car_ClampPwm(out);
}

static void Car_WriteWheelPwm(CarWheel_Id wheel, int16_t pwm)
{
  int16_t pwm_with_deadband;

  if ((uint32_t)wheel >= (uint32_t)CAR_WHEEL_COUNT)
  {
    return;
  }

  output_pwm[wheel] = pwm;
  pwm = (int16_t)(pwm * wheel_direction[wheel]);
  pwm_with_deadband = Car_ApplyDeadband(pwm);
  MotorDriver_SetPwmPulse(wheel_to_motor[wheel], pwm_with_deadband);
}

static void Car_WriteLeftRightPwm(int16_t left_pwm, int16_t right_pwm)
{
  Car_WriteWheelPwm(CAR_WHEEL_LF, left_pwm);
  Car_WriteWheelPwm(CAR_WHEEL_LR, left_pwm);
  Car_WriteWheelPwm(CAR_WHEEL_RF, right_pwm);
  Car_WriteWheelPwm(CAR_WHEEL_RR, right_pwm);
}

static void Car_BrakeAllInternal(void)
{
  for (uint32_t i = 0U; i < (uint32_t)CAR_WHEEL_COUNT; ++i)
  {
    output_pwm[i] = 0;
    MotorDriver_Brake(wheel_to_motor[i]);
  }
}

static void Car_RunSpeedPid(void)
{
  for (uint32_t i = 0U; i < (uint32_t)CAR_WHEEL_COUNT; ++i)
  {
    float pwm = PID_Position_Calc(&wheel_pid[i],
                                  (float)target_speed_mm_s[i],
                                  measured_speed_mm_s[i]);
    Car_WriteWheelPwm((CarWheel_Id)i, (int16_t)pwm);
  }
}

static void Car_RunOpenPwm(void)
{
  for (uint32_t i = 0U; i < (uint32_t)CAR_WHEEL_COUNT; ++i)
  {
    Car_WriteWheelPwm((CarWheel_Id)i, target_open_pwm[i]);
  }
}

static void Car_RunTurnAngle(void)
{
  float yaw;
  float gyro_z;
  float yaw_error;
  float abs_err;
  float effort;
  int16_t turn_pwm;

  if (MPU9250_IsReady() == 0U)
  {
    CarControl_Stop(CAR_STOP_FREE);
    angle_done = 1U;
    return;
  }

  if (brake_active != 0U)
  {
    if ((HAL_GetTick() - brake_start_tick) >= ANGLE_BRAKE_TIME_MS)
    {
      CarControl_Stop(CAR_STOP_FREE);
      angle_done = 1U;
      MPU9250_EnableYaw(0U);
    }
    return;
  }

  yaw = MPU9250_GetYawDeg();
  Car_UpdateCameraServoByYaw(yaw);
  gyro_z = MPU9250_GetGyroZDps();
  yaw_error = Car_Normalize180(yaw_target_deg - yaw);
  abs_err = Car_Abs(yaw_error);

  if (abs_err <= ANGLE_STOP_BAND_DEG)
  {
    Car_BrakeAllInternal();
    brake_active = 1U;
    brake_start_tick = HAL_GetTick();
    return;
  }

  yaw_integral += yaw_error * 0.01f;
  yaw_integral = Car_ClampFloat(yaw_integral, -ANGLE_INTEGRAL_LIMIT, ANGLE_INTEGRAL_LIMIT);

  effort = ANGLE_KP_TURN * abs_err +
           ANGLE_KI_TURN * Car_Abs(yaw_integral) -
           ANGLE_KD_TURN * Car_Abs(gyro_z);
  effort = Car_ClampFloat(effort, (float)ANGLE_TURN_MIN_PWM, (float)ANGLE_TURN_MAX_PWM);

  turn_pwm = (int16_t)((float)turn_dir * effort * (float)ANGLE_TURN_DIR_SIGN);
  Car_WriteLeftRightPwm(turn_pwm, (int16_t)(-turn_pwm));
}

static void Car_RunYawHoldPwm(void)
{
  float yaw_error;
  float derivative;
  float correction;
  int16_t left_pwm;
  int16_t right_pwm;

  if (MPU9250_IsReady() == 0U)
  {
    Car_WriteLeftRightPwm(yaw_hold_base_pwm, yaw_hold_base_pwm);
    return;
  }

  yaw_error = Car_Normalize180(yaw_target_deg - MPU9250_GetYawDeg());
  yaw_integral += yaw_error * 0.01f;
  yaw_integral = Car_ClampFloat(yaw_integral, -100.0f, 100.0f);
  derivative = (yaw_error - yaw_prev_error) / 0.01f;
  yaw_prev_error = yaw_error;

  correction = ANGLE_KP_HOLD * yaw_error + ANGLE_KI_HOLD * yaw_integral + ANGLE_KD_HOLD * derivative;
  correction = Car_ClampFloat(correction, -ANGLE_HOLD_CORR_LIMIT, ANGLE_HOLD_CORR_LIMIT);

  left_pwm = Car_ClampPwm((int32_t)yaw_hold_base_pwm + (int32_t)correction);
  right_pwm = Car_ClampPwm((int32_t)yaw_hold_base_pwm - (int32_t)correction);
  Car_WriteLeftRightPwm(left_pwm, right_pwm);
}

HAL_StatusTypeDef CarControl_Init(TIM_HandleTypeDef *pwm_tim)
{
  if (MotorDriver_Init(pwm_tim) != HAL_OK)
  {
    return HAL_ERROR;
  }

  Encoder_Init();

  for (uint32_t i = 0U; i < (uint32_t)CAR_WHEEL_COUNT; ++i)
  {
    PID_Position_Init(&wheel_pid[i],
                      CAR_PID_KP_DEFAULT,
                      CAR_PID_KI_DEFAULT,
                      CAR_PID_KD_DEFAULT,
                      -(float)CAR_PWM_MAX,
                      (float)CAR_PWM_MAX);
    PID_Position_SetIntegralLimit(&wheel_pid[i], -500.0f, 500.0f);
    PID_Position_SetIntegralSeparation(&wheel_pid[i], 20.0f);
    target_speed_mm_s[i] = 0;
    target_open_pwm[i] = 0;
    output_pwm[i] = 0;
    measured_speed_mm_s[i] = 0.0f;
  }

  last_task_tick = HAL_GetTick();
  CarControl_Stop(CAR_STOP_FREE);
  return HAL_OK;
}

void CarControl_10msTask(void)
{
  uint32_t now = HAL_GetTick();

  if ((now - last_task_tick) < CAR_TASK_PERIOD_MS)
  {
    return;
  }
  last_task_tick += CAR_TASK_PERIOD_MS;

  MPU9250_Task10ms();
  Encoder_Update10ms();

  for (uint32_t i = 0U; i < (uint32_t)CAR_WHEEL_COUNT; ++i)
  {
    measured_speed_mm_s[i] = Encoder_GetSpeedMmS((Encoder_Id)i);
  }

  switch (car_mode)
  {
    case CAR_MODE_OPEN_PWM:
      Car_RunOpenPwm();
      break;

    case CAR_MODE_SPEED_PID:
      Car_RunSpeedPid();
      break;

    case CAR_MODE_TURN_ANGLE:
      Car_RunTurnAngle();
      break;

    case CAR_MODE_YAW_HOLD_PWM:
      Car_RunYawHoldPwm();
      break;

    case CAR_MODE_STOP:
    default:
      break;
  }
}

void CarControl_SetWheelSpeed(int16_t lf, int16_t rf, int16_t lr, int16_t rr)
{
  target_speed_mm_s[CAR_WHEEL_LF] = lf;
  target_speed_mm_s[CAR_WHEEL_RF] = rf;
  target_speed_mm_s[CAR_WHEEL_LR] = lr;
  target_speed_mm_s[CAR_WHEEL_RR] = rr;
  CarControl_ClearPid();
  car_mode = CAR_MODE_SPEED_PID;
}

void CarControl_SetOpenPwm(int16_t lf, int16_t rf, int16_t lr, int16_t rr)
{
  target_open_pwm[CAR_WHEEL_LF] = Car_ClampPwm(lf);
  target_open_pwm[CAR_WHEEL_RF] = Car_ClampPwm(rf);
  target_open_pwm[CAR_WHEEL_LR] = Car_ClampPwm(lr);
  target_open_pwm[CAR_WHEEL_RR] = Car_ClampPwm(rr);
  car_mode = CAR_MODE_OPEN_PWM;
}

void CarControl_Stop(CarStop_Mode mode)
{
  car_mode = CAR_MODE_STOP;
  brake_active = 0U;

  for (uint32_t i = 0U; i < (uint32_t)CAR_WHEEL_COUNT; ++i)
  {
    target_speed_mm_s[i] = 0;
    target_open_pwm[i] = 0;
    output_pwm[i] = 0;
    PID_Position_Clear(&wheel_pid[i]);

    if (mode == CAR_STOP_BRAKE)
    {
      MotorDriver_Brake(wheel_to_motor[i]);
    }
    else
    {
      MotorDriver_Stop(wheel_to_motor[i]);
    }
  }
}

void CarControl_ClearPid(void)
{
  for (uint32_t i = 0U; i < (uint32_t)CAR_WHEEL_COUNT; ++i)
  {
    PID_Position_Clear(&wheel_pid[i]);
  }
}

void CarControl_SetPid(float kp, float ki, float kd)
{
  for (uint32_t i = 0U; i < (uint32_t)CAR_WHEEL_COUNT; ++i)
  {
    PID_Position_SetTunings(&wheel_pid[i], kp, ki, kd);
  }
}

void CarControl_TurnAngle(float angle_deg)
{
  if (MPU9250_IsReady() == 0U)
  {
    angle_done = 1U;
    return;
  }

  CarControl_ClearPid();
  MPU9250_EnableYaw(1U);
  MPU9250_ResetYaw();
  yaw_target_deg = Car_Normalize180(angle_deg);
  yaw_integral = 0.0f;
  yaw_prev_error = 0.0f;
  turn_dir = (yaw_target_deg >= 0.0f) ? 1 : -1;
  angle_done = 0U;
  brake_active = 0U;
  car_mode = CAR_MODE_TURN_ANGLE;
}

uint8_t CarControl_TurnIsDone(void)
{
  return angle_done;
}

void CarControl_ForwardYawHold(int16_t base_pwm)
{
  if (MPU9250_IsReady() != 0U)
  {
    MPU9250_EnableYaw(1U);
    MPU9250_ResetYaw();
  }

  yaw_target_deg = 0.0f;
  yaw_integral = 0.0f;
  yaw_prev_error = 0.0f;
  yaw_hold_base_pwm = Car_ClampPwm(base_pwm);
  car_mode = CAR_MODE_YAW_HOLD_PWM;
}

void CarControl_YawHoldDisable(void)
{
  MPU9250_EnableYaw(0U);
  CarControl_Stop(CAR_STOP_FREE);
}

float CarControl_GetWheelSpeed(CarWheel_Id wheel)
{
  if ((uint32_t)wheel >= (uint32_t)CAR_WHEEL_COUNT)
  {
    return 0.0f;
  }

  return measured_speed_mm_s[wheel];
}

int16_t CarControl_GetWheelPwm(CarWheel_Id wheel)
{
  if ((uint32_t)wheel >= (uint32_t)CAR_WHEEL_COUNT)
  {
    return 0;
  }

  return output_pwm[wheel];
}



#include "pid.h"

static float PID_Clamp(float value, float min_value, float max_value)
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

static float PID_Abs(float value)
{
  return (value >= 0.0f) ? value : -value;
}

void PID_Position_Init(PID_Position_t *pid,
                       float kp,
                       float ki,
                       float kd,
                       float output_min,
                       float output_max)
{
  if (pid == 0)
  {
    return;
  }

  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->integral = 0.0f;
  pid->prev_error = 0.0f;
  pid->prev_derivative = 0.0f;
  pid->output_min = output_min;
  pid->output_max = output_max;
  pid->integral_min = -500.0f;
  pid->integral_max = 500.0f;
  pid->integral_sep_threshold = 20.0f;
  pid->deriv_filter_alpha = 0.3f;
}

void PID_Position_Clear(PID_Position_t *pid)
{
  if (pid == 0)
  {
    return;
  }

  pid->integral = 0.0f;
  pid->prev_error = 0.0f;
  pid->prev_derivative = 0.0f;
}

void PID_Position_SetTunings(PID_Position_t *pid, float kp, float ki, float kd)
{
  if (pid == 0)
  {
    return;
  }

  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
}

void PID_Position_SetOutputLimit(PID_Position_t *pid, float output_min, float output_max)
{
  if (pid == 0)
  {
    return;
  }

  pid->output_min = output_min;
  pid->output_max = output_max;
}

void PID_Position_SetIntegralLimit(PID_Position_t *pid, float integral_min, float integral_max)
{
  if (pid == 0)
  {
    return;
  }

  pid->integral_min = integral_min;
  pid->integral_max = integral_max;
}

void PID_Position_SetIntegralSeparation(PID_Position_t *pid, float threshold)
{
  if (pid == 0)
  {
    return;
  }

  pid->integral_sep_threshold = threshold;
}

void PID_Position_SetDerivativeFilter(PID_Position_t *pid, float alpha)
{
  if (pid == 0)
  {
    return;
  }

  pid->deriv_filter_alpha = PID_Clamp(alpha, 0.0f, 1.0f);
}

float PID_Position_Calc(PID_Position_t *pid, float setpoint, float measured)
{
  float error;
  float raw_derivative;
  float derivative;
  float output;

  if (pid == 0)
  {
    return 0.0f;
  }

  error = setpoint - measured;

  if (PID_Abs(error) < pid->integral_sep_threshold)
  {
    pid->integral += error;
    pid->integral = PID_Clamp(pid->integral, pid->integral_min, pid->integral_max);
  }

  raw_derivative = error - pid->prev_error;
  derivative = pid->deriv_filter_alpha * raw_derivative +
               (1.0f - pid->deriv_filter_alpha) * pid->prev_derivative;

  output = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
  output = PID_Clamp(output, pid->output_min, pid->output_max);

  pid->prev_error = error;
  pid->prev_derivative = derivative;

  return output;
}

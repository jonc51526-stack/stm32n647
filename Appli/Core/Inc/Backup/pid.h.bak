#ifndef PID_H
#define PID_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  float kp;
  float ki;
  float kd;
  float integral;
  float prev_error;
  float prev_derivative;
  float output_min;
  float output_max;
  float integral_min;
  float integral_max;
  float integral_sep_threshold;
  float deriv_filter_alpha;
} PID_Position_t;

void PID_Position_Init(PID_Position_t *pid,
                       float kp,
                       float ki,
                       float kd,
                       float output_min,
                       float output_max);
void PID_Position_Clear(PID_Position_t *pid);
void PID_Position_SetTunings(PID_Position_t *pid, float kp, float ki, float kd);
void PID_Position_SetOutputLimit(PID_Position_t *pid, float output_min, float output_max);
void PID_Position_SetIntegralLimit(PID_Position_t *pid, float integral_min, float integral_max);
void PID_Position_SetIntegralSeparation(PID_Position_t *pid, float threshold);
void PID_Position_SetDerivativeFilter(PID_Position_t *pid, float alpha);
float PID_Position_Calc(PID_Position_t *pid, float setpoint, float measured);

#ifdef __cplusplus
}
#endif

#endif

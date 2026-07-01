#include "pid.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>

/* 位置式速度环 PID 的通用限幅/滤波参数。
 * Kp/Ki/Kd 会按电机和工况单独配置，其余保护参数保持一致。
 */
#define PID_POSITION_COMMON_LIMITS \
    .output_max = 1000.0f, \
    .output_min = -1000.0f, \
    .integral_max = 150.0f, \
    .integral_min = -150.0f, \
    .integral_sep_threshold = 0.3f, \
    .deriv_filter_alpha = 0.3f

/* 前进、后退、差速前进使用的速度环 PID。
 * 电机编号约定来自 encoder_motor_porting.c：0=LF, 1=RF, 2=LR, 3=RR。
 */
const PID_PositionConfig_t PID_POSITION_DEFAULT_CONFIG[PID_POSITION_MOTOR_COUNT] = {
    [0] = {.Kp = 2500.0f, .Ki = 80.0f, .Kd = 0.0f, PID_POSITION_COMMON_LIMITS},
    [1] = {.Kp = 2500.0f, .Ki = 80.0f, .Kd = 0.0f, PID_POSITION_COMMON_LIMITS},
    [2] = {.Kp = 2500.0f, .Ki = 80.0f, .Kd = 0.0f, PID_POSITION_COMMON_LIMITS},
    [3] = {.Kp = 2500.0f, .Ki = 80.0f, .Kd = 0.0f, PID_POSITION_COMMON_LIMITS},
};

/* 原地转向使用的速度环 PID。
 * 这组参数与前进/后退解耦，后续转向单独调好后只需要更新这里。
 */
const PID_PositionConfig_t PID_POSITION_TURN_CONFIG[PID_POSITION_MOTOR_COUNT] = {
    [0] = {.Kp = 5600.0f, .Ki = 75.0f, .Kd = 0.0f, PID_POSITION_COMMON_LIMITS},
    [1] = {.Kp = 7200.0f, .Ki = 75.0f, .Kd = 0.0f, PID_POSITION_COMMON_LIMITS},
    [2] = {.Kp = 8500.0f, .Ki = 75.0f, .Kd = 0.0f, PID_POSITION_COMMON_LIMITS},
    [3] = {.Kp = 6500.0f, .Ki = 90.0f, .Kd = 0.0f, PID_POSITION_COMMON_LIMITS},
};

/**
 * @brief 初始化位置式PID控制器
 * @param pid 位置式PID对象指针
 * @retval 无
 */
void pid_utils_position_init(PID_Position_t *pid)
{
    pid_utils_position_init_with_config(pid, pid_utils_position_get_default_config(0U));
}

/**
 * @brief 获取指定电机的前进/后退速度环PID配置
 * @param motor_id 电机ID，范围0-3
 * @retval 指定电机的前进/后退速度环PID配置指针
 * @note motor_id越界时返回0号电机配置
 */
const PID_PositionConfig_t *pid_utils_position_get_default_config(uint8_t motor_id)
{
    /* 非法编号回退到 0 号电机配置，避免空指针或越界访问。 */
    if (motor_id >= PID_POSITION_MOTOR_COUNT) {
        motor_id = 0U;
    }

    return &PID_POSITION_DEFAULT_CONFIG[motor_id];
}

/**
 * @brief 获取指定电机的原地转向速度环PID配置
 * @param motor_id 电机ID，范围0-3
 * @retval 指定电机的原地转向速度环PID配置指针
 * @note motor_id越界时返回0号电机配置
 */
const PID_PositionConfig_t *pid_utils_position_get_turn_config(uint8_t motor_id)
{
    /* 非法编号回退到 0 号电机配置，避免空指针或越界访问。 */
    if (motor_id >= PID_POSITION_MOTOR_COUNT) {
        motor_id = 0U;
    }

    return &PID_POSITION_TURN_CONFIG[motor_id];
}

/**
 * @brief 使用指定配置初始化位置式PID控制器
 * @param pid 位置式PID对象指针
 * @param config 位置式PID配置指针，NULL时使用默认配置
 * @retval 无
 */
void pid_utils_position_init_with_config(PID_Position_t *pid, const PID_PositionConfig_t *config)
{
    if (pid == NULL) {
        return;
    }

    pid_utils_position_apply_config(pid, config);
    pid_utils_position_reset(pid);

    // printf("PID init ok\n");
}

/**
 * @brief 初始化增量式PID控制器
 * @param pid 增量式PID对象指针
 * @param Kp 比例系数
 * @param Ki 积分系数
 * @param Kd 微分系数
 * @param delta_max 单次增量上限
 * @param delta_min 单次增量下限
 * @param integral_sep_threshold 积分分离阈值
 * @param dead_zone 死区阈值
 * @retval 无
 */
void pid_utils_increment_init(PID_Increment_t *pid,
                        float Kp, float Ki, float Kd,
                        float delta_max, float delta_min,
                        float integral_sep_threshold, float dead_zone)
{
    if (pid == NULL) {
        return;
    }

    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;

    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
    pid->error[2] = 0.0f;

    pid->delta_max = delta_max;
    pid->delta_min = delta_min;
    pid->integral_sep_threshold = integral_sep_threshold;
    pid->dead_zone = dead_zone;
}

/**
 * @brief 计算位置式PID输出
 * @param pid 位置式PID对象指针
 * @param setpoint 目标值
 * @param measured 测量值
 * @retval PID控制输出
 * @note 包含积分分离和微分滤波
 */
float pid_utils_position_calculate(PID_Position_t *pid, float setpoint, float measured)
{
    if (pid == NULL) {
        return 0.0f;
    }

    float error = setpoint - measured;

    /* ---- P 比例项 ---- */
    float P = pid->Kp * error;

    /* ---- I 积分项（积分分离） ---- */
    if (fabsf(error) < pid->integral_sep_threshold) {
        pid->integral += error;
    }
    if (pid->integral > pid->integral_max)
        pid->integral = pid->integral_max;
    if (pid->integral < pid->integral_min)
        pid->integral = pid->integral_min;

    float I = pid->Ki * pid->integral;

    /* ---- D 微分项（一阶低通滤波） ---- */
    float raw_deriv = error - pid->prev_error;
    float filtered_deriv = pid->deriv_filter_alpha * raw_deriv
                         + (1.0f - pid->deriv_filter_alpha) * pid->prev_deriv;
    float D = pid->Kd * filtered_deriv;
    pid->prev_deriv = filtered_deriv;

    /* ---- 总输出 + 限幅 ---- */
    float output = P + I + D;
    if (output > pid->output_max) output = pid->output_max;
    if (output < pid->output_min) output = pid->output_min;

    pid->prev_error = error;

    return output;
}


/**
 * @brief 计算增量式PID输出
 * @param pid 增量式PID对象指针
 * @param setpoint 目标值
 * @param measured 测量值
 * @retval PID增量输出
 * @note 包含积分分离、死区处理和增量限幅
 */
float pid_utils_increment_calculate(PID_Increment_t *pid, float setpoint, float measured)
{
    if (pid == NULL) {
        return 0.0f;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->error[0] = setpoint - measured;

    /* 死区处理：误差极小时不输出 */
    if (fabsf(pid->error[0]) < pid->dead_zone) {
        return 0.0f;
    }

    /* 比例增量 + 微分增量（始终计算） */
    float delta_u = pid->Kp * (pid->error[0] - pid->error[1])
                  + pid->Kd * (pid->error[0] - 2.0f * pid->error[1]
                              + pid->error[2]);

    /* 积分分离：误差较小时才加入积分增量 */
    if (fabsf(pid->error[0]) < pid->integral_sep_threshold) {
        delta_u += pid->Ki * pid->error[0];
    }

    /* 增量限幅：防止单次变化过大 */
    if (delta_u > pid->delta_max) delta_u = pid->delta_max;
    if (delta_u < pid->delta_min) delta_u = pid->delta_min;

    return delta_u;
}

/**
 * @brief 设置位置式PID参数
 * @param pid 位置式PID对象指针
 * @param Kp 比例系数
 * @param Ki 积分系数
 * @param Kd 微分系数
 * @retval 无
 */
void pid_utils_position_set(PID_Position_t *pid, float Kp, float Ki, float Kd)
{
    if (pid != NULL) {
        pid->Kp = Kp;
        pid->Ki = Ki;
        pid->Kd = Kd;
    }
}

/**
 * @brief 应用位置式PID完整配置
 * @param pid 位置式PID对象指针
 * @param config 位置式PID配置指针，NULL时使用默认配置
 * @retval 无
 * @note 只更新PID参数和限幅参数，不清除积分和历史误差
 */
void pid_utils_position_apply_config(PID_Position_t *pid, const PID_PositionConfig_t *config)
{
    if (pid == NULL) {
        return;
    }

    if (config == NULL) {
        config = pid_utils_position_get_default_config(0U);
    }

    pid->Kp = config->Kp;
    pid->Ki = config->Ki;
    pid->Kd = config->Kd;

    pid->output_max = config->output_max;
    pid->output_min = config->output_min;
    pid->integral_max = config->integral_max;
    pid->integral_min = config->integral_min;
    pid->integral_sep_threshold = config->integral_sep_threshold;
    pid->deriv_filter_alpha = config->deriv_filter_alpha;

    if (pid->integral > pid->integral_max) {
        pid->integral = pid->integral_max;
    }
    if (pid->integral < pid->integral_min) {
        pid->integral = pid->integral_min;
    }
}

/**
 * @brief 重置位置式PID控制器状态
 * @param pid 位置式PID对象指针
 * @retval 无
 * @note 清除积分、历史误差和微分滤波状态
 */
void pid_utils_position_reset(PID_Position_t *pid)
{
    if (pid == NULL) {
        return;
    }

    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_deriv = 0.0f;
}

/**
 * @brief 重置增量式PID控制器状态
 * @param pid 增量式PID对象指针
 * @retval 无
 * @note 清除最近三次历史误差
 */
void pid_utils_increment_reset(PID_Increment_t *pid)
{
    if (pid == NULL) {
        return;
    }

    pid->error[0] = 0.0f;
    pid->error[1] = 0.0f;
    pid->error[2] = 0.0f;
}

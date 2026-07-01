#ifndef ENCODER_MOTOR_PERIPHERALS_H
#define ENCODER_MOTOR_PERIPHERALS_H

#include "pid.h"
#include "filtering.h"

#include <stdint.h>

#define ENCODER_MOTOR_COUNT 4

typedef struct {
    int16_t delta_count;    // 编码器计数增量，考虑了计数器溢出

    float current_omega;    // 当前角速度 (rad/s)
    float target_omega;     // 目标角速度 (rad/s)
    float current_speed;    // 当前速度 (m/s)
    float target_speed;     // 目标速度 (m/s)
    float current_pwm;      // 当前PWM输出值

    PID_Position_t speed_pid;           // 速度PID
    first_order_filter_t speed_filter;  // 速度滤波器
} EncoderMotor_t;

/**
 * @brief 初始化编码电机
 * @param motor 编码电机结构体指针
 * @retval 无
 */
void encoder_motor_peripherals_init(EncoderMotor_t *motor);

/**
 * @brief 按电机ID初始化编码电机
 * @param motor 编码电机结构体指针
 * @param motor_id 电机ID，范围0-3
 * @retval 无
 * @note 按电机编号加载对应的前进/后退PID参数
 */
void encoder_motor_peripherals_init_with_motor_id(EncoderMotor_t *motor, uint8_t motor_id);

/**
 * @brief 使用指定速度环PID配置初始化编码电机
 * @param motor 编码电机结构体指针
 * @param pid_config 速度环PID配置指针，NULL时使用默认配置
 * @retval 无
 */
void encoder_motor_peripherals_init_with_pid_config(EncoderMotor_t *motor, const PID_PositionConfig_t *pid_config);

/**
 * @brief 设置编码电机目标速度
 * @param motor 编码电机结构体指针
 * @param target_speed 目标线速度
 * @retval 无
 */
void encoder_motor_peripherals_set_target_speed(EncoderMotor_t *motor, float target_speed);

/**
 * @brief 设置编码电机目标轮胎角速度
 * @param motor 编码电机结构体指针
 * @param target_omega 目标轮胎角速度，单位rad/s
 * @retval 无
 */
void encoder_motor_peripherals_set_target_omega(EncoderMotor_t *motor, float target_omega);

/**
 * @brief 更新编码电机增量计数
 * @param motor 编码电机结构体指针
 * @param delta_count 当前控制周期的编码器增量计数
 * @retval 无
 */
void encoder_motor_peripherals_update_delta_count(EncoderMotor_t *motor, int16_t delta_count);

/**
 * @brief 更新编码电机PWM计算结果
 * @param motor 编码电机结构体指针
 * @retval 当前PWM值
 */
float encoder_motor_peripherals_update_pwm(EncoderMotor_t *motor);

#endif

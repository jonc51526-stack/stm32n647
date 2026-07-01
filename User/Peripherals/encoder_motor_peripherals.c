#include "encoder_motor_peripherals.h"
#include <stddef.h>
#define PI 3.14159265358979323846f
#define ENCODER_MOTOR_GEAR_RATIO 90.0f
#define ENCODER_MOTOR_RESOLUTION 11.0f
#define ENCODER_MOTOR_MULTIPLIER 2.0f
#define ENCODER_MOTOR_CPR (ENCODER_MOTOR_RESOLUTION * ENCODER_MOTOR_MULTIPLIER * ENCODER_MOTOR_GEAR_RATIO)
#define ENCODER_MOTOR_TIRE_RADIUS_M 0.083f
#define ENCODER_MOTOR_DT_S 0.01f

/**
 * @brief 初始化编码电机
 * @param motor 编码电机结构体指针
 * @retval 无
 */
void encoder_motor_peripherals_init(EncoderMotor_t *motor)
{
    /* 保留旧入口的默认行为；底盘四电机初始化应优先使用带 motor_id 的接口。 */
    encoder_motor_peripherals_init_with_pid_config(
        motor,
        pid_utils_position_get_default_config(0U)
    );
}

/**
 * @brief 按电机ID初始化编码电机
 * @param motor 编码电机结构体指针
 * @param motor_id 电机ID，范围0-3
 * @retval 无
 * @note 按电机编号加载对应的前进/后退PID参数
 */
void encoder_motor_peripherals_init_with_motor_id(EncoderMotor_t *motor, uint8_t motor_id)
{
    /* 按电机编号加载对应的前进/后退 PID 参数。 */
    encoder_motor_peripherals_init_with_pid_config(
        motor,
        pid_utils_position_get_default_config(motor_id)
    );
}

/**
 * @brief 使用指定速度环PID配置初始化编码电机
 * @param motor 编码电机结构体指针
 * @param pid_config 速度环PID配置指针，NULL时使用默认配置
 * @retval 无
 */
void encoder_motor_peripherals_init_with_pid_config(EncoderMotor_t *motor, const PID_PositionConfig_t *pid_config)
{
    if (motor == NULL) {
        return;
    }

    motor->delta_count = 0;

    motor->current_omega = 0.0f;
    motor->target_omega = 0.0f;
    motor->current_speed = 0.0f;
    motor->target_speed = 0.0f;
    motor->current_pwm = 0.0f;

    pid_utils_position_init_with_config(&motor->speed_pid, pid_config);
    filtering_utils_first_order_init(&motor->speed_filter);
}
    
/**
 * @brief 设置编码电机目标速度
 * @param motor 编码电机结构体指针
 * @param target_speed 目标线速度
 * @retval 无
 */
void encoder_motor_peripherals_set_target_speed(EncoderMotor_t *motor, float target_speed)
{
    if (motor == NULL) {
        return;
    }

    motor->target_speed = target_speed;
    motor->target_omega = target_speed / ENCODER_MOTOR_TIRE_RADIUS_M;
}

/**
 * @brief 设置编码电机目标轮胎角速度
 * @param motor 编码电机结构体指针
 * @param target_omega 目标轮胎角速度，单位rad/s
 * @retval 无
 */
void encoder_motor_peripherals_set_target_omega(EncoderMotor_t *motor, float target_omega)
{
    if (motor == NULL) {
        return;
    }

    motor->target_omega = target_omega;
    motor->target_speed = target_omega * ENCODER_MOTOR_TIRE_RADIUS_M;
}

/**
 * @brief 更新编码电机增量计数
 * @param motor 编码电机结构体指针
 * @param delta_count 当前控制周期的编码器增量计数
 * @retval 无
 */
void encoder_motor_peripherals_update_delta_count(EncoderMotor_t *motor, int16_t delta_count)
{
    if (motor == NULL) {
        return;
    }

    motor->delta_count = delta_count;
    motor->current_omega = filtering_utils_first_order_apply(
        &motor->speed_filter,
        (float)motor->delta_count
    ) * (2.0f * PI / ENCODER_MOTOR_CPR / ENCODER_MOTOR_DT_S);
    motor->current_speed = motor->current_omega * ENCODER_MOTOR_TIRE_RADIUS_M;
}

/**
 * @brief 更新编码电机PWM计算结果
 * @param motor 编码电机结构体指针
 * @retval 当前PWM值
 */
float encoder_motor_peripherals_update_pwm(EncoderMotor_t *motor)
{
    if (motor == NULL) {
        return 0.0f;
    }

    motor->current_pwm = pid_utils_position_calculate(
        &motor->speed_pid,
        motor->target_speed,
        motor->current_speed
    );

    return motor->current_pwm;
}

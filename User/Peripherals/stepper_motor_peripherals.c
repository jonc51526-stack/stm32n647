#include "stepper_motor_peripherals.h"

#include <stddef.h>

/**
 * @brief 将步进电机目标位置限制在机械允许范围内
 * @param position 输入目标位置
 * @retval 限幅后的目标位置
 */
static int32_t stepper_motor_peripherals_clamp_position(int32_t position)
{
    if (position < STEPPER_MOTOR_POSITION_MIN) {
        return STEPPER_MOTOR_POSITION_MIN;
    }

    if (position > STEPPER_MOTOR_POSITION_MAX) {
        return STEPPER_MOTOR_POSITION_MAX;
    }

    return position;
}

/**************步进电机状态管理**************/
/**
 * @brief 初始化步进电机软件状态
 * @param motor 步进电机状态结构体指针
 * @retval 无
 */
void stepper_motor_peripherals_init(StepperMotor_t *motor)
{
    if (motor == NULL) {
        return;
    }

    motor->current_steps = 0;
    motor->target_steps = 0;
}

/**
 * @brief 获取步进电机当前绝对位置
 * @param motor 步进电机状态结构体指针
 * @retval 当前绝对位置，motor为空时返回0
 */
int32_t stepper_motor_peripherals_get_current(const StepperMotor_t *motor)
{
    if (motor == NULL) {
        return 0;
    }

    return motor->current_steps;
}

/**
 * @brief 设置步进电机目标绝对位置
 * @param motor 步进电机状态结构体指针
 * @param target_steps 上位机下发的目标绝对位置
 * @retval 限幅后的目标绝对位置，motor为空时返回0
 */
int32_t stepper_motor_peripherals_set_target(StepperMotor_t *motor, int32_t target_steps)
{
    if (motor == NULL) {
        return 0;
    }

    motor->target_steps = stepper_motor_peripherals_clamp_position(target_steps);
    return motor->target_steps;
}

/**
 * @brief 计算到达目标位置还需要输出的电机相对步数
 * @param motor 步进电机状态结构体指针
 * @retval 已按机械极性修正后的相对步数，motor为空时返回0
 */
int32_t stepper_motor_peripherals_get_pending_steps(const StepperMotor_t *motor)
{
    if (motor == NULL) {
        return 0;
    }

    return (motor->target_steps - motor->current_steps) *
           STEPPER_MOTOR_POSITION_TO_PULSE_SIGN;
}

/**
 * @brief 将当前绝对位置更新为目标绝对位置
 * @param motor 步进电机状态结构体指针
 * @retval 无
 */
void stepper_motor_peripherals_commit_target(StepperMotor_t *motor)
{
    if (motor == NULL) {
        return;
    }

    motor->current_steps = motor->target_steps;
}

/**************步进电机相对步数解析**************/
/**
 * @brief 获取相对步数的绝对值
 * @param steps 带方向的相对步数
 * @retval 相对步数的绝对值
 */
uint32_t stepper_motor_peripherals_abs_steps(int32_t steps)
{
    if (steps < 0) {
        return (uint32_t)(-(steps + 1)) + 1U;
    }

    return (uint32_t)steps;
}

/**
 * @brief 根据相对步数获取电机方向
 * @param steps 带方向的相对步数
 * @retval 1表示正方向，-1表示反方向，0表示不需要运动
 */
int8_t stepper_motor_peripherals_get_direction(int32_t steps)
{
    if (steps > 0) {
        return 1;
    }

    if (steps < 0) {
        return -1;
    }

    return 0;
}

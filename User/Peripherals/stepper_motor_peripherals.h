#ifndef STEPPER_MOTOR_PERIPHERALS_H
#define STEPPER_MOTOR_PERIPHERALS_H

#include <stdint.h>

/**************步进电机相关参数**************/
// 步进电机细分模式，MS7 默认不细分
typedef enum {
    MS0 = 16,   // 16细分
    MS2 = 4,    // 4细分
    MS3 = 2,    // 2细分
    MS4 = 8,    // 8细分
    MS5 = 32,   // 32细分
    MS7 = 1     // 不细分
} MS;

// 步进电机本体参数定义
#define STEPPER_MOTOR_FULL_STEPS_PER_REV 200U   // 步进电机不细分每转的步数
#define STEPPER_MOTOR_MS MS7           // 细分模式选择
#define STEPPER_MOTOR_STEPS_PER_REV (STEPPER_MOTOR_FULL_STEPS_PER_REV * STEPPER_MOTOR_MS)   // 每转的实际步数，根据细分模式计算
#define STEPPER_MOTOR_POSITION_MIN 0
#define STEPPER_MOTOR_POSITION_MAX 665
/*
 * 实测结果：逻辑位置从 0 增加到 665 时，需要沿原相对控制的负方向输出脉冲。
 * 如果后续机械安装方向改变，把这个符号改为 +1。
 */
#define STEPPER_MOTOR_POSITION_TO_PULSE_SIGN (-1)

/**************步进电机Peripherals层数据结构**************/
typedef struct {
    int32_t current_steps;  // 当前累计位置
    int32_t target_steps;   // 目标累计位置
} StepperMotor_t;

/**************步进电机Peripherals层接口**************/
// 初始化步进电机状态
void stepper_motor_peripherals_init(StepperMotor_t *motor);

// 获取当前累计位置
int32_t stepper_motor_peripherals_get_current(const StepperMotor_t *motor);

// 设置目标绝对位置，返回限幅后的目标值
int32_t stepper_motor_peripherals_set_target(StepperMotor_t *motor, int32_t target_steps);

// 获取从当前位置到目标位置需要输出的相对步数，已按电机实际极性修正
int32_t stepper_motor_peripherals_get_pending_steps(const StepperMotor_t *motor);

// 将当前位置提交到目标位置
void stepper_motor_peripherals_commit_target(StepperMotor_t *motor);

// 获取相对步数的绝对值，用于计算需要输出的脉冲数量
uint32_t stepper_motor_peripherals_abs_steps(int32_t steps);

// 根据相对步数获取方向，返回 1 表示正转，-1 表示反转，0 表示不运动
int8_t stepper_motor_peripherals_get_direction(int32_t steps);

#endif /* STEPPER_MOTOR_PERIPHERALS_H */

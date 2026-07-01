#ifndef STEPPER_MOTOR_PORTING_H
#define STEPPER_MOTOR_PORTING_H

#include <stdint.h>

/**************步进电机Porting层接口**************/
// 步进电机初始化
void stepper_motor_porting_init(void);

// 设置步进电机方向，direction > 0 正转，direction < 0 反转
void stepper_motor_porting_set_direction(int8_t direction);

// 使能步进电机驱动器，线圈保持通电
void stepper_motor_porting_enable(void);

// 关闭步进电机驱动器，释放电机
void stepper_motor_porting_disable(void);

// 开始输出 STEP 脉冲
void stepper_motor_porting_start_pulse(void);

// 停止输出 STEP 脉冲，不关闭驱动器使能
void stepper_motor_porting_stop_pulse(void);

// 根据步数计算延时时间，单位 ms
uint32_t stepper_motor_porting_steps_to_delay_ms(uint32_t steps);

#endif /* STEPPER_MOTOR_PORTING_H */

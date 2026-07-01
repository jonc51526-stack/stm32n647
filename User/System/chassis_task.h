#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include <stdint.h>

/**
 * @brief 底盘速度闭环控制任务
 * @param argument FreeRTOS任务参数，当前未使用
 * @retval 无
 */
void chassis_task_entry(void *argument);

/**
 * @brief 底盘速度环PID参数设置任务
 * @param argument FreeRTOS任务参数，当前未使用
 * @retval 无
 */
void chassis_set_pid_task_entry(void *argument);

/**
 * @brief 底盘目标角速度设置任务
 * @param argument FreeRTOS任务参数，当前未使用
 * @retval 无
 */
void chassis_set_speed_task_entry(void *argument);

/**
 * @brief 设置PID调参数据流输出开关
 * @param enabled 0关闭，非0开启
 * @retval 无
 */
void chassis_tune_set_stream_enabled(uint8_t enabled);

/**
 * @brief 获取PID调参数据流输出状态
 * @retval 0关闭，1开启
 */
uint8_t chassis_tune_get_stream_enabled(void);

/**
 * @brief 重置PID调参采样序号
 * @retval 无
 */
void chassis_tune_reset_stream_sequence(void);

#endif /* CHASSIS_TASK_H */

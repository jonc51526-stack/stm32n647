#ifndef PID_H
#define PID_H

#include <stdint.h>

#define PID_POSITION_MOTOR_COUNT 4U  // 底盘编码电机数量



typedef struct {
    float Kp, Ki, Kd;

    float integral;         // 积分累加
    float prev_error;       // 上一次误差
    float prev_deriv;       // 上一次微分值（用于滤波）

    float output_max;       // 输出上限
    float output_min;       // 输出下限
    float integral_max;     // 积分限幅上限
    float integral_min;     // 积分限幅下限

    float integral_sep_threshold; // 积分分离阈值
    float deriv_filter_alpha;     // 微分滤波系数 (0~1)
} PID_Position_t;       // 位置式PID结构体

typedef struct {
    float Kp, Ki, Kd;

    float output_max;       // 输出上限
    float output_min;       // 输出下限
    float integral_max;     // 积分限幅上限
    float integral_min;     // 积分限幅下限

    float integral_sep_threshold; // 积分分离阈值
    float deriv_filter_alpha;     // 微分滤波系数 (0~1)
} PID_PositionConfig_t; // 位置式PID配置结构体

/**
 * @brief 前进、后退、差速前进使用的四电机速度环PID配置
 * @note 数组下标对应电机ID：0=LF，1=RF，2=LR，3=RR
 */
extern const PID_PositionConfig_t PID_POSITION_DEFAULT_CONFIG[PID_POSITION_MOTOR_COUNT];

/**
 * @brief 原地转向使用的四电机速度环PID配置
 * @note 数组下标对应电机ID：0=LF，1=RF，2=LR，3=RR
 */
extern const PID_PositionConfig_t PID_POSITION_TURN_CONFIG[PID_POSITION_MOTOR_COUNT];


typedef struct {
    float Kp, Ki, Kd;

    float error[3];             // 最近三次误差值，error[0]为当前误差，error[1]为上一次误差，error[2]为上上次误差

    float delta_max;            // 单次增量上限
    float delta_min;            // 单次增量下限
    float integral_sep_threshold; // 积分分离阈值
    float dead_zone;            // 死区阈值
} PID_Increment_t;     // 增量式PID结构体


/**
 * @brief 初始化位置式PID控制器
 * @param pid 位置式PID对象指针
 * @retval 无
 */
void pid_utils_position_init(PID_Position_t *pid);

/**
 * @brief 获取指定电机的前进/后退速度环PID配置
 * @param motor_id 电机ID，范围0-3
 * @retval 指定电机的前进/后退速度环PID配置指针
 * @note motor_id越界时返回0号电机配置
 */
const PID_PositionConfig_t *pid_utils_position_get_default_config(uint8_t motor_id);

/**
 * @brief 获取指定电机的原地转向速度环PID配置
 * @param motor_id 电机ID，范围0-3
 * @retval 指定电机的原地转向速度环PID配置指针
 * @note motor_id越界时返回0号电机配置
 */
const PID_PositionConfig_t *pid_utils_position_get_turn_config(uint8_t motor_id);

/**
 * @brief 使用指定配置初始化位置式PID控制器
 * @param pid 位置式PID对象指针
 * @param config 位置式PID配置指针，NULL时使用默认配置
 * @retval 无
 */
void pid_utils_position_init_with_config(PID_Position_t *pid, const PID_PositionConfig_t *config);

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
                        float integral_sep_threshold, float dead_zone);



/**
 * @brief 计算位置式PID输出
 * @param pid 位置式PID对象指针
 * @param setpoint 目标值
 * @param measured 测量值
 * @retval PID控制输出
 * @note 包含积分分离和微分滤波
 */
float pid_utils_position_calculate(PID_Position_t *pid, float setpoint, float measured);

/**
 * @brief 计算增量式PID输出
 * @param pid 增量式PID对象指针
 * @param setpoint 目标值
 * @param measured 测量值
 * @retval PID增量输出
 * @note 包含积分分离、死区处理和增量限幅
 */
float pid_utils_increment_calculate(PID_Increment_t *pid, float setpoint, float measured);

/**
 * @brief 设置位置式PID参数
 * @param pid 位置式PID对象指针
 * @param Kp 比例系数
 * @param Ki 积分系数
 * @param Kd 微分系数
 * @retval 无
 */
void pid_utils_position_set(PID_Position_t *pid, float Kp, float Ki, float Kd);

/**
 * @brief 应用位置式PID完整配置
 * @param pid 位置式PID对象指针
 * @param config 位置式PID配置指针，NULL时使用默认配置
 * @retval 无
 * @note 只更新PID参数和限幅参数，不清除积分和历史误差
 */
void pid_utils_position_apply_config(PID_Position_t *pid, const PID_PositionConfig_t *config);

/**
 * @brief 重置位置式PID控制器状态
 * @param pid 位置式PID对象指针
 * @retval 无
 * @note 清除积分、历史误差和微分滤波状态
 */
void pid_utils_position_reset(PID_Position_t *pid);

/**
 * @brief 重置增量式PID控制器状态
 * @param pid 增量式PID对象指针
 * @retval 无
 * @note 清除最近三次历史误差
 */
void pid_utils_increment_reset(PID_Increment_t *pid);




#endif


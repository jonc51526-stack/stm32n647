#include "chassis_task.h"

#include "encoder_motor_peripherals.h"
#include "encoder_motor_porting.h"
#include "log.h"
#include "packet_protocol.h"
#include "pid.h"
#include "uart_porting.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>

// 是否输出PID调参数据流
#ifndef CHASSIS_TASK_ENABLE_LEGACY_MOTOR_STATE_PACKET
#define CHASSIS_TASK_ENABLE_LEGACY_MOTOR_STATE_PACKET 1
#endif

#define CHASSIS_TARGET_SIGN_EPS 1e-3f           // 目标速度符号判断阈值，避免低速噪声引起的频繁PID清零
#define CHASSIS_MOTOR_CMD_TIMEOUT_MS 2000U       // 底盘电机命令超时时间，单位ms，超过这个时间未收到新命令则认为目标速度为0

extern osMessageQueueId_t ChassisMotor_QueueHandle;
extern osMessageQueueId_t Set_PID_QueueHandle;
extern osSemaphoreId_t Chassis_Ctrl_SemaphoreHandle;

static EncoderMotor_t chassis_motors[ENCODER_MOTOR_COUNT];
static volatile uint8_t tune_stream_enabled = 0U;           // PID调参数据流输出开关
static uint32_t tune_stream_seq = 0U;       // PID调参数据流输出序号
static volatile uint8_t chassis_motor_cmd_timeout_armed = 0U;       // 底盘电机命令超时
static volatile uint8_t chassis_motor_cmd_timeout_latched = 0U;     // 底盘电机命令超时
static volatile uint32_t chassis_last_motor_cmd_ms = 0U;        // 上一次收到底盘电机命令的时间

/**
 * @brief PID模式
 * @note DRIVE用于直行/差速前进，TURN用于原地转向
 */
typedef enum {
    CHASSIS_PID_PROFILE_DRIVE = 0,
    CHASSIS_PID_PROFILE_TURN,
} ChassisPidProfile_t;

static ChassisPidProfile_t chassis_active_pid_profile = CHASSIS_PID_PROFILE_DRIVE;

/**
 * @brief 获取当前RTOS时间，单位ms
 * @retval 当前系统运行时间
 */
static uint32_t chassis_task_now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/**
 * @brief 将轮胎角速度缩放为整数，减少printf输出长度
 * @param omega 轮胎角速度，单位rad/s
 * @retval omega * 1000 后的整数值
 */
static int32_t chassis_task_scaled_omega(float omega)
{
    return (int32_t)(omega * 1000.0f);
}

/**
 * @brief 将PWM浮点值限制并转换为int16_t
 * @param pwm PID计算得到的PWM输出
 * @retval 限幅后的PWM整数值
 */
static int16_t chassis_task_scaled_pwm(float pwm)
{
    if (pwm > 32767.0f) {
        return 32767;
    }
    if (pwm < -32768.0f) {
        return -32768;
    }
    return (int16_t)pwm;
}

/**
 * @brief 设置指定电机速度环PID参数
 * @param motor_id 电机ID，范围0-3
 * @param Kp 比例系数
 * @param Ki 积分系数
 * @param Kd 微分系数
 * @retval 无
 */
static void chassis_task_set_motor_pid(uint8_t motor_id, float Kp, float Ki, float Kd)
{
    if (motor_id < ENCODER_MOTOR_COUNT) {
        pid_utils_position_set(&chassis_motors[motor_id].speed_pid, Kp, Ki, Kd);
    }
}

/**
 * @brief 判断两个目标速度是否同号
 * @param a 第一个目标速度
 * @param b 第二个目标速度
 * @retval 1同号，0非同号
 * @note 用于识别原地转向的轮组符号关系
 */
static uint8_t chassis_task_same_sign(float a, float b)
{
    return ((a > 0.0f) && (b > 0.0f)) || ((a < 0.0f) && (b < 0.0f));
}

/**
 * @brief 判断两个目标速度是否异号
 * @param a 第一个目标速度
 * @param b 第二个目标速度
 * @retval 1异号，0非异号
 * @note 用于识别原地转向的轮组符号关系
 */
static uint8_t chassis_task_opposite_sign(float a, float b)
{
    return ((a > 0.0f) && (b < 0.0f)) || ((a < 0.0f) && (b > 0.0f));
}

/**
 * @brief 判断目标速度是否为有效运动目标
 * @param target_omega 目标轮胎角速度
 * @retval 1非零运动目标，0停止目标
 */
static uint8_t chassis_task_is_nonzero_target(float target_omega)
{
    return (fabsf(target_omega) > CHASSIS_TARGET_SIGN_EPS) ? 1U : 0U;
}

/**
 * @brief 判断目标速度是否发生正负号翻转
 * @param old_target 原目标轮胎角速度
 * @param new_target 新目标轮胎角速度
 * @retval 1发生正负翻转，0未翻转
 * @note 经过零速的小变化不算翻转，避免低速噪声频繁清PID
 */
static uint8_t chassis_task_is_target_sign_reversed(float old_target, float new_target)
{
    return ((old_target > CHASSIS_TARGET_SIGN_EPS) && (new_target < -CHASSIS_TARGET_SIGN_EPS)) ||
           ((old_target < -CHASSIS_TARGET_SIGN_EPS) && (new_target > CHASSIS_TARGET_SIGN_EPS));
}

/**
 * @brief 判断两个目标速度幅值是否接近
 * @param a 第一个目标速度
 * @param b 第二个目标速度
 * @retval 1幅值接近，0幅值不接近
 * @note 原地转向时要求轮速幅值接近，避免把差速前进误判为转向
 */
static uint8_t chassis_task_close_abs(float a, float b)
{
    const float tolerance_ratio = 0.2f;
    float abs_a = fabsf(a);
    float abs_b = fabsf(b);
    float max_abs = (abs_a > abs_b) ? abs_a : abs_b;

    if (max_abs < 1e-3f) {
        return 1U;
    }

    return (fabsf(abs_a - abs_b) <= (max_abs * tolerance_ratio)) ? 1U : 0U;
}

/**
 * @brief 判断当前目标速度是否为原地转向工况
 * @param target_omega 四个电机的目标轮胎角速度数组
 * @retval 1原地转向，0非原地转向
 * @note 判定条件为左侧同向、右侧同向、左右反向且四轮幅值接近
 */
static uint8_t chassis_task_is_turn_target(const float target_omega[ENCODER_MOTOR_COUNT])
{
    if (!chassis_task_is_nonzero_target(target_omega[0]) &&
        !chassis_task_is_nonzero_target(target_omega[1]) &&
        !chassis_task_is_nonzero_target(target_omega[2]) &&
        !chassis_task_is_nonzero_target(target_omega[3])) {
        return 0U;
    }

    return (chassis_task_same_sign(target_omega[0], target_omega[2]) &&
            chassis_task_same_sign(target_omega[1], target_omega[3]) &&
            chassis_task_opposite_sign(target_omega[0], target_omega[1]) &&
            chassis_task_close_abs(target_omega[0], target_omega[1]) &&
            chassis_task_close_abs(target_omega[0], target_omega[2]) &&
            chassis_task_close_abs(target_omega[0], target_omega[3])) ? 1U : 0U;
}

/**
 * @brief 判断一组底盘目标速度是否包含运动指令
 * @param target_omega 四个电机目标轮胎角速度
 * @retval 1包含非零目标，0全为停止目标
 */
static uint8_t chassis_task_has_motion_target(const float target_omega[ENCODER_MOTOR_COUNT])
{
    for (uint8_t i = 0; i < ENCODER_MOTOR_COUNT; i++) {
        if (chassis_task_is_nonzero_target(target_omega[i])) {
            return 1U;
        }
    }

    return 0U;
}

/**
 * @brief 设置单个电机目标角速度，并在停止或正负换向时清除PID历史状态
 * @param motor_id 电机ID，范围0-3
 * @param target_omega 新目标轮胎角速度
 * @retval 无
 */
static void chassis_task_set_motor_target_omega(uint8_t motor_id, float target_omega)
{
    if (motor_id >= ENCODER_MOTOR_COUNT) {
        return;
    }

    if (!chassis_task_is_nonzero_target(target_omega) ||
        chassis_task_is_target_sign_reversed(chassis_motors[motor_id].target_omega, target_omega)) {
        pid_utils_position_reset(&chassis_motors[motor_id].speed_pid);
    }

    encoder_motor_peripherals_set_target_omega(&chassis_motors[motor_id], target_omega);
}

/**
 * @brief 停止所有底盘电机目标并清除PID历史状态
 * @retval 无
 */
static void chassis_task_stop_all_motors(void)
{
    for (uint8_t i = 0; i < ENCODER_MOTOR_COUNT; i++) {
        chassis_task_set_motor_target_omega(i, 0.0f);
        chassis_motors[i].current_pwm = 0.0f;
    }
}

/**
 * @brief 切换底盘速度环PID工况配置
 * @param profile 目标PID工况
 * @retval 无
 * @note 只在非调参流模式下调用，避免覆盖上位机手动下发的测试PID
 */
static void chassis_task_apply_pid_profile(ChassisPidProfile_t profile)
{
    const PID_PositionConfig_t *configs;

    if (profile == chassis_active_pid_profile) {
        return;
    }

    configs = (profile == CHASSIS_PID_PROFILE_TURN) ?
        PID_POSITION_TURN_CONFIG :
        PID_POSITION_DEFAULT_CONFIG;

    for (uint8_t i = 0; i < ENCODER_MOTOR_COUNT; i++) {
        pid_utils_position_apply_config(&chassis_motors[i].speed_pid, &configs[i]);
        pid_utils_position_reset(&chassis_motors[i].speed_pid);
    }

    chassis_active_pid_profile = profile;
}

/**
 * @brief 打印PID调参采样数据
 * @note 输出格式为一行四电机数据：PT,seq,ms,sp,fb,u,cnt...
 */
static void chassis_task_print_tune_sample(void)
{
    if (tune_stream_enabled == 0U) {
        return;
    }

    uart_porting_printf("PT,%lu,%lu,%ld,%ld,%d,%d,%ld,%ld,%d,%d,%ld,%ld,%d,%d,%ld,%ld,%d,%d\r\n",
           (unsigned long)tune_stream_seq++,
           (unsigned long)chassis_task_now_ms(),
           (long)chassis_task_scaled_omega(chassis_motors[0].target_omega),
           (long)chassis_task_scaled_omega(chassis_motors[0].current_omega),
           chassis_task_scaled_pwm(chassis_motors[0].current_pwm),
           chassis_motors[0].delta_count,
           (long)chassis_task_scaled_omega(chassis_motors[1].target_omega),
           (long)chassis_task_scaled_omega(chassis_motors[1].current_omega),
           chassis_task_scaled_pwm(chassis_motors[1].current_pwm),
           chassis_motors[1].delta_count,
           (long)chassis_task_scaled_omega(chassis_motors[2].target_omega),
           (long)chassis_task_scaled_omega(chassis_motors[2].current_omega),
           chassis_task_scaled_pwm(chassis_motors[2].current_pwm),
           chassis_motors[2].delta_count,
           (long)chassis_task_scaled_omega(chassis_motors[3].target_omega),
           (long)chassis_task_scaled_omega(chassis_motors[3].current_omega),
           chassis_task_scaled_pwm(chassis_motors[3].current_pwm),
           chassis_motors[3].delta_count);
}

#if CHASSIS_TASK_ENABLE_LEGACY_MOTOR_STATE_PACKET
/**
 * @brief 通过 USART1 向上位机发送电机速度状态包。
 * @retval 无
 * @note uart_porting_write() 使用 USART1；PID 调参 printf 遥测使用 USART2。
 */
static void chassis_task_send_legacy_motor_state_packet(void)
{
    float motor_state[ENCODER_MOTOR_COUNT] = {
        chassis_motors[0].current_omega,
        chassis_motors[1].current_omega,
        chassis_motors[2].current_omega,
        chassis_motors[3].current_omega,
    };
    uint8_t payload[ENCODER_MOTOR_COUNT * sizeof(float)];
    uint16_t payload_len = 0U;
    uint8_t frame[PACKET_PROTOCOL_MAX_CONTENT_LEN];
    uint16_t frame_len = 0U;
    PacketBuildResult result;

    result = packet_protocol_pack_float_array_le(
        motor_state,
        ENCODER_MOTOR_COUNT,
        payload,
        sizeof(payload),
        &payload_len);
    if (result != PACKET_BUILD_OK) {
        return;
    }

    result = packet_protocol_build_frame(
        PACKET_TX_TYPE_MOTOR_STATE,
        payload,
        payload_len,
        frame,
        sizeof(frame),
        &frame_len);
    if (result == PACKET_BUILD_OK) {
        uart_porting_write(frame, frame_len);
    }
}
#endif

/**
 * @brief 设置PID调参数据流输出开关
 * @param enabled 0关闭，非0开启
 * @retval 无
 */
void chassis_tune_set_stream_enabled(uint8_t enabled)
{
    tune_stream_enabled = (enabled != 0U) ? 1U : 0U;
    if (tune_stream_enabled != 0U) {
        tune_stream_seq = 0U;
    }

    uart_porting_printf("EV,%lu,%s\r\n",
           (unsigned long)chassis_task_now_ms(),
           (tune_stream_enabled != 0U) ? "STREAM_ON" : "STREAM_OFF");
}

/**
 * @brief 获取PID调参数据流输出状态
 * @retval 0关闭，1开启
 */
uint8_t chassis_tune_get_stream_enabled(void)
{
    return tune_stream_enabled;
}

/**
 * @brief 重置PID调参采样序号
 * @retval 无
 */
void chassis_tune_reset_stream_sequence(void)
{
    tune_stream_seq = 0U;
}

/**
 * @brief 底盘速度闭环控制任务
 * @param argument FreeRTOS任务参数，当前未使用
 * @retval 无
 */
void chassis_task_entry(void *argument)
{
    (void)argument;

    encoder_motor_porting_init();
    for (uint8_t i = 0; i < ENCODER_MOTOR_COUNT; i++) {
        encoder_motor_peripherals_init_with_motor_id(&chassis_motors[i], i);
    }

    for (;;) {
        if (xSemaphoreTake(Chassis_Ctrl_SemaphoreHandle, portMAX_DELAY) == pdTRUE) {
            uint32_t now_ms = chassis_task_now_ms();

            if ((chassis_motor_cmd_timeout_armed != 0U) &&
                ((uint32_t)(now_ms - chassis_last_motor_cmd_ms) > CHASSIS_MOTOR_CMD_TIMEOUT_MS)) {
                chassis_task_stop_all_motors();
                chassis_motor_cmd_timeout_armed = 0U;
                if (chassis_motor_cmd_timeout_latched == 0U) {
                    chassis_motor_cmd_timeout_latched = 1U;
                    LOG_WARN("chassis motor command timeout");
                    if (chassis_tune_get_stream_enabled() != 0U) {
                        uart_porting_printf("EV,%lu,MOTOR_TIMEOUT\r\n", (unsigned long)now_ms);
                    }
                }
            }

            for (uint8_t i = 0; i < ENCODER_MOTOR_COUNT; i++) {
                int16_t delta_count = encoder_motor_porting_read_delta_count(i);
                encoder_motor_peripherals_update_delta_count(&chassis_motors[i], delta_count);

                if (chassis_motors[i].target_speed == 0.0f) {
                    encoder_motor_porting_brake(i);
                    chassis_motors[i].current_pwm = 0.0f;
                    pid_utils_position_reset(&chassis_motors[i].speed_pid);
                } else {
                    float pwm = encoder_motor_peripherals_update_pwm(&chassis_motors[i]);
                    encoder_motor_porting_set_mode(i, ENCODER_MOTOR_DECAY_FAST);
                    encoder_motor_porting_set_pwm(i, (int16_t)pwm);
                }
            }

            LOG_DEBUG("chassis motor states: %.2f, %.2f, %.2f, %.2f",
                      chassis_motors[0].current_omega,
                      chassis_motors[1].current_omega,
                      chassis_motors[2].current_omega,
                      chassis_motors[3].current_omega);

#if CHASSIS_TASK_ENABLE_LEGACY_MOTOR_STATE_PACKET
            chassis_task_send_legacy_motor_state_packet();
#endif
            chassis_task_print_tune_sample();
        }

    }
}

/**
 * @brief 底盘目标角速度设置任务
 * @param argument FreeRTOS任务参数，当前未使用
 * @retval 无
 */
void chassis_set_speed_task_entry(void *argument)
{
    (void)argument;
    float chassis_params[5] = {0};

    for (;;) {
        if (xQueueReceive(ChassisMotor_QueueHandle, chassis_params, portMAX_DELAY) == pdTRUE) {
            PacketCmdType queue_cmd = (PacketCmdType)((uint8_t)chassis_params[4]);

            if (queue_cmd == PACKET_CMD_TUNE_STREAM) {
                chassis_tune_set_stream_enabled(chassis_params[0] > 0.5f);
                continue;
            }

            if (queue_cmd == PACKET_CMD_TUNE_RESET) {
                chassis_tune_reset_stream_sequence();
                chassis_task_stop_all_motors();
                chassis_motor_cmd_timeout_armed = 0U;
                chassis_motor_cmd_timeout_latched = 0U;

                if (chassis_tune_get_stream_enabled() != 0U) {
                    uart_porting_printf("EV,%lu,TUNE_RESET\r\n", (unsigned long)chassis_task_now_ms());
                }
                continue;
            }

            if (chassis_tune_get_stream_enabled() == 0U) {
                chassis_task_apply_pid_profile(
                    chassis_task_is_turn_target(chassis_params) ?
                    CHASSIS_PID_PROFILE_TURN :
                    CHASSIS_PID_PROFILE_DRIVE
                );
            }

            for (uint8_t i = 0; i < ENCODER_MOTOR_COUNT; i++) {
                chassis_task_set_motor_target_omega(i, chassis_params[i]);
            }

            chassis_last_motor_cmd_ms = chassis_task_now_ms();
            chassis_motor_cmd_timeout_armed = chassis_task_has_motion_target(chassis_params);
            chassis_motor_cmd_timeout_latched = 0U;

            LOG_DEBUG("set chassis speed: %.2f %.2f %.2f %.2f",
                      chassis_params[0], chassis_params[1],
                      chassis_params[2], chassis_params[3]);

            if (chassis_tune_get_stream_enabled() != 0U) {
                uart_porting_printf("EV,%lu,MOTOR_APPLIED,%ld,%ld,%ld,%ld\r\n",
                       (unsigned long)chassis_task_now_ms(),
                       (long)chassis_task_scaled_omega(chassis_motors[0].target_omega),
                       (long)chassis_task_scaled_omega(chassis_motors[1].target_omega),
                       (long)chassis_task_scaled_omega(chassis_motors[2].target_omega),
                       (long)chassis_task_scaled_omega(chassis_motors[3].target_omega));
            }
        }
    }
}

/**
 * @brief 底盘速度环PID参数设置任务
 * @param argument FreeRTOS任务参数，当前未使用
 * @retval 无
 */
void chassis_set_pid_task_entry(void *argument)
{
    (void)argument;
    float pid_params[5] = {0};

    for (;;) {
        if (xQueueReceive(Set_PID_QueueHandle, pid_params, portMAX_DELAY) == pdTRUE) {
            uint8_t motor_id = (uint8_t)pid_params[0];
            chassis_task_set_motor_pid(motor_id,
                                       pid_params[1],
                                       pid_params[2],
                                       pid_params[3]);

            if (chassis_tune_get_stream_enabled() != 0U) {
                uart_porting_printf("EV,%lu,PID_APPLIED,%u,%ld,%ld,%ld\r\n",
                       (unsigned long)chassis_task_now_ms(),
                       (unsigned int)motor_id,
                       (long)(pid_params[1] * 1000.0f),
                       (long)(pid_params[2] * 1000.0f),
                       (long)(pid_params[3] * 1000.0f));
            }
        }
    }
}

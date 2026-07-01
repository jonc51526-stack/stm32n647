#include "stepper_task.h"

#include "stepper_motor_peripherals.h"
#include "stepper_motor_porting.h"

#include "packet_protocol.h"
#include "uart_porting.h"

#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include <stdint.h>
#include <stdio.h>

#include "log.h"

#ifndef STEPPER_TASK_ENABLE_ACK_PACKET
#define STEPPER_TASK_ENABLE_ACK_PACKET 1
#endif

extern osMessageQueueId_t StepperMotor_QueueHandle;

static StepperMotor_t stepper_motor;

#if STEPPER_TASK_ENABLE_ACK_PACKET
/**
 * @brief 向上位机发送简单应答：PACKET_TX_TYPE_STEPPER_STATE。
 *        不包含当前位置信息，仅表示步进电机命令已处理完成。
 * @param 无
 * @retval 无
 */
static void stepper_task_send_ack(void)
{
    uint8_t frame[PACKET_PROTOCOL_MAX_CONTENT_LEN];
    uint16_t frame_len = 0U;
    PacketBuildResult result;

    result = packet_protocol_build_frame(
        PACKET_TX_TYPE_STEPPER_STATE,
        NULL, 0,
        frame, sizeof(frame), &frame_len);
    if (result == PACKET_BUILD_OK) {
        uart_porting_write(frame, frame_len);
    } else {
        LOG_ERROR("Failed to build stepper state packet");
    }
}
#endif /* STEPPER_TASK_ENABLE_ACK_PACKET */

/**
 * @brief 步进电机绝对位置控制任务
 * @param argument FreeRTOS任务参数，当前未使用
 * @retval 无
 */
void stepper_task_entry(void *argument)
{
    (void)argument;
    float stepper_params[5] = {0};

    stepper_motor_peripherals_init(&stepper_motor);
    stepper_motor_porting_init();

    for (;;) {
        if (xQueueReceive(StepperMotor_QueueHandle, stepper_params, portMAX_DELAY) == pdTRUE) {
            int32_t request_steps = (int32_t)stepper_params[0];
            int32_t current_steps = stepper_motor_peripherals_get_current(&stepper_motor);
            int32_t target_steps;
            int32_t move_steps;
            int8_t direction;
            uint32_t pulse_steps;

            target_steps = stepper_motor_peripherals_set_target(&stepper_motor, request_steps);
            move_steps = stepper_motor_peripherals_get_pending_steps(&stepper_motor);
            direction = stepper_motor_peripherals_get_direction(move_steps);
            pulse_steps = stepper_motor_peripherals_abs_steps(move_steps);

            if (target_steps != request_steps) {
                LOG_WARN("stepper target clamped: request=%ld target=%ld range=%d..%d",
                         request_steps,
                         target_steps,
                         STEPPER_MOTOR_POSITION_MIN,
                         STEPPER_MOTOR_POSITION_MAX);
            }

            LOG_INFO("stepper move: current=%ld target=%ld motor_steps=%ld direction=%d pulses=%lu",
                     current_steps, target_steps, move_steps, direction, pulse_steps);

            if (direction != 0 && pulse_steps > 0U) {
                uint32_t delay_ms = stepper_motor_porting_steps_to_delay_ms(pulse_steps);

                stepper_motor_porting_set_direction(direction);
                stepper_motor_porting_enable();

                stepper_motor_porting_start_pulse();
                vTaskDelay(pdMS_TO_TICKS(delay_ms));
                stepper_motor_porting_stop_pulse();
            }

            stepper_motor_peripherals_commit_target(&stepper_motor);

#if STEPPER_TASK_ENABLE_ACK_PACKET
            stepper_task_send_ack();
#endif
        }
    }
}

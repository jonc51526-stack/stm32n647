#include "packet_task.h"

#include "packet_protocol.h"
#include "uart_porting.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "log.h"

extern osSemaphoreId_t UART_RX_SemaphoreHandle;
extern osMessageQueueId_t ChassisMotor_QueueHandle;
extern osMessageQueueId_t StepperMotor_QueueHandle;
extern osMessageQueueId_t Set_PID_QueueHandle;
extern osMessageQueueId_t Serial_Servo_QueueHandle;

static PacketController packet_controller;
static uint8_t rx_buf[PACKET_PROTOCOL_RX_BUFFER_SIZE];

volatile uint32_t uart1_queue_full_count = 0;

static BaseType_t packet_task_queue_send(osMessageQueueId_t queue, const void *item)
{
    if (uxQueueSpacesAvailable((QueueHandle_t)queue) == 0U) {
        uart1_queue_full_count++;
    }

    return xQueueSend((QueueHandle_t)queue, item, portMAX_DELAY);
}

/**
 * @brief 分发底盘电机角速度命令
 * @param frame 已通过校验的数据包帧
 * @note payload格式为4个float，分别对应4个电机target_omega
 */
static void packet_task_dispatch_motor(const PacketRawFrame *frame)
{
    float params[5] = {0};

    if (frame->length == 4U * sizeof(float)) {
        memcpy(params, frame->content, frame->length);
        params[4] = (float)PACKET_CMD_MOTOR;
        if (packet_task_queue_send(ChassisMotor_QueueHandle, params) != pdTRUE) {
            LOG_ERROR("Failed to send motor command to queue");
        }
    } else {
        LOG_WARN("motor packet bad payload length: len=%u", frame->length);
    }
}

/**
 * @brief 分发步进电机命令
 * @param frame 已通过校验的数据包帧
 * @note payload格式为1个float
 */
static void packet_task_dispatch_stepper(const PacketRawFrame *frame)
{
    float params[5] = {0};

    if (frame->length == sizeof(float)) {
        memcpy(params, frame->content, frame->length);
        if (packet_task_queue_send(StepperMotor_QueueHandle, params) != pdTRUE) {
            LOG_ERROR("Failed to send stepper command to queue");
        }
    } else {
        LOG_WARN("stepper packet bad payload length: len=%u", frame->length);
    }
}

/**
 * @brief 分发底盘速度环PID设置命令
 * @param frame 已通过校验的数据包帧
 * @note payload格式为4个float：motor_id, Kp, Ki, Kd
 */
static void packet_task_dispatch_set_pid(const PacketRawFrame *frame)
{
    float params[5] = {0};

    if (frame->length == 4U * sizeof(float)) {
        memcpy(params, frame->content, frame->length);
        if (packet_task_queue_send(Set_PID_QueueHandle, params) != pdTRUE) {
            LOG_ERROR("Failed to send PID command to queue");
        }
    } else {
        LOG_WARN("PID packet bad payload length: len=%u", frame->length);
    }
}

/**
 * @brief 分发总线舵机命令
 * @param frame 已通过校验的数据包帧
 * @note payload格式为2-4个float
 */
static void packet_task_dispatch_bus_servo(const PacketRawFrame *frame)
{
    float params[5] = {0};

    if (frame->length >= 2U * sizeof(float) && frame->length <= 4U * sizeof(float)) {
        memcpy(params, frame->content, frame->length);
        if (packet_task_queue_send(Serial_Servo_QueueHandle, params) != pdTRUE) {
            LOG_ERROR("Failed to send bus servo command to queue");
        }
    } else {
        LOG_WARN("bus servo packet bad payload length: len=%u", frame->length);
    }
}

/**
 * @brief 分发PID调参数据流开关命令
 * @param frame 已通过校验的数据包帧
 * @note payload可以是1个float或1个uint8_t，非0表示开启
 */
static void packet_task_dispatch_tune_stream(const PacketRawFrame *frame)
{
    float params[5] = {0};
    float enable_float = 0.0f;

    if (frame->length == sizeof(float)) {
        memcpy(&enable_float, frame->content, sizeof(float));
        params[0] = (enable_float > 0.5f) ? 1.0f : 0.0f;
    } else if (frame->length == 1U) {
        params[0] = (frame->content[0] != 0U) ? 1.0f : 0.0f;
    } else {
        LOG_WARN("tune stream packet bad payload length: len=%u", frame->length);
        return;
    }

    params[4] = (float)PACKET_CMD_TUNE_STREAM;
    if (packet_task_queue_send(ChassisMotor_QueueHandle, params) != pdTRUE) {
        LOG_ERROR("Failed to send tune stream command to queue");
    }
}

/**
 * @brief 分发PID调参复位命令
 * @param frame 已通过校验的数据包帧
 * @note payload为空；执行后停止底盘并重置调参采样序号
 */
static void packet_task_dispatch_tune_reset(const PacketRawFrame *frame)
{
    float params[5] = {0};

    if (frame->length != 0U) {
        LOG_WARN("tune reset packet bad payload length: len=%u", frame->length);
        return;
    }

    params[4] = (float)PACKET_CMD_TUNE_RESET;
    if (packet_task_queue_send(ChassisMotor_QueueHandle, params) != pdTRUE) {
        LOG_ERROR("Failed to send tune reset stop command to queue");
    }
}

/**
 * @brief 根据数据包命令类型分发payload
 * @param frame 已通过校验的数据包帧
 */
static void packet_task_dispatch(const PacketRawFrame *frame)
{
    switch ((PacketCmdType)frame->cmd_or_type) {
    case PACKET_CMD_MOTOR:
        packet_task_dispatch_motor(frame);
        break;

    case PACKET_CMD_STEPPER:
        packet_task_dispatch_stepper(frame);
        break;

    case PACKET_CMD_SET_PID:
        packet_task_dispatch_set_pid(frame);
        break;

    case PACKET_CMD_BUS_SERVO:
        packet_task_dispatch_bus_servo(frame);
        break;

    case PACKET_CMD_TUNE_STREAM:
        packet_task_dispatch_tune_stream(frame);
        break;

    case PACKET_CMD_TUNE_RESET:
        packet_task_dispatch_tune_reset(frame);
        break;

    default:
        LOG_WARN("packet unknown command: cmd=%u", frame->cmd_or_type);
        break;
    }
}

/**
 * @brief 数据包通信任务入口
 * @param argument FreeRTOS任务参数，当前未使用
 */
void packet_task_entry(void *argument)
{
    (void)argument;

    uart_porting_init();
    packet_protocol_controller_init(&packet_controller);

    for (;;) {
        if (xSemaphoreTake(UART_RX_SemaphoreHandle, portMAX_DELAY) == pdTRUE) {
            uint16_t rx_len = uart_porting_read(rx_buf, sizeof(rx_buf));

            if (rx_len > 0U) {
                packet_protocol_controller_set_rx_buffer(&packet_controller, rx_buf, rx_len);
                for (;;) {
                    PacketParseResult result = packet_protocol_parse_command(&packet_controller);
                    switch (result) {
                    case PACKET_PARSE_RESULT_OK:
                        packet_task_dispatch(&packet_controller.frame);
                        break;

                    case PACKET_PARSE_RESULT_BAD_CHECKSUM:
                        LOG_WARN("packet bad checksum: rx_len=%u", rx_len);
                        break;

                    case PACKET_PARSE_RESULT_BAD_CMD:
                        LOG_WARN("packet bad command: cmd=%u", packet_controller.frame.cmd_or_type);
                        break;

                    case PACKET_PARSE_RESULT_IN_PROGRESS:
                        if (packet_controller.state != PACKET_CONTROLLER_STATE_START_BYTE1) {
                            LOG_DEBUG("packet incomplete: state=%u rx_len=%u",
                                      packet_controller.state, rx_len);
                        }
                        break;

                    default:
                        break;
                    }

                    if (result != PACKET_PARSE_RESULT_OK) {
                        break;
                    }
                }
            }
        }
    }
}

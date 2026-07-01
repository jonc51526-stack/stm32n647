#include "communication_task.h"

#include "uart_porting.h"
#include "command_protocol.h"

#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define COMMUNICATION_RX_BUF_SIZE 128U

extern osSemaphoreId_t UART_RX_SemaphoreHandle;
extern osMessageQueueId_t ChassisMotor_QueueHandle;
extern osMessageQueueId_t StepperMotor_QueueHandle;
extern osMessageQueueId_t Set_PID_QueueHandle;

void communication_task_entry(void *argument)
{
    (void)argument;

    uint8_t rx_buf[COMMUNICATION_RX_BUF_SIZE + 1U];
    float params[PARAM_MAX];

    uart_porting_init();
    printf("[Communication] Task started\r\n");

    for (;;) {
        if (xSemaphoreTake(UART_RX_SemaphoreHandle, portMAX_DELAY) == pdTRUE) {
            // 接收缓冲区中的数据
            uint16_t rx_len = uart_porting_read(rx_buf, COMMUNICATION_RX_BUF_SIZE);
            if (rx_len > 0U) {
                rx_buf[rx_len] = '\0';

                // 解析命令和参数
                CommandType cmd = command_protocol_parse((char *)rx_buf, params);

                // 根据命令类型分发到对应队列
                switch (cmd) {
                case CMD_MOTOR:
                    xQueueSend(ChassisMotor_QueueHandle, params, portMAX_DELAY);
                    break;

                case CMD_STEPPER:
                    xQueueSend(StepperMotor_QueueHandle, params, portMAX_DELAY);
                    break;

                case CMD_SET_PID:
                    xQueueSend(Set_PID_QueueHandle, params, portMAX_DELAY);
                    break;

                case CMD_GET_SENSOR:
                    /* TODO: collect sensor data and send it through uart_porting_write(). */
                    break;

                case CMD_DUMP:
                case CMD_GRIPPER:
                case CMD_UNKNOWN:
                default:
                    break;
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(9));
    }
}

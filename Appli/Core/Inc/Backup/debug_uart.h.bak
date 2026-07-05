#ifndef DEBUG_UART_H
#define DEBUG_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define DEBUG_UART_ENABLE 1U
#define DEBUG_UART_RX_TIMEOUT_MS 1U
#define DEBUG_UART_ALIVE_PERIOD_MS 1000U
#define DEBUG_UART_GYRO_Z_PERIOD_MS 500U
#define DEBUG_UART_YAW_SAMPLE_PERIOD_MS 100U
#define DEBUG_UART_YAW_CAPTURE_SAMPLE_COUNT 50U

void DebugUart_SendString(UART_HandleTypeDef *huart, const char *text);
void DebugUart_PollEcho(UART_HandleTypeDef *huart, const char *name);
void DebugUart_SendInt32(UART_HandleTypeDef *huart, int32_t value);
void DebugUart_SendFloat2(UART_HandleTypeDef *huart, float value);
void DebugUart_SendHex8(UART_HandleTypeDef *huart, uint8_t value);
void DebugUart_SendHalStatus(UART_HandleTypeDef *huart, HAL_StatusTypeDef status);
void DebugUart_SendMpuProbe(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c);
void DebugUart_SendGyroZ(UART_HandleTypeDef *huart);
void DebugUart_StartYawCapture(UART_HandleTypeDef *huart);
void DebugUart_SendBufferedYaw(UART_HandleTypeDef *huart);
void DebugUart_Task(UART_HandleTypeDef *debug_uart, UART_HandleTypeDef *alive_uart);

#ifdef __cplusplus
}
#endif

#endif

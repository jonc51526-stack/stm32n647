#include "uart_porting.h"

#include "main.h"
#include "stm32f4xx_hal_def.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include <string.h>
#include <stdio.h>
#include <stdarg.h>

#include "log.h"

#define UART_PRINTF_LINE_BUF_SIZE 256U

#define RX_BUF_SIZE 260     // DMA接收缓冲区大小

static uint8_t dma_rx_buffer[RX_BUF_SIZE];  // DMA接收使用的临时缓冲区
static uint8_t app_rx_buffer[RX_BUF_SIZE];  // 应用层使用的接收缓冲区，由DMA回调函数填充
static volatile uint16_t app_rx_len = 0;    // 应用层接收数据长度，由DMA回调函数更新
static char uart_printf_line_buf[UART_PRINTF_LINE_BUF_SIZE];  // 调参遥测格式化缓冲区

volatile uint32_t uart1_rx_event_count = 0;
volatile uint32_t uart1_error_count = 0;
volatile uint32_t uart1_error_code = 0;
volatile uint32_t uart1_restart_fail_count = 0;
volatile uint32_t uart1_last_rx_size = 0;
volatile uint32_t uart1_last_restart_status = 0;
volatile uint32_t uart1_abort_fail_count = 0;
volatile uint32_t uart1_last_abort_status = 0;

#define UART_PRINTF (&huart2)

// 声明外部变量
extern UART_HandleTypeDef huart1;   
extern DMA_HandleTypeDef hdma_usart1_rx;
extern osSemaphoreId_t UART_RX_SemaphoreHandle;
extern osMutexId_t Printf_MutexHandle;

#define UART_PORTING_HANDLE (&huart1)
#define UART_PORTING_RX_DMA_HANDLE (&hdma_usart1_rx)


// 声明外部变量
extern UART_HandleTypeDef huart2;   
extern DMA_HandleTypeDef hdma_usart2_rx;
// extern osSemaphoreId_t UART_RX_SemaphoreHandle;

#define UART_PORTING_HANDLE2 (&huart2)
#define UART_PORTING_RX_DMA_HANDLE2 (&hdma_usart2_rx)

/*
 * 函数名: uart_porting_printf_lock
 * 描述: Printf_Mutex保护USART2 printf输出，避免多任务打印交叉
 */
static uint8_t uart_porting_printf_lock(void)
{
    if ((Printf_MutexHandle != NULL) && (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)) {
        if (xSemaphoreTake((SemaphoreHandle_t)Printf_MutexHandle, portMAX_DELAY) == pdTRUE) {
            return 1U;
        }
    }

    return 0U;
}

/*
 * 函数名: uart_porting_printf_unlock
 * 描述: 释放USART2 printf输出互斥量
 */
static void uart_porting_printf_unlock(uint8_t locked)
{
    if (locked != 0U) {
        (void)xSemaphoreGive((SemaphoreHandle_t)Printf_MutexHandle);
    }
}

/*
 * 函数名: _write
 * 描述: 重定向printf到UART
 */
int _write(int file, char *data, int len)
{
    (void)file;
    if ((data == NULL) || (len <= 0)) {
        return 0;
    }

    (void)HAL_UART_Transmit(UART_PRINTF, (uint8_t *)data, (uint16_t)len, HAL_MAX_DELAY);

    return len;
}

/*
 * 函数名: uart_porting_printf
 * 描述: 将调参遥测整行格式化后一次性通过USART2发送，避免PT/EV行交叉
 */
int uart_porting_printf(const char *fmt, ...)
{
    va_list args;
    int len;
    uint8_t locked;

    if (fmt == NULL) {
        return 0;
    }

    locked = uart_porting_printf_lock();

    va_start(args, fmt);
    len = vsnprintf(uart_printf_line_buf, sizeof(uart_printf_line_buf), fmt, args);
    va_end(args);

    if (len <= 0) {
        uart_porting_printf_unlock(locked);
        return 0;
    }
    if (len >= (int)sizeof(uart_printf_line_buf)) {
        len = (int)sizeof(uart_printf_line_buf) - 1;
    }

    (void)HAL_UART_Transmit(UART_PRINTF, (uint8_t *)uart_printf_line_buf, (uint16_t)len, HAL_MAX_DELAY);
    uart_porting_printf_unlock(locked);

    return len;
}

/*
 * 函数名: uart_porting_init
 * 描述: 初始化UART，设置DMA接收
 */
void uart_porting_init(void)
{
    HAL_StatusTypeDef status;

    status = HAL_UARTEx_ReceiveToIdle_DMA(UART_PORTING_HANDLE, dma_rx_buffer, RX_BUF_SIZE);
    if (status != HAL_OK) {
        LOG_ERROR("UART1 RX DMA start failed: status=%d err=0x%08lX",
                  status, UART_PORTING_HANDLE->ErrorCode);
    } else {
        __HAL_DMA_DISABLE_IT(UART_PORTING_RX_DMA_HANDLE, DMA_IT_HT);
    }

    status = HAL_UARTEx_ReceiveToIdle_DMA(UART_PORTING_HANDLE2, dma_rx_buffer, RX_BUF_SIZE);
    if (status != HAL_OK) {
        LOG_ERROR("UART2 RX DMA start failed: status=%d err=0x%08lX",
                  status, UART_PORTING_HANDLE2->ErrorCode);
    } else {
        __HAL_DMA_DISABLE_IT(UART_PORTING_RX_DMA_HANDLE2, DMA_IT_HT);
    }

    LOG_INFO("uart porting initialized");
}

/*
 * 函数名: uart_porting_read
 * 描述: 从应用层接收缓冲区读取数据
 * 参数: buf - 目标缓冲区
 * 参数: max_len - 最大读取长度
 * 返回: 实际读取长度
 */
uint16_t uart_porting_read(uint8_t *buf, uint16_t max_len)
{
    if (buf == NULL || max_len == 0) {
        LOG_WARN("uart read null buffer");
        return 0;
    }

    uint16_t len = app_rx_len;
    if (len > max_len) {
        LOG_WARN("uart rx truncated: rx=%u max=%u", len, max_len);
        len = max_len;
    }

    memcpy(buf, app_rx_buffer, len);
    app_rx_len = 0;
    return len;
}

/*
 * 函数名: uart_porting_write
 * 描述: 通过UART发送数据
 * 参数: data - 待发送数据
 * 参数: len - 数据长度
 */
void uart_porting_write(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0) {
        LOG_WARN("uart write null buffer");
        return;
    }

    HAL_StatusTypeDef status;

    status = HAL_UART_Transmit(UART_PORTING_HANDLE, (uint8_t *)data, len, HAL_MAX_DELAY);
    if(status != HAL_OK)
    {
        LOG_ERROR("UART1 write failed: status=%d err=0x%08lX", status, UART_PORTING_HANDLE->ErrorCode);
    }
    // HAL_UART_Transmit(UART_PRINTF, (uint8_t *)data, len, HAL_MAX_DELAY);
    // uint8_t newline = '\n';
    // HAL_UART_Transmit(UART_PRINTF, &newline, 1U, HAL_MAX_DELAY);
}

/*
 * 函数名: HAL_UARTEx_RxEventCallback
 * 描述: UART DMA接收完成回调，拷贝数据到应用缓冲区并释放信号量
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    volatile uint32_t uart_rx_overflow_count = 0;
    volatile uint32_t uart_rx_semaphore_fail_count = 0;
    HAL_StatusTypeDef status;
    
    if(Size >= RX_BUF_SIZE)
        uart_rx_overflow_count++;

    if (huart == UART_PORTING_HANDLE) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        uart1_rx_event_count++;
        uart1_last_rx_size = Size;
        // 将DMA接收的数据拷贝到应用层缓冲区，并更新长度
        if (Size < RX_BUF_SIZE) {
            memcpy(app_rx_buffer, dma_rx_buffer, Size);
            app_rx_len = Size;
        }
        // 释放信号量通知通信任务有新数据可处理
        if(xSemaphoreGiveFromISR(UART_RX_SemaphoreHandle, &xHigherPriorityTaskWoken) != pdTRUE) {
            uart_rx_semaphore_fail_count++;
        }
        // 重新启动DMA接收，准备接收下一条指令
        status = HAL_UARTEx_ReceiveToIdle_DMA(UART_PORTING_HANDLE, dma_rx_buffer, RX_BUF_SIZE);
        if(status != HAL_OK)
        {
            uart1_restart_fail_count++;
            uart1_last_restart_status = (uint32_t)status;
            uart1_error_code = UART_PORTING_HANDLE->ErrorCode;
        }
        __HAL_DMA_DISABLE_IT(UART_PORTING_RX_DMA_HANDLE, DMA_IT_HT);
        // 在ISR中根据需要切换到更高优先级的任务
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }

    if (huart == UART_PORTING_HANDLE2) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    // 将DMA接收的数据拷贝到应用层缓冲区，并更新长度
    if (Size < RX_BUF_SIZE) {
            memcpy(app_rx_buffer, dma_rx_buffer, Size);
            app_rx_len = Size;
        }
        // 释放信号量通知通信任务有新数据可处理
        if(xSemaphoreGiveFromISR(UART_RX_SemaphoreHandle, &xHigherPriorityTaskWoken) != pdTRUE) {
            uart_rx_semaphore_fail_count++;
        }
        // 重新启动DMA接收，准备接收下一条指令
        (void)HAL_UARTEx_ReceiveToIdle_DMA(UART_PORTING_HANDLE2, dma_rx_buffer, RX_BUF_SIZE);
        __HAL_DMA_DISABLE_IT(UART_PORTING_RX_DMA_HANDLE2, DMA_IT_HT);
        // 在ISR中根据需要切换到更高优先级的任务
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}


void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == UART_PORTING_HANDLE) {
        HAL_StatusTypeDef status;

        uart1_error_count++;
        uart1_error_code = huart->ErrorCode;

        status = HAL_UART_DMAStop(UART_PORTING_HANDLE);
        if (status != HAL_OK) {
            uart1_abort_fail_count++;
            uart1_last_abort_status = (uint32_t)status;
        }

        __HAL_UART_CLEAR_OREFLAG(UART_PORTING_HANDLE);
        __HAL_UART_CLEAR_FEFLAG(UART_PORTING_HANDLE);
        __HAL_UART_CLEAR_NEFLAG(UART_PORTING_HANDLE);
        __HAL_UART_CLEAR_PEFLAG(UART_PORTING_HANDLE);
        __HAL_UART_CLEAR_IDLEFLAG(UART_PORTING_HANDLE);
        UART_PORTING_HANDLE->ErrorCode = HAL_UART_ERROR_NONE;

        status = HAL_UARTEx_ReceiveToIdle_DMA(UART_PORTING_HANDLE, dma_rx_buffer, RX_BUF_SIZE);
        if (status != HAL_OK) {
            uart1_restart_fail_count++;
            uart1_last_restart_status = (uint32_t)status;
            uart1_error_code = huart->ErrorCode;
        }
        __HAL_DMA_DISABLE_IT(UART_PORTING_RX_DMA_HANDLE, DMA_IT_HT);
    }
}

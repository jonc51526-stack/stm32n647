#ifndef USER_TEST_SERIAL_SERVO_PORTING_H
#define USER_TEST_SERIAL_SERVO_PORTING_H

#include "gpio.h"
#include "stm32f4xx_hal.h"
#include "usart.h"

#include <stdint.h>

/*
 * 总线舵机 Porting 层。
 *
 * 本层只负责硬件收发：
 * - 控制半双工方向脚。
 * - 使用 USART TXE / TC / RXNE 中断发送和接收原始字节。
 *
 * 本层不理解旧协议/HX 协议，不解析 ID、Length、Command、Checksum。
 * 旧协议和 HX 协议都只是上层传进来的"一段原始字节"。
 *
 * 重要接入点：
 * 本层只是提供 serial_servo_porting_irq_handler()。
 * 你必须在真正的 USARTx_IRQHandler() 里调用它，中断发送才会推进。
 */

/* 使用哪个 UART。
 * 默认是 &huart6；如果你实际用 USART3，可以在编译宏里覆盖成 (&huart3)。
 */
#ifndef SERIAL_SERVO_PORTING_UART_HANDLE
#define SERIAL_SERVO_PORTING_UART_HANDLE (&huart6)
#endif

/* 半双工收发器 RX 使能脚。 */
#ifndef SERIAL_SERVO_PORTING_RX_EN_GPIO_PORT
#define SERIAL_SERVO_PORTING_RX_EN_GPIO_PORT SERIAL_SERVO_RX_EN_GPIO_Port
#endif

#ifndef SERIAL_SERVO_PORTING_RX_EN_GPIO_PIN
#define SERIAL_SERVO_PORTING_RX_EN_GPIO_PIN SERIAL_SERVO_RX_EN_Pin
#endif

/* 半双工收发器 TX 使能脚。 */
#ifndef SERIAL_SERVO_PORTING_TX_EN_GPIO_PORT
#define SERIAL_SERVO_PORTING_TX_EN_GPIO_PORT SERIAL_SERVO_TX_EN_GPIO_Port
#endif

#ifndef SERIAL_SERVO_PORTING_TX_EN_GPIO_PIN
#define SERIAL_SERVO_PORTING_TX_EN_GPIO_PIN SERIAL_SERVO_TX_EN_Pin
#endif

/*
 * 发送模式下的方向脚电平。
 * 当前沿用原工程：
 * - RX_EN = SET
 * - TX_EN = RESET
 */
#ifndef SERIAL_SERVO_PORTING_TX_MODE_RX_EN_STATE
#define SERIAL_SERVO_PORTING_TX_MODE_RX_EN_STATE GPIO_PIN_SET
#endif

#ifndef SERIAL_SERVO_PORTING_TX_MODE_TX_EN_STATE
#define SERIAL_SERVO_PORTING_TX_MODE_TX_EN_STATE GPIO_PIN_RESET
#endif

/*
 * 接收模式下的方向脚电平。
 * 当前沿用原工程：
 * - RX_EN = RESET
 * - TX_EN = SET
 */
#ifndef SERIAL_SERVO_PORTING_RX_MODE_RX_EN_STATE
#define SERIAL_SERVO_PORTING_RX_MODE_RX_EN_STATE GPIO_PIN_RESET
#endif

#ifndef SERIAL_SERVO_PORTING_RX_MODE_TX_EN_STATE
#define SERIAL_SERVO_PORTING_RX_MODE_TX_EN_STATE GPIO_PIN_SET
#endif

/* 等待一次中断收发完成的默认超时时间。 */
#ifndef SERIAL_SERVO_PORTING_DEFAULT_TIMEOUT_MS
#define SERIAL_SERVO_PORTING_DEFAULT_TIMEOUT_MS 5U
#endif

/* write_read() 接收时，收到数据后空闲这么久就认为一帧返回结束。 */
#ifndef SERIAL_SERVO_PORTING_RX_IDLE_TIMEOUT_MS
#define SERIAL_SERVO_PORTING_RX_IDLE_TIMEOUT_MS 2U
#endif

/*
 * Porting 层返回码。
 *
 * BUSY 表示上一次中断收发还没有结束。
 * RX_OVERFLOW 表示接收缓冲区不够大，已经丢弃后续字节。
 */
typedef enum {
    SERIAL_SERVO_PORTING_OK = 0,
    SERIAL_SERVO_PORTING_ERR_NULL = -1,
    SERIAL_SERVO_PORTING_ERR_BAD_LENGTH = -2,
    SERIAL_SERVO_PORTING_ERR_TIMEOUT = -3,
    SERIAL_SERVO_PORTING_ERR_BUSY = -4,
    SERIAL_SERVO_PORTING_ERR_RX_OVERFLOW = -5,
} SerialServoPortingResult;

/**
 * @brief 初始化 Porting 层
 *
 * 初始化时先关中断、清残留、清状态。
 * 这样即使上电前 UART 标志位里有旧状态，也不会影响第一次通信。
 */
void serial_servo_porting_init(void);

/**
 * @brief 切到发送模式
 *
 * 半双工总线上，发送前必须打开驱动方向，否则 UART 写 DR 也发不到总线。
 */
void serial_servo_porting_enter_tx_mode(void);

/**
 * @brief 切到接收模式
 *
 * 发送完成后必须及时切回接收模式，避免 MCU 长时间占用总线。
 */
void serial_servo_porting_enter_rx_mode(void);

/**
 * @brief UART 中断处理函数
 *
 * 处理 RXNE / TXE / TC 三种中断，推进状态机。
 * 本层只收集原始字节，不判断 0x55/0xFF 帧头，也不校验 checksum。
 *
 * 重要：必须在真正的 USARTx_IRQHandler() 里调用本函数，中断发送才会推进。
 */
void serial_servo_porting_irq_handler(void);

/**
 * @brief 中断方式发送原始字节
 * @param data 待发送的原始字节
 * @param len 发送长度
 * @param timeout_ms 超时时间（ms），为 0 则使用默认值
 * @return 发送结果
 *
 * 函数内部会：
 * - 切到发送模式。
 * - 开启 TXE 中断。
 * - 由 serial_servo_porting_irq_handler() 逐字节发送。
 * - TC 中断确认最后一个字节完全发出后切回接收模式。
 * - 等待状态机完成后返回。
 */
SerialServoPortingResult serial_servo_porting_write(
    const uint8_t *data,
    uint16_t len,
    uint32_t timeout_ms);

/**
 * @brief 中断方式发送后接收原始字节
 * @param tx 待发送的原始字节
 * @param tx_len 发送长度
 * @param rx 接收缓冲区
 * @param rx_max_len 接收缓冲区最大长度
 * @param rx_len 输出实际接收长度
 * @param timeout_ms 超时时间（ms），为 0 则使用默认值
 * @return 收发结果
 *
 * 当前 System 层只需要 write() 控制位置，本接口作为后续读取位置时使用。
 * 接收到的 rx 只是原始字节流，协议解析仍应放在 Protocol/System 层。
 */
SerialServoPortingResult serial_servo_porting_write_read(
    const uint8_t *tx,
    uint16_t tx_len,
    uint8_t *rx,
    uint16_t rx_max_len,
    uint16_t *rx_len,
    uint32_t timeout_ms);

#endif /* USER_TEST_SERIAL_SERVO_PORTING_H */

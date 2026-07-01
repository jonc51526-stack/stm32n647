#include "serial_servo_porting.h"

#include "log.h"

/*
 * 统一中断版 Porting。
 *
 * 发送流程：
 *   start -> TX 模式 -> TXE 逐字节发送 -> TC 等最后一个 stop bit 发完
 *         -> RX 模式 -> DONE
 *
 * 接收流程：
 *   如果调用 write_read()，TC 后进入 RX 状态并开启 RXNE。
 *   RXNE 只负责收集原始字节，不解析旧协议或 HX 协议。
 */

typedef enum {
    /* 空闲状态，可以开始一次新的发送或发送接收。 */
    SERIAL_SERVO_IRQ_STATE_IDLE = 0,

    /* 正在通过 TXE 中断逐字节发送 tx 缓冲区。 */
    SERIAL_SERVO_IRQ_STATE_TX,

    /* 所有字节已经写入 DR，等待 TC 表示最后一个 stop bit 真正发完。 */
    SERIAL_SERVO_IRQ_STATE_WAIT_TC,

    /* 发送完成后进入接收状态，通过 RXNE 中断收集原始字节。 */
    SERIAL_SERVO_IRQ_STATE_RX,

    /* 本次中断传输正常完成。 */
    SERIAL_SERVO_IRQ_STATE_DONE,

    /* 本次中断传输异常结束。 */
    SERIAL_SERVO_IRQ_STATE_ERROR,
} SerialServoIrqState;

typedef struct {
    /* 当前中断状态机状态。主循环和中断都会访问，所以用 volatile。 */
    volatile SerialServoIrqState state;

    /* 如果进入 ERROR 状态，这里保存具体错误原因。 */
    volatile SerialServoPortingResult error;

    /* 待发送的原始字节缓冲区，由 Protocol 层生成，System 层传入。 */
    const uint8_t *tx;

    /* 待发送字节总数。 */
    volatile uint16_t tx_len;

    /* 已经发送到 UART DR 的字节下标。 */
    volatile uint16_t tx_index;

    /* 接收缓冲区。write() 时为空，write_read() 时有效。 */
    uint8_t *rx;

    /* 接收缓冲区最大长度。 */
    volatile uint16_t rx_max_len;

    /* 当前已经接收到的字节数。 */
    volatile uint16_t rx_len;

    /* 是否需要接收返回。write() 为 0，write_read() 为 1。 */
    volatile uint8_t expect_rx;

    /* 接收溢出标志。溢出后仍会继续读 DR，避免 RXNE 一直置位。 */
    volatile uint8_t rx_overflow;

    /* 最近一次收到字节的 tick，用于判断接收空闲。 */
    volatile uint32_t last_rx_tick;
} SerialServoIrqTransfer;

/* 当前唯一的舵机总线传输上下文。 */
static SerialServoIrqTransfer transfer;

/**
 * @brief 判断从 start_tick 到现在是否已经超过 timeout_ms
 * @param start_tick 起始 tick
 * @param timeout_ms 超时时间（ms）
 * @return 1 表示已超时，0 表示未超时
 */
static uint8_t serial_servo_porting_timeout_reached(uint32_t start_tick, uint32_t timeout_ms)
{
    return (uint8_t)((HAL_GetTick() - start_tick) >= timeout_ms);
}

/**
 * @brief 关闭 UART 三个相关中断
 *
 * 关闭 TXE、TC、RXNE 中断，避免重新配置状态机时中断同时进来。
 */
static void serial_servo_porting_disable_uart_interrupts(void)
{
    __HAL_UART_DISABLE_IT(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_TXE);
    __HAL_UART_DISABLE_IT(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_TC);
    __HAL_UART_DISABLE_IT(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_RXNE);
}

/**
 * @brief 读取 DR 寄存器清空 RXNE 残留
 *
 * 开始一次新通信前清空旧残留，避免前一次返回或噪声影响本次接收。
 */
static void serial_servo_porting_drain_rx_register(void)
{
    while (__HAL_UART_GET_FLAG(SERIAL_SERVO_PORTING_UART_HANDLE,
                               UART_FLAG_RXNE) != RESET) {
        (void)(SERIAL_SERVO_PORTING_UART_HANDLE->Instance->DR & 0xFFU);
    }
}

/**
 * @brief 把状态机上下文恢复到初始状态
 */
static void serial_servo_porting_clear_transfer(void)
{
    transfer.state = SERIAL_SERVO_IRQ_STATE_IDLE;
    transfer.error = SERIAL_SERVO_PORTING_OK;
    transfer.tx = 0;
    transfer.tx_len = 0U;
    transfer.tx_index = 0U;
    transfer.rx = 0;
    transfer.rx_max_len = 0U;
    transfer.rx_len = 0U;
    transfer.expect_rx = 0U;
    transfer.rx_overflow = 0U;
    transfer.last_rx_tick = 0U;
}

/**
 * @brief 切到发送模式
 *
 * 半双工总线上，发送前必须打开驱动方向，否则 UART 写 DR 也发不到总线。
 */
void serial_servo_porting_enter_tx_mode(void)
{
    HAL_GPIO_WritePin(SERIAL_SERVO_PORTING_RX_EN_GPIO_PORT,
                      SERIAL_SERVO_PORTING_RX_EN_GPIO_PIN,
                      SERIAL_SERVO_PORTING_TX_MODE_RX_EN_STATE);
    HAL_GPIO_WritePin(SERIAL_SERVO_PORTING_TX_EN_GPIO_PORT,
                      SERIAL_SERVO_PORTING_TX_EN_GPIO_PIN,
                      SERIAL_SERVO_PORTING_TX_MODE_TX_EN_STATE);
}

/**
 * @brief 切到接收模式
 *
 * 发送完成后必须及时切回接收模式，避免 MCU 长时间占用总线。
 */
void serial_servo_porting_enter_rx_mode(void)
{
    HAL_GPIO_WritePin(SERIAL_SERVO_PORTING_RX_EN_GPIO_PORT,
                      SERIAL_SERVO_PORTING_RX_EN_GPIO_PIN,
                      SERIAL_SERVO_PORTING_RX_MODE_RX_EN_STATE);
    HAL_GPIO_WritePin(SERIAL_SERVO_PORTING_TX_EN_GPIO_PORT,
                      SERIAL_SERVO_PORTING_TX_EN_GPIO_PIN,
                      SERIAL_SERVO_PORTING_RX_MODE_TX_EN_STATE);
}

/**
 * @brief 初始化 Porting 层
 *
 * 初始化时先关中断、清残留、清状态。
 * 这样即使上电前 UART 标志位里有旧状态，也不会影响第一次通信。
 */
void serial_servo_porting_init(void)
{
    serial_servo_porting_disable_uart_interrupts();
    serial_servo_porting_drain_rx_register();
    serial_servo_porting_clear_transfer();
    serial_servo_porting_enter_rx_mode();
    
    LOG_INFO("serial servo porting initialized");
}

/**
 * @brief 启动一次中断传输
 * @param tx 待发送缓冲区
 * @param tx_len 发送长度
 * @param rx 接收缓冲区（纯发送时为 NULL）
 * @param rx_max_len 接收缓冲区最大长度（纯发送时为 0）
 * @param expect_rx 是否需要接收返回（0 = 纯发送，1 = 发送后接收）
 * @return 启动结果
 *
 * 如果状态机正在 TX / WAIT_TC / RX，说明上一次传输还没有结束，
 * 这时不能启动新传输，否则两个帧会混在一起。
 */
static SerialServoPortingResult serial_servo_porting_start_transfer(const uint8_t *tx,
                                               uint16_t tx_len,
                                               uint8_t *rx,
                                               uint16_t rx_max_len,
                                               uint8_t expect_rx)
{
    if (transfer.state != SERIAL_SERVO_IRQ_STATE_IDLE &&
        transfer.state != SERIAL_SERVO_IRQ_STATE_DONE &&
        transfer.state != SERIAL_SERVO_IRQ_STATE_ERROR) {
        return SERIAL_SERVO_PORTING_ERR_BUSY;
    }

    /*
     * 重新开始前先关闭中断并清接收寄存器。
     * 这样状态机配置过程不会被中断打断。
     */
    serial_servo_porting_disable_uart_interrupts();
    serial_servo_porting_drain_rx_register();

    /* 填充本次传输上下文。 */
    transfer.error = SERIAL_SERVO_PORTING_OK;
    transfer.tx = tx;
    transfer.tx_len = tx_len;
    transfer.tx_index = 0U;
    transfer.rx = rx;
    transfer.rx_max_len = rx_max_len;
    transfer.rx_len = 0U;
    transfer.expect_rx = expect_rx;
    transfer.rx_overflow = 0U;
    transfer.last_rx_tick = HAL_GetTick();
    transfer.state = SERIAL_SERVO_IRQ_STATE_TX;

    /*
     * 进入发送模式后开启 TXE 中断。
     * 真正的第一个字节不会在这里直接写 DR，而是在 IRQHandler 的 TXE 分支写入。
     */
    serial_servo_porting_enter_tx_mode();
    __HAL_UART_CLEAR_FLAG(SERIAL_SERVO_PORTING_UART_HANDLE, UART_FLAG_TC);
    __HAL_UART_ENABLE_IT(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_TXE);

    return SERIAL_SERVO_PORTING_OK;
}

/**
 * @brief 等待中断传输完成
 * @param timeout_ms 超时时间（ms）
 * @param expect_rx 是否期望接收返回
 * @return 传输结果
 *
 * 轮询状态机，直到 DONE、ERROR 或超时。
 * write_read() 没有协议层参与，因此接收结束用"收到过字节后空闲一小段时间"
 * 判断。这和协议无关，旧协议和 HX 都可以共用。
 */
static SerialServoPortingResult serial_servo_porting_wait_transfer_done(uint32_t timeout_ms,
                                                   uint8_t expect_rx)
{
    uint32_t start_tick = HAL_GetTick();

    while (serial_servo_porting_timeout_reached(start_tick, timeout_ms) == 0U) {
        /* 中断状态机已经正常结束。 */
        if (transfer.state == SERIAL_SERVO_IRQ_STATE_DONE) {
            SerialServoPortingResult result =
                (transfer.rx_overflow != 0U)
                    ? SERIAL_SERVO_PORTING_ERR_RX_OVERFLOW
                    : SERIAL_SERVO_PORTING_OK;
            transfer.state = SERIAL_SERVO_IRQ_STATE_IDLE;
            return result;
        }

        /* 中断状态机报告错误，直接把错误码返回给上层。 */
        if (transfer.state == SERIAL_SERVO_IRQ_STATE_ERROR) {
            SerialServoPortingResult result = transfer.error;
            transfer.state = SERIAL_SERVO_IRQ_STATE_IDLE;
            return result;
        }

        /*
         * write_read() 没有协议层参与，因此接收结束用"收到过字节后空闲一小段时间"
         * 判断。这和协议无关，旧协议和 HX 都可以共用。
         */
        if (expect_rx != 0U &&
            transfer.state == SERIAL_SERVO_IRQ_STATE_RX &&
            transfer.rx_len > 0U &&
            serial_servo_porting_timeout_reached(transfer.last_rx_tick,
                            SERIAL_SERVO_PORTING_RX_IDLE_TIMEOUT_MS) != 0U) {
            __HAL_UART_DISABLE_IT(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_RXNE);
            transfer.state = SERIAL_SERVO_IRQ_STATE_DONE;
        }
    }

    /*
     * 超时兜底：
     * 如果中断没有推进到 DONE/ERROR，主动关中断并切回接收模式，
     * 避免一直卡在发送模式或一直开着中断。
     */
    serial_servo_porting_disable_uart_interrupts();
    serial_servo_porting_enter_rx_mode();
    transfer.state = SERIAL_SERVO_IRQ_STATE_IDLE;
    return SERIAL_SERVO_PORTING_ERR_TIMEOUT;
}

/**
 * @brief UART 中断处理函数
 *
 * 处理 RXNE / TXE / TC 三种中断，推进状态机。
 * 本层只收集原始字节，不判断 0x55/0xFF 帧头，也不校验 checksum。
 *
 * 重要：必须在真正的 USARTx_IRQHandler() 里调用本函数，中断发送才会推进。
 */
void serial_servo_porting_irq_handler(void)
{
    /*
     * RXNE 分支：
     * UART 收到 1 个字节时进入这里。
     * 本层只收集原始字节，不判断 0x55/0xFF 帧头，也不校验 checksum。
     */
    if (__HAL_UART_GET_FLAG(SERIAL_SERVO_PORTING_UART_HANDLE, UART_FLAG_RXNE) != RESET &&
        __HAL_UART_GET_IT_SOURCE(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_RXNE) != RESET) {
        uint8_t byte =
            (uint8_t)(SERIAL_SERVO_PORTING_UART_HANDLE->Instance->DR & 0xFFU);

        if (transfer.state == SERIAL_SERVO_IRQ_STATE_RX &&
            transfer.expect_rx != 0U &&
            transfer.rx != 0) {
            /* 接收缓冲区还有空间，就保存当前字节。 */
            if (transfer.rx_len < transfer.rx_max_len) {
                transfer.rx[transfer.rx_len] = byte;
                transfer.rx_len++;
            } else {
                /*
                 * 缓冲区满了仍然要读 DR。
                 * 这样可以清 RXNE，避免中断一直触发。
                 */
                transfer.rx_overflow = 1U;
            }
            transfer.last_rx_tick = HAL_GetTick();
        }
    }

    /*
     * TXE 分支：
     * TXE 表示发送数据寄存器为空，可以写入下一个字节。
     * 这里每进一次中断写 1 个字节。
     */
    if (__HAL_UART_GET_FLAG(SERIAL_SERVO_PORTING_UART_HANDLE, UART_FLAG_TXE) != RESET &&
        __HAL_UART_GET_IT_SOURCE(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_TXE) != RESET) {
        if (transfer.state == SERIAL_SERVO_IRQ_STATE_TX &&
            transfer.tx != 0 &&
            transfer.tx_index < transfer.tx_len) {
            /* 写 DR 后，UART 硬件会自动把这个字节移出去。 */
            SERIAL_SERVO_PORTING_UART_HANDLE->Instance->DR =
                transfer.tx[transfer.tx_index];
            transfer.tx_index++;

            /*
             * 所有字节都写入 DR 后，关闭 TXE。
             * 但此时最后一个字节可能还在移位寄存器里发送，
             * 所以要开启 TC 等它真正发送完成。
             */
            if (transfer.tx_index >= transfer.tx_len) {
                __HAL_UART_DISABLE_IT(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_TXE);
                transfer.state = SERIAL_SERVO_IRQ_STATE_WAIT_TC;
                __HAL_UART_ENABLE_IT(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_TC);
            }
        } else {
            /* 状态不对或 tx 指针异常，进入错误状态。 */
            __HAL_UART_DISABLE_IT(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_TXE);
            transfer.error = SERIAL_SERVO_PORTING_ERR_BAD_LENGTH;
            transfer.state = SERIAL_SERVO_IRQ_STATE_ERROR;
        }
    }

    /*
     * TC 分支：
     * TC 表示最后一个字节的停止位也已经发完。
     * 只有这个时候切回接收模式，才不会截断最后一个字节。
     */
    if (__HAL_UART_GET_FLAG(SERIAL_SERVO_PORTING_UART_HANDLE, UART_FLAG_TC) != RESET &&
        __HAL_UART_GET_IT_SOURCE(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_TC) != RESET) {
        __HAL_UART_DISABLE_IT(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_TC);
        __HAL_UART_CLEAR_FLAG(SERIAL_SERVO_PORTING_UART_HANDLE, UART_FLAG_TC);
        serial_servo_porting_enter_rx_mode();

        if (transfer.state == SERIAL_SERVO_IRQ_STATE_WAIT_TC) {
            if (transfer.expect_rx != 0U) {
                /*
                 * 如果这次是 write_read()，发送完成后进入 RX 状态，
                 * 开启 RXNE 中断等待舵机返回。
                 */
                transfer.rx_len = 0U;
                transfer.last_rx_tick = HAL_GetTick();
                transfer.state = SERIAL_SERVO_IRQ_STATE_RX;
                __HAL_UART_ENABLE_IT(SERIAL_SERVO_PORTING_UART_HANDLE, UART_IT_RXNE);
            } else {
                /* 如果只是 write()，发送完成就可以结束本次传输。 */
                transfer.state = SERIAL_SERVO_IRQ_STATE_DONE;
            }
        }
    }
}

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
    uint32_t timeout_ms)
{
    SerialServoPortingResult result;

    /* 参数检查：必须有待发送缓冲区，并且长度不能为 0。 */
    if (data == 0) {
        return SERIAL_SERVO_PORTING_ERR_NULL;
    }
    if (len == 0U) {
        return SERIAL_SERVO_PORTING_ERR_BAD_LENGTH;
    }
    if (timeout_ms == 0U) {
        timeout_ms = SERIAL_SERVO_PORTING_DEFAULT_TIMEOUT_MS;
    }

    /*
     * 启动一次只发送传输。
     * expect_rx=0 表示 TC 后直接 DONE，不进入 RX 状态。
     */
    result = serial_servo_porting_start_transfer(data, len, 0, 0U, 0U);
    if (result != SERIAL_SERVO_PORTING_OK) {
        return result;
    }

    /* 等待中断状态机完成或超时。 */
    return serial_servo_porting_wait_transfer_done(timeout_ms, 0U);
}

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
    uint32_t timeout_ms)
{
    SerialServoPortingResult result;

    /* write_read() 既需要发送缓冲区，也需要接收缓冲区和 rx_len 输出。 */
    if (tx == 0 || rx == 0 || rx_len == 0) {
        return SERIAL_SERVO_PORTING_ERR_NULL;
    }
    if (tx_len == 0U || rx_max_len == 0U) {
        return SERIAL_SERVO_PORTING_ERR_BAD_LENGTH;
    }
    if (timeout_ms == 0U) {
        timeout_ms = SERIAL_SERVO_PORTING_DEFAULT_TIMEOUT_MS;
    }

    /*
     * 启动发送后接收传输。
     * expect_rx=1 表示 TC 后进入 RX 状态并开启 RXNE。
     */
    *rx_len = 0U;
    result = serial_servo_porting_start_transfer(tx, tx_len, rx, rx_max_len, 1U);
    if (result != SERIAL_SERVO_PORTING_OK) {
        return result;
    }

    /* 等待接收完成或超时，并把实际接收长度返回给调用者。 */
    result = serial_servo_porting_wait_transfer_done(timeout_ms, 1U);
    *rx_len = transfer.rx_len;

    return result;
}

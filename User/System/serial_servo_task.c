#include "serial_servo_task.h"

#include "serial_servo_porting.h"
#include "serial_servo_protocol.h"
#include "packet_protocol.h"
#include "uart_porting.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "queue.h"
#include "semphr.h"

#include "log.h"

#ifndef SERIAL_SERVO_TASK_ENABLE_ACK_PACKET
#define SERIAL_SERVO_TASK_ENABLE_ACK_PACKET 1
#endif

/*
 * System 层实现说明：
 *
 * Protocol / Porting / Peripherals 三个底层互不依赖。
 * 本文件负责把它们串起来：
 * - Peripherals 提供 1..9 号舵机的 ID、协议类型、当前位置。
 * - Protocol 根据协议类型生成位置控制帧。
 * - Porting 把原始字节发送到总线。
 */

extern osMessageQueueId_t Serial_Servo_QueueHandle;
extern osSemaphoreId_t Get_Servo_SemaphoreHandle;

/**
 * @brief 把 Peripherals 层的协议类型转换成 Protocol 层协议类型
 * @param protocol Peripherals 层协议类型
 * @return Protocol 层协议类型
 */
static SerialServoProtocolType serial_servo_system_convert_protocol_type(
    SerialServoPeripheralsProtocol protocol)
{
    return (protocol == SERIAL_SERVO_PERIPHERALS_PROTOCOL_HX)
               ? SERIAL_SERVO_PROTOCOL_TYPE_HX
               : SERIAL_SERVO_PROTOCOL_TYPE_LEGACY;
}

/**
 * @brief 把 Peripherals 层错误码转换成 System 层错误码
 * @param result Peripherals 层错误码
 * @return System 层错误码
 *
 * 上层调用 System 接口时，只需要看 System 层统一返回值；
 * 不需要知道错误具体来自哪个底层模块的枚举定义。
 */
static SerialServoSystemResult serial_servo_system_from_peripherals_result(
    SerialServoPeripheralsResult result)
{
    return (result == SERIAL_SERVO_PERIPHERALS_OK)
               ? SERIAL_SERVO_SYSTEM_OK
               : SERIAL_SERVO_SYSTEM_ERR_PERIPHERAL;
}

/**
 * @brief 把 Protocol 层错误码转换成 System 层错误码
 * @param result Protocol 层错误码
 * @return System 层错误码
 */
static SerialServoSystemResult serial_servo_system_from_protocol_result(
    SerialServoProtocolResult result)
{
    return (result == SERIAL_SERVO_PROTOCOL_OK)
               ? SERIAL_SERVO_SYSTEM_OK
               : SERIAL_SERVO_SYSTEM_ERR_PROTOCOL;
}

/**
 * @brief 把 Porting 层错误码转换成 System 层错误码
 * @param result Porting 层错误码
 * @return System 层错误码
 */
static SerialServoSystemResult serial_servo_system_from_porting_result(
    SerialServoPortingResult result)
{
    return (result == SERIAL_SERVO_PORTING_OK)
               ? SERIAL_SERVO_SYSTEM_OK
               : SERIAL_SERVO_SYSTEM_ERR_PORTING;
}

/**
 * @brief 上位机发送的浮点数 -> 限幅/取整 -> uint16_t 参数
 * @param value 浮点数值
 * @param min 下限
 * @param max 上限
 * @return 转换后的 uint16_t 值
 *
 * +0.5f 表示四舍五入；如果你想直接截断，可以去掉 +0.5f。
 */
static uint16_t serial_servo_task_float_to_u16(float value, uint16_t min, uint16_t max)
{
    int32_t int_value;

    if (value < (float)min) {
        return min;
    }

    if (value > (float)max) {
        return max;
    }

    /* +0.5f 表示四舍五入；如果你想直接截断，可以去掉 +0.5f */
    int_value = (int32_t)(value + 0.5f);

    return (uint16_t)int_value;
}

/**
 * @brief 将协议层解析出的原始位置映射到统一逻辑范围 0..1000
 * @param protocol 舵机在 Peripherals 层记录的协议类型
 * @param raw_position Protocol 层解析出的原始位置
 * @return 统一后的逻辑位置
 *
 * Legacy 协议本身就是 0..1000。
 * HX 当前位置寄存器按 0..4095 映射到 0..1000 后再写入软件注册表。
 */
static uint16_t serial_servo_system_raw_position_to_logical(
    SerialServoPeripheralsProtocol protocol,
    int16_t raw_position)
{
    uint32_t logical_position;

    if (raw_position <= 0) {
        return 0U;
    }

    if (protocol == SERIAL_SERVO_PERIPHERALS_PROTOCOL_HX) {
        // 先把 raw_position 从 0..4095 映射到 0..1000，加上 2047UL 实现四舍五入。
        logical_position =
            (((uint32_t)raw_position * 1000UL) + 2047UL) / 4095UL;
        if (logical_position > 1000UL) {
            logical_position = 1000UL;
        }
        return (uint16_t)logical_position;
    }

    if (raw_position > 1000) {
        return 1000U;
    }

    return (uint16_t)raw_position;
}

/**
 * @brief 将软件注册表里的舵机实际位置打包发送给上位机
 * @param servo_no 逻辑舵机编号
 *
 * 数据内容为两个 float：
 * servo_state[0] = 逻辑舵机编号；
 * servo_state[1] = 软件注册表中的 actual_position。
 */
static void serial_servo_system_send_actual_position(uint8_t servo_no)
{
    SerialServoDevice device;
    float servo_state[2];
    uint8_t payload[2U * sizeof(float)];
    uint16_t payload_len = 0U;
    uint8_t frame[PACKET_PROTOCOL_MAX_CONTENT_LEN];
    uint16_t frame_len = 0U;
    PacketBuildResult result;

    if (serial_servo_peripherals_get(servo_no, &device) !=
        SERIAL_SERVO_PERIPHERALS_OK) {
        return;
    }

    servo_state[0] = (float)servo_no;
    servo_state[1] = (float)device.actual_position;

    result = packet_protocol_pack_float_array_le(
        servo_state,
        2U,
        payload,
        sizeof(payload),
        &payload_len);
    if (result != PACKET_BUILD_OK) {
        return;
    }

    result = packet_protocol_build_frame(
        PACKET_TX_TYPE_SERVO_STATE,
        payload,
        payload_len,
        frame,
        sizeof(frame),
        &frame_len);
    if (result != PACKET_BUILD_OK) {
        return;
    }

    uart_porting_write(frame, frame_len);
}

/**
 * @brief 初始化舵机系统
 *
 * 初始化顺序：
 * 1. Porting：关闭旧中断状态、清 UART 残留、切接收模式。
 * 2. Peripherals：建立 9 个舵机的软件设备表。
 *
 * Protocol 层没有运行时状态，不需要 init。
 */
#if SERIAL_SERVO_TASK_ENABLE_ACK_PACKET
/**
 * @brief 向上位机发送简单应答：PACKET_TX_TYPE_SERVO_STATE + 舵机/probe ID。
 *        不包含实际角度或位置信息，仅表示收到命令。
 * @param servo_id 逻辑舵机编号或 probe ID
 */
static void serial_servo_task_send_ack(uint8_t servo_id)
{
    float ack_data[1];
    uint8_t payload[sizeof(float)];
    uint16_t payload_len = 0U;
    uint8_t frame[PACKET_PROTOCOL_MAX_CONTENT_LEN];
    uint16_t frame_len = 0U;
    PacketBuildResult result;

    ack_data[0] = (float)servo_id;
    result = packet_protocol_pack_float_array_le(
        ack_data, 1U,
        payload, sizeof(payload), &payload_len);
    if (result != PACKET_BUILD_OK) {
        return;
    }

    result = packet_protocol_build_frame(
        PACKET_TX_TYPE_SERVO_STATE,
        payload, payload_len,
        frame, sizeof(frame), &frame_len);
    if (result == PACKET_BUILD_OK) {
        uart_porting_write(frame, frame_len);
    }
}
#endif /* SERIAL_SERVO_TASK_ENABLE_ACK_PACKET */

void serial_servo_system_init(void)
{
    serial_servo_porting_init();
    serial_servo_peripherals_init();
    serial_servo_system_set_position(1, 500U, 1000U);
    serial_servo_system_set_position(2, 700U, 1000U);
    serial_servo_system_set_position(3, 100U, 1000U);
    serial_servo_system_set_position(4, 200U, 1000U);
    serial_servo_system_set_position(5, 500U, 1000U);
    serial_servo_system_set_position(6, 700U, 1000U);
    serial_servo_system_set_position(7, 500U, 1000U);
    serial_servo_system_set_position(8, 493U, 1000U);
    serial_servo_system_set_position(9, 500U, 1000U);
}

/**
 * @brief 配置某个逻辑舵机的总线 ID 和协议类型
 * @param servo_no 逻辑舵机编号（1..9）
 * @param id 总线真实 ID
 * @param protocol 协议类型（旧协议或 HX）
 * @return 操作结果
 */
SerialServoSystemResult serial_servo_system_configure(
    uint8_t servo_no,
    uint8_t id,
    SerialServoPeripheralsProtocol protocol)
{
    return serial_servo_system_from_peripherals_result(
        serial_servo_peripherals_configure(servo_no, id, protocol));
}

/**
 * @brief 控制某个逻辑舵机运动到目标位置
 * @param servo_no 逻辑舵机编号（1..9）
 * @param position 目标位置（旧协议 0..1000，HX 协议 0..4095）
 * @param duration_ms 运动时间（ms）
 * @return 操作结果
 */
SerialServoSystemResult  serial_servo_system_set_position(
    uint8_t servo_no,
    uint16_t position,
    uint16_t duration_ms)
{
    SerialServoDevice device;
    SerialServoProtocolFrame frame;
    SerialServoPeripheralsResult peripheral_result;
    SerialServoProtocolResult protocol_result;
    SerialServoPortingResult porting_result;
    uint16_t actual_position = 0U;
    uint16_t hx_speed = 0U;

    /*
     * 第一步：问 Peripherals 层。
     *
     * Peripherals 层会做三件事：
     * - 检查 servo_no 是否在 1..9。
     * - 取出该舵机的总线 ID 和协议类型。
     * - 根据该舵机范围限幅 position，并计算 HX 速度。
     */
    peripheral_result = serial_servo_peripherals_prepare_position(
        servo_no,
        position,
        duration_ms,
        &device,
        &actual_position,
        &hx_speed);
    if (peripheral_result != SERIAL_SERVO_PERIPHERALS_OK) {
        return serial_servo_system_from_peripherals_result(peripheral_result);
    }
    // printf("servo_no=%d device.id=%d protocol=%d\r\n",
    //    servo_no, device.id, device.protocol);

    /*
     * 第二步：问 Protocol 层组帧。
     *
     * System 层只传入协议类型、总线 ID、目标位置和速度。
     * 旧协议/HX 协议具体 payload 怎么排布，由 Protocol 层内部处理。
     */
    protocol_result = serial_servo_protocol_build_set_position(
        serial_servo_system_convert_protocol_type(device.protocol),
        device.id,
        actual_position,
        duration_ms,
        hx_speed,
        &frame);
    if (protocol_result != SERIAL_SERVO_PROTOCOL_OK) {
        return serial_servo_system_from_protocol_result(protocol_result);
    }

    // printf("Serial Servo Task: ");
    // for (uint8_t i = 0; i < frame.len; i++) {
    //     printf("%02X ", frame.data[i]);
    // }
    // printf("\r\n");

    /*
     * 第三步：问 Porting 层发送。
     *
     * frame.data/frame.len 是 Protocol 层已经生成好的完整原始帧。
     * Porting 层只负责用 UART 中断把这些字节发出去。
     */
    porting_result = serial_servo_porting_write(
        frame.data,
        frame.len,
        SERIAL_SERVO_PORTING_DEFAULT_TIMEOUT_MS);
    if (porting_result != SERIAL_SERVO_PORTING_OK) {
        return serial_servo_system_from_porting_result(porting_result);
    }

    /*
     * 第四步：发送成功后更新软件当前位置。
     *
     * 这里不代表舵机已经物理到位，只表示控制命令已经成功发出；
     * 后续如果要确认真实位置，需要增加读取位置反馈。
     */
    (void)serial_servo_peripherals_commit_position(servo_no, actual_position);
    return SERIAL_SERVO_SYSTEM_OK;
}

/**
 * @brief 读取某个逻辑舵机的当前位置
 * @param servo_no 逻辑舵机编号，范围取决于 Peripherals 层配置，一般是 1..9
 * @param position_out 输出映射到 0..1000 的当前位置
 * @return System 层统一结果
 */
SerialServoSystemResult serial_servo_system_read_position(
    uint8_t servo_no,
    uint16_t *position_out)
{
    SerialServoDevice device;
    SerialServoProtocolFrame frame;
    SerialServoPeripheralsResult peripheral_result;
    SerialServoProtocolResult protocol_result;
    SerialServoPortingResult porting_result;
    uint8_t rx_buffer[SERIAL_SERVO_PROTOCOL_MAX_FRAME_LEN];
    uint16_t rx_len = 0U;
    int16_t raw_position = 0;

    if (position_out == 0) {
        return SERIAL_SERVO_SYSTEM_ERR_PROTOCOL;
    }

    /* 1. 从 Peripherals 层取出逻辑舵机对应的真实 ID 和协议类型。 */
    peripheral_result = serial_servo_peripherals_get(servo_no, &device);
    if (peripheral_result != SERIAL_SERVO_PERIPHERALS_OK) {
        return serial_servo_system_from_peripherals_result(peripheral_result);
    }

    /* 2. Protocol 层生成读取当前位置命令帧。 */
    protocol_result = serial_servo_protocol_build_read_position(
        serial_servo_system_convert_protocol_type(device.protocol),
        device.id,
        &frame);
    if (protocol_result != SERIAL_SERVO_PROTOCOL_OK) {
        return serial_servo_system_from_protocol_result(protocol_result);
    }

    printf("Read position: ");
    for (uint8_t i = 0; i < frame.len; i++) {
        printf("%02X ", frame.data[i]);
    }
    printf("\r\n");

    /* 3. Porting 层发送并接收舵机返回帧。 */
    porting_result = serial_servo_porting_write_read(
        frame.data,
        frame.len,
        rx_buffer,
        sizeof(rx_buffer),
        &rx_len,
        SERIAL_SERVO_PORTING_DEFAULT_TIMEOUT_MS);
    if (porting_result != SERIAL_SERVO_PORTING_OK) {
        return serial_servo_system_from_porting_result(porting_result);
    }

    printf("Read position rsp: ");
    for (uint16_t i = 0; i < rx_len; i++) {
        printf("%02X ", rx_buffer[i]);
    }
    printf("\r\n");

    /* 4. Protocol 层解析返回帧，提取当前位置。 */
    protocol_result = serial_servo_protocol_parse_position_response(
        serial_servo_system_convert_protocol_type(device.protocol),
        rx_buffer,
        rx_len,
        &raw_position);
    if (protocol_result != SERIAL_SERVO_PROTOCOL_OK) {
        return serial_servo_system_from_protocol_result(protocol_result);
    }

    *position_out =
        serial_servo_system_raw_position_to_logical(device.protocol,
                                                    raw_position);
    /*
    * 如果反馈位置和软件记录的目标位置只差 1，认为是映射/四舍五入误差，
    * 直接吸附到目标值，避免上位机看到 599/600 这种抖动。
    */
    if (abs((int)*position_out - (int)device.current_position) <= 1) {
        *position_out = device.current_position;
    }

    printf("servo_no=%d raw_position=%d logical_position=%d\r\n",
           servo_no, raw_position, *position_out);

    return SERIAL_SERVO_SYSTEM_OK;
}

/**
 * @brief 修改总线舵机的硬件 ID
 * @param servo_no 逻辑舵机编号（1..9）
 * @param new_id 新总线 ID（1..253）
 * @return 操作结果
 */
SerialServoSystemResult serial_servo_system_set_id(
    uint8_t servo_no,
    uint8_t new_id)
{
    SerialServoDevice device;
    SerialServoProtocolFrame frame;
    SerialServoPeripheralsResult peripheral_result;
    SerialServoProtocolResult protocol_result;
    SerialServoPortingResult porting_result;

    /*
     * 第一步：取出这个逻辑舵机当前配置。
     * 这里需要知道它当前的总线 ID 和协议类型。
     */
    peripheral_result = serial_servo_peripherals_get(servo_no, &device);
    if (peripheral_result != SERIAL_SERVO_PERIPHERALS_OK) {
        return serial_servo_system_from_peripherals_result(peripheral_result);
    }

    /*
     * 当前支持 legacy 和 HX 两种协议改 ID。
     * Protocol 层会根据 device.protocol 选择对应帧格式。
     */
    /* 第二步：Protocol 层生成"修改 ID"命令帧。 */
    protocol_result = serial_servo_protocol_build_set_id(
        serial_servo_system_convert_protocol_type(device.protocol),
        device.id,
        new_id,
        &frame);
    if (protocol_result != SERIAL_SERVO_PROTOCOL_OK) {
        return serial_servo_system_from_protocol_result(protocol_result);
    }

    printf("Serial Servo Task: ");
    for (uint8_t i = 0; i < frame.len; i++) {
        printf("%02X ", frame.data[i]);
    }
    printf("\r\n");

    /* 第三步：Porting 层通过中断方式发送这帧。 */
    porting_result = serial_servo_porting_write(
        frame.data,
        frame.len,
        SERIAL_SERVO_PORTING_DEFAULT_TIMEOUT_MS);
    if (porting_result != SERIAL_SERVO_PORTING_OK) {
        return serial_servo_system_from_porting_result(porting_result);
    }

    /*
     * 第四步：发送成功后，同步修改软件设备表里的总线 ID。
     * 这样后续控制这个 servo_no 时，会使用新的硬件 ID 组帧。
     */
    return serial_servo_system_from_peripherals_result(
        serial_servo_peripherals_set_id(servo_no, new_id));
}

/**
 * @brief 探测指定 ID 上是否有舵机在线（自动识别协议类型）
 * @param probe_id 要探测的舵机 ID（1..253）
 * @param id_out 输出舵机返回的 ID
 * @param found_type 输出该舵机的协议类型
 * @return 操作结果
 *
 * 先用 Legacy 协议探测，再用 HX 协议探测。
 * 哪种协议先应答，就说明该 ID 上的舵机是哪种协议。
 *
 * 每种协议发一条读 ID 指令：
 * - 收到有效应答 → OK，输出 id_out 和 found_type。
 * - 超时无应答 → 换下一种协议继续试。
 * - 解析失败（噪声干扰）→ 同协议重试一次。
 * 两种协议都无应答 → ERR_PORTING。
 */
SerialServoSystemResult serial_servo_system_read_id(
    uint8_t probe_id,
    uint8_t *id_out,
    SerialServoProtocolType *found_type)
{
    /* 按 HX → Legacy 顺序尝试，HX 优先被识别。 */
    static const SerialServoProtocolType protocols[] = {
        SERIAL_SERVO_PROTOCOL_TYPE_HX,
        SERIAL_SERVO_PROTOCOL_TYPE_LEGACY,
    };

    if (id_out == 0 || found_type == 0) {
        return SERIAL_SERVO_SYSTEM_ERR_PROTOCOL;
    }

    for (uint8_t p = 0U; p < 2U; p++) {
        SerialServoProtocolType type = protocols[p];
        SerialServoProtocolFrame frame;
        SerialServoProtocolResult protocol_result;
        SerialServoPortingResult porting_result;
        uint8_t rx_buffer[SERIAL_SERVO_PROTOCOL_MAX_FRAME_LEN];
        uint16_t rx_len;
        const char *type_name = (type == SERIAL_SERVO_PROTOCOL_TYPE_HX)
                                    ? "HX"
                                    : "Legacy";

        /* 第一步：生成当前协议的读 ID 帧。 */
        protocol_result = serial_servo_protocol_build_read_id(type, probe_id,
                                                              &frame);
        if (protocol_result != SERIAL_SERVO_PROTOCOL_OK) {
            continue;
        }

        // 输出协议帧。
        // printf("Read ID probe %s: ", type_name);
        // for (uint8_t i = 0; i < frame.len; i++) {
        //     printf("%02X ", frame.data[i]);
        // }
        // printf("\r\n");

        /* 第二步：发送并接收，同协议最多试两次。 */
        for (uint8_t attempt = 1U; attempt <= 2U; attempt++) {
            rx_len = 0U;

            porting_result = serial_servo_porting_write_read(
                frame.data, frame.len,
                rx_buffer, sizeof(rx_buffer), &rx_len,
                SERIAL_SERVO_PORTING_DEFAULT_TIMEOUT_MS);

            if (porting_result != SERIAL_SERVO_PORTING_OK) {
                /* 超时 = 当前协议无应答，换下一种协议。 */
                LOG_DEBUG("read id no response: probe=%u type=%s result=%d",
                        probe_id, type_name, porting_result);
                // printf("Read ID probe=%d (%s): no response\r\n",
                //        probe_id, type_name);
                break;
            }

            // 输出原始返回帧。
            // printf("Read ID rsp: ");
            // for (uint16_t i = 0; i < rx_len; i++) {
            //     printf("%02X ", rx_buffer[i]);
            // }
            // printf("\r\n");

            protocol_result = serial_servo_protocol_parse_id_response(
                type, rx_buffer, rx_len, id_out);
            if (protocol_result == SERIAL_SERVO_PROTOCOL_OK) {
                *found_type = type;
                LOG_INFO("read id found: probe=%u id=%u type=%s",
                        probe_id, *id_out, type_name);
                // printf("Read ID probe=%d: found, id=%d (%s)\r\n",
                //        probe_id, *id_out, type_name);
                return SERIAL_SERVO_SYSTEM_OK;
            }

            /* 解析失败可能是噪声干扰，重试一次。 */
            if (attempt < 2U) {
                LOG_WARN("read id parse failed: probe=%u type=%s attempt=%u rx_len=%u result=%d",
                        probe_id, type_name, attempt, rx_len, protocol_result);
                // printf("Read ID probe=%d (%s): parse fail, retry...\r\n",
                //        probe_id, type_name);
            }
        }
    }

    /* 两种协议都无应答。 */
    LOG_ERROR("read id not found: probe=%u", probe_id);
    // printf("Read ID probe=%d: not found\r\n", probe_id);
    return SERIAL_SERVO_SYSTEM_ERR_PORTING;
}

/**
 * @brief FreeRTOS 舵机任务入口
 * @param argument 任务参数（未使用）
 *
 * 任务启动后先初始化舵机系统，然后循环等待消息队列。
 * 支持四种命令：
 * - cmd=1：设置位置（params: cmd, servo_no, position, duration_ms）
 * - cmd=2：修改 ID（params: cmd, servo_no, new_id）
 * - cmd=3：探测舵机 ID（params: cmd, 0, probe_id）
 *   自动依次尝试 Legacy 和 HX，有应答则返回 ID 和协议类型
 * - cmd=4：读取当前位置（params: cmd, servo_no）
 */
void serial_servo_task_entry(void *argument)
{
    (void)argument;

    // 任务启动后先初始化舵机系统。
    serial_servo_system_init();
    // printf("[Serial Servo Task] Started\r\n");
    float params[5] = {0};
    uint32_t count = 0;
    uint32_t last_time = HAL_GetTick();
    uint32_t current_time = HAL_GetTick();

    for (;;) {
        // 阻塞等待上位机或其它任务投递舵机命令。
        // 没有命令时任务挂起，不占 CPU。

        if (xQueueReceive(Serial_Servo_QueueHandle, &params, portMAX_DELAY) == pdTRUE) {
            // 上位机发送的 4 字节 -> 还原成 float 数值 -> 限幅/取整 -> 转成 uint16_t 参数
            count++;
            if(count == 1) last_time = HAL_GetTick();
            current_time = HAL_GetTick();
            printf("time=%lu ms, count=%lu, interval=%lu ms\r\n",
                   current_time, count, current_time - last_time);
            uint8_t servo_cmd = (uint8_t)(params[0] + 0.5f);
            uint8_t servo_no = (uint8_t)(params[1] + 0.5f);
            switch (servo_cmd)
            {
                case SERIAL_SERVO_TASK_CMD_SET_POSITION:
                {
                    uint16_t position;
                    uint16_t duration_ms;

                    position = serial_servo_task_float_to_u16(params[2], 0U, 4095U);
                    duration_ms = serial_servo_task_float_to_u16(params[3], 0U, 65535U);
                    uint32_t time1 = HAL_GetTick();
                    SerialServoSystemResult result = serial_servo_system_set_position(servo_no, position, duration_ms);
                    if(result != SERIAL_SERVO_SYSTEM_OK)
                        LOG_ERROR("serial servo set position failed: servo=%u pos=%u duration=%u result=%d",
                                servo_no, position, duration_ms, result);
                    else 
                        LOG_INFO("serial servo set position ok: servo=%u pos=%u duration=%u",
                                servo_no, position, duration_ms);

#if SERIAL_SERVO_TASK_ENABLE_ACK_PACKET
                    serial_servo_task_send_ack(servo_no);
#endif

                    uint32_t time2 = HAL_GetTick();
                    // printf("time to set position: %lu ms\r\n", time2 - time1);
                    LOG_DEBUG("time to set position: %lu ms", time2 - time1);
                    
                    break;
                }
                case SERIAL_SERVO_TASK_CMD_SET_ID:
                {
                    uint8_t new_id;

                    new_id = (uint8_t)serial_servo_task_float_to_u16(params[2], 1U, 253U);

                    SerialServoSystemResult result = serial_servo_system_set_id(servo_no, new_id);
                    if(result != SERIAL_SERVO_SYSTEM_OK)
                        LOG_ERROR("serial servo set id failed: servo=%u new_id=%u result=%d", servo_no, new_id, result);
                    else
                        LOG_INFO("serial servo set id ok: servo=%u new_id=%u", servo_no, new_id);

#if SERIAL_SERVO_TASK_ENABLE_ACK_PACKET
                    serial_servo_task_send_ack(servo_no);
#endif

                    break;
                }
                case SERIAL_SERVO_TASK_CMD_READ_ID:
                {
                    uint8_t probe_id;
                    uint8_t read_back_id;
                    SerialServoProtocolType found_type;

                    probe_id = serial_servo_task_float_to_u16(params[1], 1U, 253U);

                    SerialServoSystemResult result = serial_servo_system_read_id(probe_id, &read_back_id,
                                                &found_type);
                    if(result != SERIAL_SERVO_SYSTEM_OK)
                        LOG_ERROR("serial servo read id failed: probe_id=%u result=%d", probe_id, result);
                    else
                        LOG_INFO("serial servo read id ok: probe_id=%u read_back_id=%u found_type=%u", probe_id, read_back_id, found_type);
                    
#if SERIAL_SERVO_TASK_ENABLE_ACK_PACKET
                    serial_servo_task_send_ack(servo_no);
#endif

                    break;
                }
                case SERIAL_SERVO_TASK_CMD_READ_POSITION:
                {
                    uint16_t position;

                    SerialServoSystemResult result = serial_servo_system_read_position(
                        servo_no,
                        &position);
                    if(result != SERIAL_SERVO_SYSTEM_OK) {
                        LOG_ERROR("serial servo read position failed: servo=%u result=%d",
                                  servo_no, result);
                    } else {
                        serial_servo_peripherals_update_actual_position(servo_no, position);
                        serial_servo_system_send_actual_position(servo_no);
                        LOG_INFO("serial servo read position ok: servo=%u position=%u",
                                 servo_no, position);
                    }

                    break;
                }
                default:
                    break;
            }
            last_time = current_time;
        }
    }
}

void serial_servo_get_task_entry(void *argument)
{
    (void)argument;

    for(;;)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

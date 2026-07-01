#include "serial_servo_protocol.h"

#include <string.h>

/**
 * @brief 取 16 位数值低字节
 * @param value 16 位数值
 * @return 低字节
 *
 * 两种舵机协议里的多字节参数都按小端序保存：
 * 低字节在前，高字节在后。
 */
static uint8_t serial_servo_protocol_low_byte(uint16_t value)
{
    return (uint8_t)(value & 0xFFU);
}

/**
 * @brief 取 16 位数值高字节
 * @param value 16 位数值
 * @return 高字节
 *
 * 用于和 serial_servo_protocol_low_byte() 组成小端 uint16_t。
 */
static uint8_t serial_servo_protocol_high_byte(uint16_t value)
{
    return (uint8_t)((value >> 8) & 0xFFU);
}

/**
 * @brief 把 value 限制到 low..high 范围
 * @param value 输入值
 * @param low 下限
 * @param high 上限
 * @return 限幅后的值
 *
 * Protocol 层做一次限幅，可以避免非法位置被编码成协议帧。
 * Peripherals 层也会做限幅，两层同时保护，最终发出的帧更稳。
 */
static uint16_t serial_servo_protocol_clamp_u16(uint16_t value, uint16_t low, uint16_t high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

/**
 * @brief 清空帧对象
 * @param frame 帧对象指针
 *
 * 把结构体整体清零，包含 data 缓冲区和 len/type 字段。
 */
void serial_servo_protocol_clear_frame(SerialServoProtocolFrame *frame)
{
    if (frame == 0) {
        return;
    }

    /* 把结构体整体清零，包含 data 缓冲区和 len/type 字段。 */
    memset(frame, 0, sizeof(*frame));
}

/**
 * @brief 计算 checksum
 * @param frame 帧字节数组
 * @param frame_len 帧总长度
 * @return checksum 值
 *
 * 两种协议都从 ID 字节开始累加，到 checksum 前一个字节结束。
 * 帧头和 checksum 本身不参与累加。
 */
uint8_t serial_servo_protocol_checksum(const uint8_t *frame, uint8_t frame_len)
{
    uint16_t sum = 0U;

    if (frame == 0 || frame_len < 6U) {
        return 0U;
    }

    /*
     * 两种协议都从 ID 字节开始累加，到 checksum 前一个字节结束。
     * 帧头和 checksum 本身不参与累加。
     */
    for (uint8_t i = 2U; i < (uint8_t)(frame_len - 1U); i++) {
        sum += frame[i];
    }

    return (uint8_t)(~sum);
}

/**
 * @brief 统一通用组帧函数
 * @param type 协议类型（旧协议或 HX）
 * @param id 总线舵机 ID
 * @param command 命令字节（旧协议 CMD / HX 协议 INST）
 * @param payload 命令参数区
 * @param payload_len 参数区长度
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * 旧协议帧头 0x55 0x55，Length = payload_len + 3。
 * HX 协议帧头 0xFF 0xFF，Length = payload_len + 2。
 * 统一接口，内部按协议类型区分长度规则和 payload 格式。
 */
SerialServoProtocolResult serial_servo_protocol_build_frame(
    SerialServoProtocolType type,
    uint8_t id,
    uint8_t command,
    const uint8_t *payload,
    uint8_t payload_len,
    SerialServoProtocolFrame *out)
{
    uint8_t header;
    uint8_t length_field;
    uint8_t frame_len;

    /*
     * out 是必须要写入的输出对象。
     * 如果 payload_len 大于 0，payload 也必须有效；
     * 如果 payload_len 等于 0，payload 可以为空。
     */
    if (out == 0 || (payload == 0 && payload_len > 0U)) {
        return SERIAL_SERVO_PROTOCOL_ERR_NULL;
    }

    /*
     * 这里把"同一个 command 字节"映射到两种协议的不同帧格式。
     * 旧协议和 HX 协议不是只有帧头不同，Length 字段含义也不同。
     */
    if (type == SERIAL_SERVO_PROTOCOL_TYPE_LEGACY) {
        header = SERIAL_SERVO_PROTOCOL_LEGACY_HEADER;
        length_field = (uint8_t)(payload_len + 3U);
    } else if (type == SERIAL_SERVO_PROTOCOL_TYPE_HX) {
        header = SERIAL_SERVO_PROTOCOL_HX_HEADER;
        length_field = (uint8_t)(payload_len + 2U);
    } else {
        return SERIAL_SERVO_PROTOCOL_ERR_BAD_ARGUMENT;
    }

    /*
     * 两种协议完整帧的总长度，在当前格式下都是：
     * 2 个帧头 + ID + LENGTH + COMMAND/INST + PAYLOAD + CHECKSUM
     * 也就是 payload_len + 6。
     */
    frame_len = (uint8_t)(payload_len + 6U);
    if (frame_len > SERIAL_SERVO_PROTOCOL_MAX_FRAME_LEN) {
        return SERIAL_SERVO_PROTOCOL_ERR_FRAME_TOO_LONG;
    }

    /*
     * 开始按总线传输顺序填充字节。
     * data[0] 和 data[1] 是两个相同帧头。
     */
    serial_servo_protocol_clear_frame(out);
    out->type = type;
    out->len = frame_len;
    out->data[0] = header;
    out->data[1] = header;
    out->data[2] = id;
    out->data[3] = length_field;
    out->data[4] = command;

    /* payload 从 data[5] 开始连续拷贝。 */
    if (payload_len > 0U) {
        memcpy(&out->data[5], payload, payload_len);
    }

    /*
     * checksum 必须最后计算。
     * 因为它依赖 ID、LENGTH、COMMAND 和 payload 的全部内容。
     */
    out->data[out->len - 1U] = serial_servo_protocol_checksum(out->data, out->len);
    return SERIAL_SERVO_PROTOCOL_OK;
}

/**
 * @brief HX 逻辑位置转寄存器原始位置
 * @param position 逻辑位置（0..1000）
 * @return 寄存器原始位置值
 */
uint16_t serial_servo_protocol_hx_logical_to_raw_position(uint16_t position)
{
    uint32_t raw;

    position = serial_servo_protocol_clamp_u16(position, 0U, 1000U);

    raw = (((uint32_t)position * 4095UL) + 500UL) / 1000UL;

    return (uint16_t)raw;
}

/**
 * @brief 生成旧协议设置位置命令帧
 * @param id 总线舵机 ID
 * @param position 目标位置（0..1000）
 * @param duration_ms 运动时间（ms）
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * 旧协议位置控制 payload 为 4 字节：
 * payload[0..1] = 目标位置，小端序，范围 0..1000；
 * payload[2..3] = 运动时间，小端序，单位 ms。
 */
static SerialServoProtocolResult serial_servo_protocol_build_legacy_set_position(
    uint8_t id,
    uint16_t position,
    uint16_t duration_ms,
    SerialServoProtocolFrame *out)
{
    uint8_t payload[4];

    position = serial_servo_protocol_clamp_u16(position, 0U, SERIAL_SERVO_LEGACY_POS_MAX);
    payload[0] = serial_servo_protocol_low_byte(position);
    payload[1] = serial_servo_protocol_high_byte(position);
    payload[2] = serial_servo_protocol_low_byte(duration_ms);
    payload[3] = serial_servo_protocol_high_byte(duration_ms);

    return serial_servo_protocol_build_frame(
        SERIAL_SERVO_PROTOCOL_TYPE_LEGACY,
        id,
        SERIAL_SERVO_LEGACY_CMD_MOVE_TIME_WRITE,
        payload,
        sizeof(payload),
        out);
}

/**
 * @brief 生成 HX 协议设置位置命令帧
 * @param id 总线舵机 ID
 * @param position 目标逻辑位置（0..1000）
 * @param hx_speed HX 速度值
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * HX 位置控制 payload 为 7 字节：
 * payload[0]    = 起始寄存器地址 0x2A（目标位置低字节寄存器）；
 * payload[1..2] = 目标位置原始值，小端序；
 * payload[3..4] = 保留字段，写 0；
 * payload[5..6] = 速度，小端序。
 */
static SerialServoProtocolResult serial_servo_protocol_build_hx_set_position(
    uint8_t id,
    uint16_t position,
    uint16_t hx_speed,
    SerialServoProtocolFrame *out)
{
    uint8_t payload[7];
    uint16_t raw_position =
        serial_servo_protocol_hx_logical_to_raw_position(position);

    payload[0] = SERIAL_SERVO_HX_REG_GOAL_POSITION_L;
    payload[1] = serial_servo_protocol_low_byte(raw_position);
    payload[2] = serial_servo_protocol_high_byte(raw_position);
    payload[3] = 0U;
    payload[4] = 0U;
    payload[5] = serial_servo_protocol_low_byte(hx_speed);
    payload[6] = serial_servo_protocol_high_byte(hx_speed);

    return serial_servo_protocol_build_frame(
        SERIAL_SERVO_PROTOCOL_TYPE_HX,
        id,
        SERIAL_SERVO_HX_INST_WRITE,
        payload,
        sizeof(payload),
        out);
}

/**
 * @brief 统一设置位置命令
 * @param type 协议类型（旧协议或 HX）
 * @param id 总线舵机 ID
 * @param position 目标位置（旧协议 0..1000，HX 协议 0..4095）
 * @param duration_ms 运动时间（旧协议直接写入帧，HX 由 Peripherals 层换算为速度）
 * @param hx_speed HX 速度参数（旧协议忽略此参数）
 * @param out 输出完整帧
 * @return 组帧结果
 */
SerialServoProtocolResult serial_servo_protocol_build_set_position(
    SerialServoProtocolType type,
    uint8_t id,
    uint16_t position,
    uint16_t duration_ms,
    uint16_t hx_speed,
    SerialServoProtocolFrame *out)
{
    if (type == SERIAL_SERVO_PROTOCOL_TYPE_LEGACY) {
        return serial_servo_protocol_build_legacy_set_position(
            id, position, duration_ms, out);
    }

    if (type == SERIAL_SERVO_PROTOCOL_TYPE_HX) {
        return serial_servo_protocol_build_hx_set_position(
            id, position, hx_speed, out);
    }

    return SERIAL_SERVO_PROTOCOL_ERR_BAD_ARGUMENT;
}

/**
 * @brief 生成旧协议修改 ID 命令帧
 * @param old_id 当前总线 ID
 * @param new_id 新总线 ID
 * @param out 输出完整帧
 * @return 组帧结果
 */
static SerialServoProtocolResult serial_servo_protocol_build_legacy_set_id(
    uint8_t old_id,
    uint8_t new_id,
    SerialServoProtocolFrame *out)
{
    return serial_servo_protocol_build_frame(
        SERIAL_SERVO_PROTOCOL_TYPE_LEGACY,
        old_id,
        SERIAL_SERVO_LEGACY_CMD_ID_WRITE,
        &new_id,
        1U,
        out);
}

/**
 * @brief 生成 HX 协议修改 ID 命令帧
 * @param old_id 当前总线 ID
 * @param new_id 新总线 ID
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * HX 协议修改 ID 的 payload 为 2 个字节：
 * payload[0] = 寄存器地址 5（ID 寄存器），payload[1] = new_id。
 */
static SerialServoProtocolResult serial_servo_protocol_build_hx_set_id(
    uint8_t old_id,
    uint8_t new_id,
    SerialServoProtocolFrame *out)
{
    uint8_t payload[2];

    payload[0] = SERIAL_SERVO_HX_REG_ID;
    payload[1] = new_id;

    return serial_servo_protocol_build_frame(
        SERIAL_SERVO_PROTOCOL_TYPE_HX,
        old_id,
        SERIAL_SERVO_HX_INST_WRITE,
        payload,
        sizeof(payload),
        out);
}

/**
 * @brief 修改总线舵机 ID
 * @param type 协议类型（旧协议或 HX）
 * @param old_id 当前总线 ID
 * @param new_id 新总线 ID（1..253）
 * @param out 输出完整帧
 * @return 组帧结果
 */
SerialServoProtocolResult serial_servo_protocol_build_set_id(
    SerialServoProtocolType type,
    uint8_t old_id,
    uint8_t new_id,
    SerialServoProtocolFrame *out)
{
    if (new_id > 253U || new_id < 1U) {
        return SERIAL_SERVO_PROTOCOL_ERR_BAD_ARGUMENT;
    }

    if (type == SERIAL_SERVO_PROTOCOL_TYPE_LEGACY) {
        return serial_servo_protocol_build_legacy_set_id(old_id, new_id, out);
    }

    if (type == SERIAL_SERVO_PROTOCOL_TYPE_HX) {
        return serial_servo_protocol_build_hx_set_id(old_id, new_id, out);
    }

    return SERIAL_SERVO_PROTOCOL_ERR_BAD_ARGUMENT;
}

/**
 * @brief 生成旧协议读取 ID 命令帧
 * @param id 目标舵机 ID（可用广播 254）
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * CMD=14，无参数，帧长 6 字节：
 * 0x55 0x55 | id | 03 | 0E | checksum
 */
static SerialServoProtocolResult serial_servo_protocol_build_legacy_read_id(
    uint8_t id,
    SerialServoProtocolFrame *out)
{
    return serial_servo_protocol_build_frame(
        SERIAL_SERVO_PROTOCOL_TYPE_LEGACY,
        id,
        SERIAL_SERVO_LEGACY_CMD_ID_READ,
        0,
        0U,
        out);
}

/**
 * @brief 生成 HX 协议读取 ID 命令帧
 * @param id 目标舵机 ID（可用广播 254）
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * INST=0x02，读寄存器 5 的 1 字节，帧长 8 字节：
 * 0xFF 0xFF | id | 04 | 02 | 05 | 01 | checksum
 */
static SerialServoProtocolResult serial_servo_protocol_build_hx_read_id(
    uint8_t id,
    SerialServoProtocolFrame *out)
{
    uint8_t payload[2];

    payload[0] = SERIAL_SERVO_HX_REG_ID;
    payload[1] = 1U;

    return serial_servo_protocol_build_frame(
        SERIAL_SERVO_PROTOCOL_TYPE_HX,
        id,
        SERIAL_SERVO_HX_INST_READ,
        payload,
        sizeof(payload),
        out);
}

/**
 * @brief 生成读取总线舵机 ID 命令帧
 * @param type 协议类型（旧协议或 HX）
 * @param id 目标舵机 ID（可用广播 254）
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * 旧协议 CMD=14，HX 协议 INST=0x02 读寄存器 5。
 */
SerialServoProtocolResult serial_servo_protocol_build_read_id(
    SerialServoProtocolType type,
    uint8_t id,
    SerialServoProtocolFrame *out)
{
    if (type == SERIAL_SERVO_PROTOCOL_TYPE_LEGACY) {
        return serial_servo_protocol_build_legacy_read_id(id, out);
    }

    if (type == SERIAL_SERVO_PROTOCOL_TYPE_HX) {
        return serial_servo_protocol_build_hx_read_id(id, out);
    }

    return SERIAL_SERVO_PROTOCOL_ERR_BAD_ARGUMENT;
}

/**
 * @brief 生成旧协议读取当前位置命令帧
 * @param id 目标舵机 ID
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * 旧协议读取当前位置没有附加参数，完整帧格式：
 * 0x55 0x55 | id | 0x03 | 0x1C | checksum
 */
static SerialServoProtocolResult serial_servo_protocol_build_legacy_read_position(
    uint8_t id,
    SerialServoProtocolFrame *out)
{
    return serial_servo_protocol_build_frame(
        SERIAL_SERVO_PROTOCOL_TYPE_LEGACY,
        id,
        SERIAL_SERVO_LEGACY_CMD_POS_READ,
        0,
        0U,
        out);
}

/**
 * @brief 生成 HX 协议读取当前位置命令帧
 * @param id 目标舵机 ID
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * HX 通过读寄存器指令读取当前位置：
 * payload[0] = 0x38，当前位置低字节寄存器；
 * payload[1] = 2，读取 2 字节。
 */
static SerialServoProtocolResult serial_servo_protocol_build_hx_read_position(
    uint8_t id,
    SerialServoProtocolFrame *out)
{
    uint8_t payload[2];

    payload[0] = SERIAL_SERVO_HX_REG_PRESENT_POSITION_L;
    payload[1] = 2U;

    return serial_servo_protocol_build_frame(
        SERIAL_SERVO_PROTOCOL_TYPE_HX,
        id,
        SERIAL_SERVO_HX_INST_READ,
        payload,
        sizeof(payload),
        out);
}

/**
 * @brief 生成读取总线舵机当前位置命令帧
 * @param type 协议类型（旧协议或 HX）
 * @param id 目标舵机 ID
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * 对外统一入口，内部根据协议类型选择旧协议 CMD=0x1C，
 * 或 HX 协议 INST=0x02 读 0x38 寄存器。
 */
SerialServoProtocolResult serial_servo_protocol_build_read_position(
    SerialServoProtocolType type,
    uint8_t id,
    SerialServoProtocolFrame *out)
{
    if (type == SERIAL_SERVO_PROTOCOL_TYPE_LEGACY) {
        return serial_servo_protocol_build_legacy_read_position(id, out);
    }

    if (type == SERIAL_SERVO_PROTOCOL_TYPE_HX) {
        return serial_servo_protocol_build_hx_read_position(id, out);
    }

    return SERIAL_SERVO_PROTOCOL_ERR_BAD_ARGUMENT;
}

/**
 * @brief 解析读 ID 返回帧，提取 ID 字节
 * @param type 协议类型（旧协议或 HX）
 * @param rx_data Porting 层接收到的原始字节
 * @param rx_len 接收字节数
 * @param id_out 输出解析出的舵机 ID
 * @return 解析结果
 *
 * 校验帧头 + checksum，通过后提取 ID 字节。
 * Legacy: 55 55 | ID | 03 | ID_value | CK → ID 在 rx[4]
 * HX:     FF FF | ID | 03 | ERROR | ID_value | CK → ID 在 rx[5]
 * 统一取 rx[rx_len - 2] 即 checksum 前一个字节，两种协议通用。
 */
SerialServoProtocolResult serial_servo_protocol_parse_id_response(
    SerialServoProtocolType type,
    const uint8_t *rx_data,
    uint16_t rx_len,
    uint8_t *id_out)
{
    uint8_t expected_header;
    uint8_t computed_ck;

    if (rx_data == 0 || id_out == 0) {
        return SERIAL_SERVO_PROTOCOL_ERR_NULL;
    }

    expected_header = (type == SERIAL_SERVO_PROTOCOL_TYPE_HX)
                          ? SERIAL_SERVO_PROTOCOL_HX_HEADER
                          : SERIAL_SERVO_PROTOCOL_LEGACY_HEADER;

    /* 帧长不足：Legacy 至少 6 字节，HX 至少 7 字节，统一以 6 为下限。 */
    if (rx_len < 6U) {
        return SERIAL_SERVO_PROTOCOL_ERR_PARSE_FAIL;
    }

    /* 校验帧头。 */
    if (rx_data[0] != expected_header || rx_data[1] != expected_header) {
        return SERIAL_SERVO_PROTOCOL_ERR_PARSE_FAIL;
    }

    /* 校验 checksum。 */
    computed_ck = serial_servo_protocol_checksum(rx_data, (uint8_t)rx_len);
    if (computed_ck != rx_data[rx_len - 1U]) {
        return SERIAL_SERVO_PROTOCOL_ERR_PARSE_FAIL;
    }

    /*
     * 提取 ID 字节：
     * 两种协议的返回帧中，单字节数据都在 checksum 前一个位置。
     */
    *id_out = rx_data[rx_len - 2U];

    return SERIAL_SERVO_PROTOCOL_OK;
}

/**
 * @brief 解析读取当前位置返回帧
 * @param type 协议类型（旧协议或 HX）
 * @param rx_data Porting 层接收到的原始字节
 * @param rx_len 接收字节数
 * @param position_out 输出解析出的当前位置
 * @return 解析结果
 *
 * 校验帧头、checksum 和返回帧关键字段后，按小端序提取位置。
 * Legacy: 55 55 | ID | 05 | 1C | POS_L | POS_H | CK
 * HX:     FF FF | ID | 04 | ERROR | POS_L | POS_H | CK
 */
SerialServoProtocolResult serial_servo_protocol_parse_position_response(
    SerialServoProtocolType type,
    const uint8_t *rx_data,
    uint16_t rx_len,
    int16_t *position_out)
{
    uint8_t expected_header;
    uint8_t computed_ck;
    uint16_t position_raw;

    if (rx_data == 0 || position_out == 0) {
        return SERIAL_SERVO_PROTOCOL_ERR_NULL;
    }

    if (type != SERIAL_SERVO_PROTOCOL_TYPE_LEGACY &&
        type != SERIAL_SERVO_PROTOCOL_TYPE_HX) {
        return SERIAL_SERVO_PROTOCOL_ERR_BAD_ARGUMENT;
    }

    expected_header = (type == SERIAL_SERVO_PROTOCOL_TYPE_HX)
                          ? SERIAL_SERVO_PROTOCOL_HX_HEADER
                          : SERIAL_SERVO_PROTOCOL_LEGACY_HEADER;

    if (rx_len < 8U) {
        return SERIAL_SERVO_PROTOCOL_ERR_PARSE_FAIL;
    }

    if (rx_data[0] != expected_header || rx_data[1] != expected_header) {
        return SERIAL_SERVO_PROTOCOL_ERR_PARSE_FAIL;
    }

    computed_ck = serial_servo_protocol_checksum(rx_data, (uint8_t)rx_len);
    if (computed_ck != rx_data[rx_len - 1U]) {
        return SERIAL_SERVO_PROTOCOL_ERR_PARSE_FAIL;
    }

    /* 校验返回帧固定字段，避免把其它读指令的应答误解析成位置。 */
    if (type == SERIAL_SERVO_PROTOCOL_TYPE_LEGACY) {
        if (rx_data[3] != 5U || rx_data[4] != SERIAL_SERVO_LEGACY_CMD_POS_READ) {
            return SERIAL_SERVO_PROTOCOL_ERR_PARSE_FAIL;
        }
    } else {
        if (rx_data[3] != 4U || rx_data[4] != 0U) {
            return SERIAL_SERVO_PROTOCOL_ERR_PARSE_FAIL;
        }
    }

    /* 位置数据为小端序：低字节在前，高字节在后。 */
    position_raw = (uint16_t)rx_data[5] | ((uint16_t)rx_data[6] << 8);
    *position_out = (int16_t)position_raw;

    return SERIAL_SERVO_PROTOCOL_OK;
}

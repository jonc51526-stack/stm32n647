#include "serial_servo_peripherals.h"

#include <string.h>

#include "log.h"

/*
 * 9 个舵机的软件设备表。
 *
 * 下标 0 对应逻辑舵机 1；
 * 下标 1 对应逻辑舵机 2；
 * ...
 * 下标 8 对应逻辑舵机 9。
 */
static SerialServoDevice servo_table[SERIAL_SERVO_PERIPHERALS_SERVO_COUNT];

/**
 * @brief 逻辑编号 1..9 转数组下标 0..8
 * @param servo_no 逻辑舵机编号（1..9）
 * @param index 输出数组下标（0..8）
 * @return 1 表示转换成功，0 表示失败
 *
 * 这样外部调用时可以用更直观的 servo_no=1..9，
 * 内部数组仍然使用 C 语言自然的 0..8 下标。
 */
static uint8_t serial_servo_peripherals_servo_no_to_index(uint8_t servo_no, uint8_t *index)
{
    if (index == 0) {
        return 0U;
    }
    if (servo_no == 0U || servo_no > SERIAL_SERVO_PERIPHERALS_SERVO_COUNT) {
        return 0U;
    }

    *index = (uint8_t)(servo_no - 1U);
    return 1U;
}

/**
 * @brief 把目标位置限制在当前舵机允许的范围内
 * @param value 输入位置值
 * @param low 下限
 * @param high 上限
 * @return 限幅后的位置值
 */
static uint16_t serial_servo_peripherals_clamp_position(uint16_t value, uint16_t low, uint16_t high)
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
 * @brief 计算两个 uint16_t 位置之间的绝对差值
 * @param a 位置 A
 * @param b 位置 B
 * @return 绝对差值
 */
static uint16_t serial_servo_peripherals_abs_diff_u16(uint16_t a, uint16_t b)
{
    return (a >= b) ? (uint16_t)(a - b) : (uint16_t)(b - a);
}

/**
 * @brief 计算 HX 舵机的速度参数
 * @param device 舵机设备对象指针
 * @param target_position 目标位置
 * @param duration_ms 运动时间（ms）
 * @return HX 速度值
 *
 * HX 协议设置位置时需要速度参数。
 * 当前沿用原工程思路：
 *   speed = abs(target - current) * 4096 / duration_ms
 *
 * 如果 duration_ms 为 0，无法做除法，就使用设备默认速度。
 */
static uint16_t serial_servo_peripherals_calculate_hx_speed(const SerialServoDevice *device,
                                   uint16_t target_position,
                                   uint16_t duration_ms)
{
    uint32_t speed;
    uint16_t diff;

    if (device == 0 || duration_ms == 0U) {
        return (device != 0) ? device->default_speed : 0U;
    }

    diff = serial_servo_peripherals_abs_diff_u16(target_position, device->current_position);
    speed = ((uint32_t)diff * 4096UL) / duration_ms;
    if (speed > 0xFFFFUL) {
        speed = 0xFFFFUL;
    }

    return (uint16_t)speed;
}

/**
 * @brief 初始化 10 个舵机
 *
 * 默认硬件配置：
 * - 逻辑舵机 1：HX 协议，总线 ID 默认 1，位置范围 0..4095。
 * - 逻辑舵机 2..10：旧协议，总线 ID 默认 2..10，位置范围 0..1000。
 */
void serial_servo_peripherals_init(void)
{
    /* 先清空整个设备表，保证所有字段都有确定初始值。 */
    memset(servo_table, 0, sizeof(servo_table));

    for (uint8_t i = 0U; i < SERIAL_SERVO_PERIPHERALS_SERVO_COUNT; i++) {
        /*
         * 默认配置：
         * - 下标 0,6,7,即逻辑舵机 1,7,8，为 HX。
         * - 其他逻辑舵机为旧协议。
         */
        servo_table[i].id = (uint8_t)(i + 1U);
        servo_table[i].protocol = (i == 0U || i == 6U || i == 7U)
                                      ? SERIAL_SERVO_PERIPHERALS_PROTOCOL_HX
                                      : SERIAL_SERVO_PERIPHERALS_PROTOCOL_LEGACY;
        servo_table[i].min_position = 0U;
        /*
         * 不同协议使用不同逻辑位置范围：
         * - HX:      0..1000
         * - 旧协议:  0..1000
         */
        servo_table[i].max_position =
            (servo_table[i].protocol == SERIAL_SERVO_PERIPHERALS_PROTOCOL_HX)
                ? SERIAL_SERVO_PERIPHERALS_HX_POS_MAX
                : SERIAL_SERVO_PERIPHERALS_LEGACY_POS_MAX;

        /*
         * 初始当前位置只是软件估计值。
         * 如果没有读取真实位置，第一次 HX 速度估算会基于这个值。
         */
        servo_table[i].current_position = 500U;
        servo_table[i].actual_position = 500U;
        servo_table[i].actual_position_valid = 0U; 
        servo_table[i].default_speed = 1000U;
    }

    LOG_INFO("serial servo peripherals initialized: count=%u",
             SERIAL_SERVO_PERIPHERALS_SERVO_COUNT);
}

/**
 * @brief 配置某个逻辑舵机
 * @param servo_no 逻辑编号（1..9）
 * @param id 总线 ID，也就是协议帧中的 ID 字节
 * @param protocol 协议类型（旧协议或 HX）
 * @return 操作结果
 *
 * 使用场景：
 * 如果实际硬件 ID 或协议类型和默认配置不同，可以在 system_init 后调用本函数修正。
 */
SerialServoPeripheralsResult serial_servo_peripherals_configure(
    uint8_t servo_no,
    uint8_t id,
    SerialServoPeripheralsProtocol protocol)
{
    uint8_t index;

    /* 检查逻辑舵机编号是否在 1..9 范围。 */
    if (serial_servo_peripherals_servo_no_to_index(servo_no, &index) == 0U) {
        return SERIAL_SERVO_PERIPHERALS_ERR_BAD_NO;
    }

    /* 只允许旧协议和 HX 两种类型，避免设备表写入非法枚举。 */
    if (protocol != SERIAL_SERVO_PERIPHERALS_PROTOCOL_LEGACY &&
        protocol != SERIAL_SERVO_PERIPHERALS_PROTOCOL_HX) {
        return SERIAL_SERVO_PERIPHERALS_ERR_BAD_TYPE;
    }

    /*
     * 更新这个逻辑舵机的总线 ID 和协议类型。
     * 协议类型变化后，位置范围也要同步变化。
     */
    servo_table[index].id = id;
    servo_table[index].protocol = protocol;
    servo_table[index].min_position = 0U;
    servo_table[index].max_position =
        (protocol == SERIAL_SERVO_PERIPHERALS_PROTOCOL_HX)
            ? SERIAL_SERVO_PERIPHERALS_HX_POS_MAX
            : SERIAL_SERVO_PERIPHERALS_LEGACY_POS_MAX;
    servo_table[index].current_position =
        serial_servo_peripherals_clamp_position(servo_table[index].current_position,
                       servo_table[index].min_position,
                       servo_table[index].max_position);

    LOG_INFO("servo configured: no=%u id=%u protocol=%u max=%u",
            servo_no,
            id,
            protocol,
            servo_table[index].max_position);

    return SERIAL_SERVO_PERIPHERALS_OK;
}

/**9）
 * @brief 读取某个逻辑舵机的配置
 * @param servo_no 逻辑编号（1..9）
 * @param out 输出设备对象拷贝
 * @return 操作结果
 *
 * out 会得到一份当前设备对象的拷贝。
 * 外部修改 out 不会直接修改设备表，避免误改内部状态。
 */
SerialServoPeripheralsResult serial_servo_peripherals_get(
    uint8_t servo_no,
    SerialServoDevice *out)
{
    uint8_t index;

    /* out 用于返回配置拷贝，不能为空。 */
    if (out == 0) {
        return SERIAL_SERVO_PERIPHERALS_ERR_NULL;
    }
    if (serial_servo_peripherals_servo_no_to_index(servo_no, &index) == 0U) {
        return SERIAL_SERVO_PERIPHERALS_ERR_BAD_NO;
    }

    /* 返回设备对象拷贝，不把内部数组指针暴露给外部。 */
    *out = servo_table[index];
    return SERIAL_SERVO_PERIPHERALS_OK;
}

/**
 * @brief 准备设置位置
 * @param servo_no 逻辑编号（1..9）
 * @param position 请求的目标位置
 * @param duration_ms 运动时间（ms）
 * @param device 输出舵机配置拷贝
 * @param actual_position 输出限幅后实际目标位置
 * @param hx_speed 输出 HX 速度估算结果
 * @return 操作结果
 *
 * 本函数只做设备状态相关处理：
 * - 获取该舵机的 ID 和协议类型。
 * - 根据该舵机范围对 position 限幅。
 * - 如果是 HX 舵机，根据当前位置和 duration_ms 估算速度。
 */
SerialServoPeripheralsResult serial_servo_peripherals_prepare_position(
    uint8_t servo_no,
    uint16_t position,
    uint16_t duration_ms,
    SerialServoDevice *device,
    uint16_t *actual_position,
    uint16_t *hx_speed)
{
    uint8_t index;
    uint16_t limited_position;

    /*
     * 三个输出参数都必须有效：
     * - device 返回舵机配置。
     * - actual_position 返回限幅后位置。
     * - hx_speed 返回 HX 速度估算结果。
     */
    if (device == 0 || actual_position == 0 || hx_speed == 0) {
        return SERIAL_SERVO_PERIPHERALS_ERR_NULL;
    }
    if (serial_servo_peripherals_servo_no_to_index(servo_no, &index) == 0U) {
        return SERIAL_SERVO_PERIPHERALS_ERR_BAD_NO;
    }

    /* 先按当前舵机类型对应的位置范围限幅。 */
    limited_position = serial_servo_peripherals_clamp_position(position,
                                      servo_table[index].min_position,
                                      servo_table[index].max_position);

    /*
     * 把当前配置和计算结果交给 System 层。
     * System 层再根据 device.protocol 决定用旧协议还是 HX 协议组帧。
     */
    *device = servo_table[index];
    *actual_position = limited_position;
    *hx_speed = serial_servo_peripherals_calculate_hx_speed(&servo_table[index],
                                   limited_position,
                                   duration_ms);

    return SERIAL_SERVO_PERIPHERALS_OK;
}

/**
 * @brief 命令发送成功后，提交本地当前位置
 * @param servo_no 逻辑编号（1..9）
 * @param position 已发送的目标位置
 * @return 操作结果
 *
 * 注意：
 * 本函数只更新软件记录，不会读取舵机真实反馈。
 * 如果后续需要闭环确认位置，需要增加读取位置流程。
 */
SerialServoPeripheralsResult serial_servo_peripherals_commit_position(
    uint8_t servo_no,
    uint16_t position)
{
    uint8_t index;

    if (serial_servo_peripherals_servo_no_to_index(servo_no, &index) == 0U) {
        return SERIAL_SERVO_PERIPHERALS_ERR_BAD_NO;
    }

    /*
     * 只更新软件记录位置。
     * 这里仍然限幅一次，避免外部传入越界值导致 current_position 不可信。
     */
    servo_table[index].current_position =
        serial_servo_peripherals_clamp_position(position,
                       servo_table[index].min_position,
                       servo_table[index].max_position);
    return SERIAL_SERVO_PERIPHERALS_OK;
}

/**
 * @brief 更新某个逻辑舵机的总线 ID
 * @param servo_no 逻辑编号（1..9）
 * @param id 新的总线 ID
 * @return 操作结果
 *
 * System 层在改 ID 命令发送成功后调用，让软件设备表和硬件舵机 ID 保持一致。
 */
SerialServoPeripheralsResult serial_servo_peripherals_set_id(
    uint8_t servo_no,
    uint8_t id)
{
    uint8_t index;

    if (serial_servo_peripherals_servo_no_to_index(servo_no, &index) == 0U) {
        return SERIAL_SERVO_PERIPHERALS_ERR_BAD_NO;
    }

    /* 修改软件设备表里的总线 ID。实际硬件 ID 修改由 Protocol+Porting 完成。 */
    uint8_t old_id = servo_table[index].id;
    servo_table[index].id = id;

    LOG_INFO("servo id updated: no=%u old=%u new=%u", servo_no, old_id, id);

    return SERIAL_SERVO_PERIPHERALS_OK;
}

/**
 * @brief 更新某个逻辑舵机的实际反馈位置
 * @param servo_no 逻辑舵机编号，范围为 1..SERIAL_SERVO_PERIPHERALS_SERVO_COUNT
 * @param actual_position 已经映射到统一逻辑范围内的实际位置，通常为 0..1000
 * @return 操作结果
 */
SerialServoPeripheralsResult serial_servo_peripherals_update_actual_position(
    uint8_t servo_no,
    uint16_t actual_position)
{
    uint8_t index;

    if (serial_servo_peripherals_servo_no_to_index(servo_no, &index) == 0U) {
        return SERIAL_SERVO_PERIPHERALS_ERR_BAD_NO;
    }

    actual_position = serial_servo_peripherals_clamp_position(
        actual_position,
        servo_table[index].min_position,
        servo_table[index].max_position);

    servo_table[index].actual_position = actual_position;
    servo_table[index].actual_position_valid = 1U;

    return SERIAL_SERVO_PERIPHERALS_OK;
}
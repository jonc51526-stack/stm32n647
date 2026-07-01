#ifndef USER_TEST_SERIAL_SERVO_TASK_H
#define USER_TEST_SERIAL_SERVO_TASK_H

#include "serial_servo_peripherals.h"
#include "serial_servo_protocol.h"

#include <stdint.h>

/*
 * 总线舵机 System 层。
 *
 * 本层是唯一同时调用 Protocol、Porting、Peripherals 的地方。
 * 三个底层互相不 include，也互相不调用。
 *
 * 当前只保留必要功能：
 * - 初始化舵机控制。
 * - 配置 1..9 号舵机的总线 ID 和协议类型。
 * - 控制某个舵机到目标位置。
 * - 对旧协议舵机写入新的硬件 ID。
 * - 读取某个舵机的当前位置。
 *
 * 推荐调用路径：
 * 上位机解析命令 -> 生成 SerialServoTaskCommand -> 投递到队列
 * -> serial_servo_task_entry() 取出命令 -> 调用 serial_servo_system_xxx()
 */

typedef enum {
    /* 操作成功。 */
    SERIAL_SERVO_SYSTEM_OK = 0,

    /* Peripherals 层返回错误，例如 servo_no 超出 1..9。 */
    SERIAL_SERVO_SYSTEM_ERR_PERIPHERAL = -1,

    /* Protocol 层组帧失败，例如协议类型非法或帧过长。 */
    SERIAL_SERVO_SYSTEM_ERR_PROTOCOL = -2,

    /* Porting 层发送失败，例如中断未接入导致超时。 */
    SERIAL_SERVO_SYSTEM_ERR_PORTING = -3,

    /* 当前功能不支持，例如尝试给 HX 舵机调用旧协议改 ID。 */
    SERIAL_SERVO_SYSTEM_ERR_UNSUPPORTED = -4,
} SerialServoSystemResult;

typedef enum {
    /* 配置某个逻辑舵机的总线 ID 和协议类型。 */
    SERIAL_SERVO_TASK_CMD_CONFIGURE = 0,

    /* 控制某个逻辑舵机运动到指定位置。 */
    SERIAL_SERVO_TASK_CMD_SET_POSITION,

    /* 修改总线舵机的硬件 ID。 */
    SERIAL_SERVO_TASK_CMD_SET_ID,

    /* 探测指定 ID 是否有舵机在线。 */
    SERIAL_SERVO_TASK_CMD_READ_ID,

    /* 读取某个逻辑舵机的当前位置。 */
    SERIAL_SERVO_TASK_CMD_READ_POSITION,
} SerialServoTaskCommandType;

/*
 * 舵机任务消息。
 *
 * 不同 type 使用的字段不同：
 *
 * CONFIGURE:
 *   servo_no / id / protocol 有效。
 *
 * SET_POSITION:
 *   servo_no / position / duration_ms 有效。
 *
 * SET_ID:
 *   servo_no / new_id 有效。
 *
 * READ_POSITION:
 *   servo_no 有效。
 */
typedef struct {
    SerialServoTaskCommandType type;
    uint8_t servo_no;
    uint8_t id;
    uint8_t new_id;
    SerialServoPeripheralsProtocol protocol;
    uint16_t position;
    uint16_t duration_ms;
} SerialServoTaskCommand;

void serial_servo_system_init(void);

SerialServoSystemResult serial_servo_system_configure(
    uint8_t servo_no,
    uint8_t id,
    SerialServoPeripheralsProtocol protocol);

SerialServoSystemResult serial_servo_system_set_position(
    uint8_t servo_no,
    uint16_t position,
    uint16_t duration_ms);

SerialServoSystemResult serial_servo_system_read_position(
    uint8_t servo_no,
    uint16_t *position_out);

SerialServoSystemResult serial_servo_system_set_id(
    uint8_t servo_no,
    uint8_t new_id);

SerialServoSystemResult serial_servo_system_read_id(
    uint8_t probe_id,
    uint8_t *id_out,
    SerialServoProtocolType *found_type);

void serial_servo_task_entry(void *argument);

void serial_servo_get_task_entry(void *argument);

#endif /* USER_TEST_SERIAL_SERVO_TASK_H */

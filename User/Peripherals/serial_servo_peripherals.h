#ifndef USER_TEST_SERIAL_SERVO_PERIPHERALS_H
#define USER_TEST_SERIAL_SERVO_PERIPHERALS_H

#include <stdint.h>


#define SERIAL_SERVO_PERIPHERALS_SERVO_COUNT     10U        // 逻辑编号 1..9，0 号不使用
#define SERIAL_SERVO_PERIPHERALS_LEGACY_POS_MAX  1000U      // 旧协议
#define SERIAL_SERVO_PERIPHERALS_HX_POS_MAX      1000U      // HX 协议

// Peripherals 层错误码
typedef enum {
    SERIAL_SERVO_PERIPHERALS_OK = 0,            // 正常
    SERIAL_SERVO_PERIPHERALS_ERR_NULL = -1,     // 输入参数为 NULL
    SERIAL_SERVO_PERIPHERALS_ERR_BAD_NO = -2,   // 逻辑编号错误
    SERIAL_SERVO_PERIPHERALS_ERR_BAD_TYPE = -3, // 协议类型错误
} SerialServoPeripheralsResult;

// 舵机协议类型
typedef enum {
    SERIAL_SERVO_PERIPHERALS_PROTOCOL_LEGACY = 0,   // 旧协议
    SERIAL_SERVO_PERIPHERALS_PROTOCOL_HX,           // HX 协议
} SerialServoPeripheralsProtocol;

// 逻辑舵机设备对象
typedef struct {
    uint8_t id;     // 协议帧中的 ID 字段
    SerialServoPeripheralsProtocol protocol;        // 舵机协议类型
    uint16_t min_position;      // 舵机允许的最小位置
    uint16_t max_position;      // 舵机允许的最大位置
    uint16_t current_position;      // 软件记录的当前位置，0..1000
    uint16_t actual_position;       // 舵机实际位置，统一映射到 0..1000
    uint8_t actual_position_valid;  // 舵机实际位置是否有效
    uint16_t default_speed;       // 舵机默认速度，0..1000
} SerialServoDevice;


void serial_servo_peripherals_init(void);

SerialServoPeripheralsResult serial_servo_peripherals_configure(
    uint8_t servo_no,
    uint8_t id,
    SerialServoPeripheralsProtocol protocol);

SerialServoPeripheralsResult serial_servo_peripherals_get(
    uint8_t servo_no,
    SerialServoDevice *out);

SerialServoPeripheralsResult serial_servo_peripherals_prepare_position(
    uint8_t servo_no,
    uint16_t position,
    uint16_t duration_ms,
    SerialServoDevice *device,
    uint16_t *actual_position,
    uint16_t *hx_speed);

SerialServoPeripheralsResult serial_servo_peripherals_commit_position(
    uint8_t servo_no,
    uint16_t position);

SerialServoPeripheralsResult serial_servo_peripherals_set_id(
    uint8_t servo_no,
    uint8_t id);

SerialServoPeripheralsResult serial_servo_peripherals_update_actual_position(
    uint8_t servo_no,
    uint16_t actual_position);

#endif /* USER_TEST_SERIAL_SERVO_PERIPHERALS_H */

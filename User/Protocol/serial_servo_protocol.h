#ifndef USER_TEST_SERIAL_SERVO_PROTOCOL_H
#define USER_TEST_SERIAL_SERVO_PROTOCOL_H

#include <stdint.h>

/*
 * 总线舵机 Protocol 层。
 *
 * 本层只负责"协议帧怎么生成"，不接触 UART/GPIO/RTOS，也不知道系统里有几个舵机。
 * 也就是说，本层的输入是"舵机 ID、协议类型、目标位置"等抽象参数；
 * 本层的输出是"可以直接发到串口总线上的一串字节"。
 *
 * 当前只保留控制位置和修改旧协议 ID 必须用到的内容：
 * - 统一通用组帧函数。
 * - 统一设置位置函数。
 * - 旧协议修改 ID 函数。
 *
 * 说明：
 * 旧协议里的 CMD 和 HX 协议里的 INST 都是"命令字节"，可以在代码里统一叫 command。
 * 但两种协议并不是只有帧头不同：
 * - 旧协议帧头是 0x55 0x55，Length = payload_len + 3。
 * - HX 协议帧头是 0xFF 0xFF，Length = payload_len + 2。
 * 所以可以统一函数接口，但内部仍然要按协议类型区分长度规则和 payload 格式。
 *
 * 本层不负责发送。
 * 发送由 Porting 层完成。
 */

/* 当前简化版最大帧长度。
 * 旧协议设置位置最长：2帧头 + ID + LEN + CMD + 4参数 + CHECKSUM = 10 字节。
 * HX 设置位置最长：2帧头 + ID + LEN + INST + 7参数 + CHECKSUM = 13 字节。
 * 这里留到 16 字节，足够当前必要功能使用。
 */
#define SERIAL_SERVO_PROTOCOL_MAX_FRAME_LEN      16U

/* 两种协议的固定帧头。 */
#define SERIAL_SERVO_PROTOCOL_LEGACY_HEADER      0x55U
#define SERIAL_SERVO_PROTOCOL_HX_HEADER          0xFFU

/* 两种协议对"逻辑位置"的常用范围。 */
#define SERIAL_SERVO_LEGACY_POS_MAX              1000U
#define SERIAL_SERVO_HX_POS_MAX                  1000U

/* Legacy 协议命令码。 */
#define SERIAL_SERVO_LEGACY_CMD_MOVE_TIME_WRITE  1U  /**< CMD=1：位置+时间控制，位置 0..1000，时间 0..30000ms */
#define SERIAL_SERVO_LEGACY_CMD_ID_WRITE         13U /**< CMD=13：修改硬件 ID，范围为 0..253，支持掉电保存 */
#define SERIAL_SERVO_LEGACY_CMD_ID_READ          14U /**< CMD=14：读取硬件 ID，返回单字节 ID 值 */
#define SERIAL_SERVO_LEGACY_CMD_POS_READ         28U /**< CMD=28 / 0x1C：读取当前位置，返回 2 字节位置值 */

/* HX 协议指令码。 */
#define SERIAL_SERVO_HX_INST_WRITE               0x03U /**< INST=0x03：写内存控制表，设置位置和修改 ID 都通过此指令 */
#define SERIAL_SERVO_HX_INST_READ                0x02U /**< INST=0x02：读内存控制表，读 ID 时读取寄存器 5 的 1 字节 */

/* HX 协议内存控制表寄存器地址。 */
#define SERIAL_SERVO_HX_REG_ID                   5U    /**< 寄存器 5：舵机 ID（1 字节） */
#define SERIAL_SERVO_HX_REG_GOAL_POSITION_L      42U   /**< 寄存器 0x2A：目标位置低字节（连续 2 字节，0..4095） */
#define SERIAL_SERVO_HX_REG_PRESENT_POSITION_L   56U   /**< 寄存器 0x38：当前位置低字节（连续 2 字节） */

/*
 * 协议类型。
 *
 * System 层会根据 Peripherals 层记录的舵机类型，把它转换成这个枚举，
 * 然后传给 Protocol 层生成对应格式的帧。
 */
typedef enum {
    SERIAL_SERVO_PROTOCOL_TYPE_LEGACY = 0,
    SERIAL_SERVO_PROTOCOL_TYPE_HX,
} SerialServoProtocolType;

/*
 * Protocol 层返回值。
 *
 * 这里不使用 HAL_StatusTypeDef，也不使用 System 层错误码，
 * 目的是让 Protocol 层保持独立。
 */
typedef enum {
    SERIAL_SERVO_PROTOCOL_OK = 0,
    SERIAL_SERVO_PROTOCOL_ERR_NULL = -1,
    SERIAL_SERVO_PROTOCOL_ERR_BAD_ARGUMENT = -2,
    SERIAL_SERVO_PROTOCOL_ERR_FRAME_TOO_LONG = -3,
    SERIAL_SERVO_PROTOCOL_ERR_PARSE_FAIL = -4,
} SerialServoProtocolResult;

/*
 * 完整发送帧。
 *
 * data:
 *   可以直接交给 Porting 层发送的原始字节。
 *
 * len:
 *   data 中有效字节数。
 *
 * type:
 *   记录这帧属于旧协议还是 HX 协议。当前发送时不强依赖它，
 *   但调试时可以直接知道这帧是按哪种协议生成的。
 */
typedef struct {
    SerialServoProtocolType type;
    uint8_t data[SERIAL_SERVO_PROTOCOL_MAX_FRAME_LEN];
    uint8_t len;
} SerialServoProtocolFrame;

/**
 * @brief 清空帧对象
 * @param frame 帧对象指针
 *
 * 每次重新组帧前先清空，避免上一次帧的残留字节影响调试观察。
 */
void serial_servo_protocol_clear_frame(SerialServoProtocolFrame *frame);

/**
 * @brief 计算 checksum
 * @param frame 帧字节数组
 * @param frame_len 帧总长度
 * @return checksum 值
 *
 * 旧协议和 HX 协议当前使用同一个计算方式：
 * 从 ID 字节开始累加，一直到 checksum 前一个字节，
 * 最后对累加和按位取反。
 */
uint8_t serial_servo_protocol_checksum(const uint8_t *frame, uint8_t frame_len);

/**
 * @brief 统一通用组帧函数
 * @param type 协议类型（旧协议或 HX）
 * @param id 总线舵机 ID
 * @param command 旧协议中对应 CMD，HX 协议中对应 INST
 * @param payload command 后面的参数区
 * @param payload_len 参数区长度
 * @param out 输出完整帧，成功后 out->data[0..out->len-1] 就是要发出去的内容
 * @return 组帧结果
 */
SerialServoProtocolResult serial_servo_protocol_build_frame(
    SerialServoProtocolType type,
    uint8_t id,
    uint8_t command,
    const uint8_t *payload,
    uint8_t payload_len,
    SerialServoProtocolFrame *out);

/**
 * @brief 统一设置位置命令
 * @param type 协议类型（旧协议或 HX）
 * @param id 总线舵机 ID
 * @param position 目标位置（旧协议 0..1000，HX 协议 0..4095）
 * @param duration_ms 运动时间（旧协议直接写入帧，HX 不直接入帧）
 * @param hx_speed HX 速度参数（旧协议忽略）
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * 注意：
 * System 层调用这个函数时不需要关心两种协议 payload 具体怎么排布。
 * 旧协议和 HX 协议的差异都封装在本函数内部。
 */
SerialServoProtocolResult serial_servo_protocol_build_set_position(
    SerialServoProtocolType type,
    uint8_t id,
    uint16_t position,
    uint16_t duration_ms,
    uint16_t hx_speed,
    SerialServoProtocolFrame *out);

/**
 * @brief 修改总线舵机 ID
 * @param type 协议类型（旧协议或 HX）
 * @param old_id 当前总线 ID
 * @param new_id 新总线 ID（1..253）
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * Protocol 层根据 type 生成 legacy 或 HX 改 ID 指令。
 */
SerialServoProtocolResult serial_servo_protocol_build_set_id(
    SerialServoProtocolType type,
    uint8_t old_id,
    uint8_t new_id,
    SerialServoProtocolFrame *out);

/**
 * @brief HX 逻辑位置转寄存器原始位置
 * @param position 逻辑位置（0..1000）
 * @return 寄存器原始位置值
 *
 * 公式来自原工程代码。
 */
uint16_t serial_servo_protocol_hx_logical_to_raw_position(uint16_t position);

/**
 * @brief 生成读取总线舵机 ID 命令帧
 * @param type 协议类型（旧协议或 HX）
 * @param id 目标舵机 ID（可用广播 254）
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * 旧协议 CMD=14，无参数，帧长 6 字节。
 * HX 协议 INST=0x02，读寄存器 5 的 1 字节，帧长 8 字节。
 */
SerialServoProtocolResult serial_servo_protocol_build_read_id(
    SerialServoProtocolType type,
    uint8_t id,
    SerialServoProtocolFrame *out);

/**
 * @brief 生成读取总线舵机当前位置命令帧
 * @param type 协议类型（旧协议或 HX）
 * @param id 目标舵机 ID
 * @param out 输出完整帧
 * @return 组帧结果
 *
 * 旧协议 CMD=28 / 0x1C，无参数。
 * HX 协议 INST=0x02，读取寄存器 0x38 开始的 2 字节当前位置。
 */
SerialServoProtocolResult serial_servo_protocol_build_read_position(
    SerialServoProtocolType type,
    uint8_t id,
    SerialServoProtocolFrame *out);

/**
 * @brief 解析读 ID 返回帧，提取 ID 字节
 * @param type 协议类型（旧协议或 HX）
 * @param rx_data Porting 层接收到的原始字节
 * @param rx_len 接收字节数
 * @param id_out 输出解析出的舵机 ID
 * @return 解析结果（校验帧头 + checksum 通过才返回 OK）
 *
 * Legacy 返回帧：55 55 | ID | 03 | ID_value | CK（6 字节）
 * HX 返回帧：    FF FF | ID | 03 | ERROR | ID_value | CK（7 字节）
 */
SerialServoProtocolResult serial_servo_protocol_parse_id_response(
    SerialServoProtocolType type,
    const uint8_t *rx_data,
    uint16_t rx_len,
    uint8_t *id_out);

/**
 * @brief 解析读取当前位置返回帧
 * @param type 协议类型（旧协议或 HX）
 * @param rx_data Porting 层接收到的原始字节
 * @param rx_len 接收字节数
 * @param position_out 输出解析出的当前位置
 * @return 解析结果
 *
 * 旧协议返回帧：55 55 | ID | 05 | 1C | POS_L | POS_H | CK
 * HX 返回帧：    FF FF | ID | 04 | ERROR | POS_L | POS_H | CK
 * 两种协议的位置值都按小端序解析。
 */
SerialServoProtocolResult serial_servo_protocol_parse_position_response(
    SerialServoProtocolType type,
    const uint8_t *rx_data,
    uint16_t rx_len,
    int16_t *position_out);

#endif /* USER_TEST_SERIAL_SERVO_PROTOCOL_H */

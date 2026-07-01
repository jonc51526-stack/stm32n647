#ifndef PACKET_PROTOCOL_H
#define PACKET_PROTOCOL_H

#include <stdint.h>

#define PACKET_PROTOCOL_MAX_CONTENT_LEN 255U
#define PACKET_PROTOCOL_RX_BUFFER_SIZE 255U

#pragma pack(1)
/**
 * @brief 上位机通信数据包帧结构
 */
typedef struct
{
    uint8_t start_byte1;    /**< 包头1，固定为0xAA */
    uint8_t start_byte2;    /**< 包头2，固定为0xBB */
    uint8_t cmd_or_type;    /**< 命令或数据包类型 */
    uint8_t length;         /**< 数据内容长度 */
    uint8_t content[PACKET_PROTOCOL_MAX_CONTENT_LEN];   /**< 数据内容，最大255字节 */
    uint8_t checksum;       /**< 校验和 */
} PacketRawFrame;
#pragma pack()

/**
 * @brief 枚举数据包解析控制器状态
 */
typedef enum
{
    PACKET_CONTROLLER_STATE_START_BYTE1 = 0,    /**< 等待包头1 */
    PACKET_CONTROLLER_STATE_START_BYTE2,        /**< 等待包头2 */
    PACKET_CONTROLLER_STATE_CMD,                /**< 等待命令类型 */
    PACKET_CONTROLLER_STATE_LENGTH,             /**< 等待数据长度 */
    PACKET_CONTROLLER_STATE_DATA,               /**< 等待数据内容 */
    PACKET_CONTROLLER_STATE_CHECKSUM,           /**< 等待校验和 */
} PacketControllerState;

/**
 * @brief 枚举接收数据包解析结果
 */
typedef enum {
    PACKET_PARSE_RESULT_IN_PROGRESS = 0,   /**< 还没有解析到完整数据包 */
    PACKET_PARSE_RESULT_OK,                /**< 成功解析出完整数据包 */
    PACKET_PARSE_RESULT_BAD_CMD,           /**< 命令非法 */
    PACKET_PARSE_RESULT_BAD_CHECKSUM,      /**< 校验失败 */
} PacketParseResult;

/**
 * @brief 枚举接收命令类型
 */
typedef enum
{
    PACKET_CMD_HEAD = 0x00,  /**< 包头命令，实际应用中不会单独使用 */
    PACKET_CMD_MOTOR,        /**< 电机控制命令 */
    PACKET_CMD_STEPPER,      /**< 步进电机控制命令 */
    PACKET_CMD_SET_PID,      /**< 设置PID参数命令 */
    PACKET_CMD_BUS_SERVO,    /**< 总线舵机控制命令 */
    PACKET_CMD_TUNE_STREAM,  /**< PID调参数据流开关命令 */
    PACKET_CMD_TUNE_RESET,   /**< PID调参复位命令 */
    PACKET_CMD_NONE,         /**< 无效命令，哨兵值 */
} PacketCmdType;

/**
 * @brief 数据包控制器结构体
 */
typedef struct
{
    PacketControllerState state;    /**< 当前状态 */
    PacketRawFrame frame;           /**< 当前接收的数据帧 */
    uint8_t rx_buffer_index;        /**< 当前接收数据缓存索引 */
    uint8_t rx_buffer_len;          /**< 当前接收数据缓存长度 */
    uint8_t rx_buffer[PACKET_PROTOCOL_RX_BUFFER_SIZE];  /**< 接收数据缓存 */
    uint8_t content_index;          /**< 数据内容索引 */
} PacketController;

/**
 * @brief 枚举构建数据包结果
 */
typedef enum {
    PACKET_BUILD_OK = 0,                /**< 成功 */
    PACKET_BUILD_ERR_NULL,              /**< 输入参数为NULL */
    PACKET_BUILD_ERR_TYPE,              /**< 无效的数据包类型 */
    PACKET_BUILD_ERR_PAYLOAD_TOO_LONG,  /**< 数据内容长度超过最大值 */
    PACKET_BUILD_ERR_OUT_TOO_SMALL,     /**< 输出缓冲区长度不足 */
} PacketBuildResult;

/**
 * @brief 枚举发送数据包类型
 */
typedef enum {
    PACKET_TX_TYPE_ACK = 0x80,      /**< ACK包，表示上位机命令已被正确接收和解析 */
    PACKET_TX_TYPE_ERROR,           /**< 错误包，表示上位机命令解析错误 */
    PACKET_TX_TYPE_MOTOR_STATE,     /**< 电机状态包，包含当前速度信息 */
    PACKET_TX_TYPE_STEPPER_STATE,   /**< 步进电机状态包 */
    PACKET_TX_TYPE_SERVO_STATE,     /**< 舵机状态包，包含当前ID和角度信息 */
    PACKET_TX_TYPE_NONE,            /**< 无效类型，哨兵值 */
} PacketTxType;

void packet_protocol_controller_init(PacketController *self);

void packet_protocol_controller_set_rx_buffer(PacketController *self, const uint8_t *data, uint16_t len);

PacketParseResult packet_protocol_parse_command(PacketController *self);

PacketBuildResult packet_protocol_pack_float_array_le(const float *values,
                                             uint16_t value_count,
                                             uint8_t *out_bytes,
                                             uint16_t out_bytes_size,
                                             uint16_t *out_bytes_len);

PacketBuildResult packet_protocol_build_frame(uint8_t cmd_or_type,
                                     const uint8_t *content,
                                     uint16_t content_length,
                                     uint8_t *out_frame,
                                     uint16_t out_frame_size,
                                     uint16_t *out_frame_len);

#endif /* PACKET_PROTOCOL_H */

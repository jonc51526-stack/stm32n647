#include "packet_protocol.h"

#include <stddef.h>
#include <string.h>

/**
 * @brief 初始化数据帧
 * @param frame 数据帧指针
 */
static void packet_protocol_raw_frame_init(PacketRawFrame *frame)
{
    // 固定帧头，清空上一帧留下的命令、长度、数据和校验值。
    frame->start_byte1 = 0xAA;
    frame->start_byte2 = 0xBB;
    frame->cmd_or_type = PACKET_CMD_NONE;
    frame->length = 0;
    memset(frame->content, 0, sizeof(frame->content));
    frame->checksum = 0;
}

/**
 * @brief 计算校验和
 * @param frame 数据帧指针
 * @return 校验和
 */
static uint8_t packet_protocol_calculate_checksum(const PacketRawFrame *frame)
{
    uint8_t checksum = 0;

    // 校验范围包含包头、命令、长度和全部有效数据内容。
    checksum += frame->start_byte1;
    checksum += frame->start_byte2;
    checksum += frame->cmd_or_type;
    checksum += frame->length;

    // checksum 是 uint8_t，累加溢出时会自然保留低 8 位。
    for (uint8_t i = 0; i < frame->length; i++) {
        checksum += frame->content[i];
    }

    return checksum;
}

/**
 * @brief 设置接收缓冲区
 *
 * @param self 控制器对象指针
 * @param data 接收缓冲区指针
 * @param len 接收缓冲区长度
 */
void packet_protocol_controller_set_rx_buffer(PacketController *self, const uint8_t *data, uint16_t len)
{
    if (self == NULL || data == NULL) {
        return;
    }

    // 限制本次输入长度，避免写出协议层接收缓存。
    if (len > PACKET_PROTOCOL_RX_BUFFER_SIZE) {
        len = PACKET_PROTOCOL_RX_BUFFER_SIZE;
    }

    // 只更新本次接收到的数据，状态机状态保留给连续解析使用。
    memcpy(self->rx_buffer, data, len);
    self->rx_buffer_len = (uint8_t)len;
    self->rx_buffer_index = 0;
}

/**
 * @brief 初始化数据包控制器
 * @param self 数据包控制器指针
 */
void packet_protocol_controller_init(PacketController *self)
{
    if (self == NULL) {
        return;
    }

    // 初始状态从等待第一个包头字节开始。
    self->state = PACKET_CONTROLLER_STATE_START_BYTE1;
    packet_protocol_raw_frame_init(&self->frame);
    self->rx_buffer_index = 0;
    self->rx_buffer_len = 0;
    self->content_index = 0;
    memset(self->rx_buffer, 0, sizeof(self->rx_buffer));
}

/**
 * @brief 解析接收缓冲区中的数据包
 * @param self 数据包控制器指针
 * @return 数据包解析结果
 */
PacketParseResult packet_protocol_parse_command(PacketController *self)
{
    if (self == NULL) {
        return PACKET_PARSE_RESULT_IN_PROGRESS;
    }

    // 从上一次未处理的位置继续推进状态机。
    uint8_t len = self->rx_buffer_len;
    for( ; self->rx_buffer_index < len; self->rx_buffer_index++)
    {
        switch(self->state)
        {

            case PACKET_CONTROLLER_STATE_START_BYTE1:
                // 等待第一个包头字节 0xAA。
                self->state = (self->rx_buffer[self->rx_buffer_index] == 0xAA)
                            ? PACKET_CONTROLLER_STATE_START_BYTE2
                            : PACKET_CONTROLLER_STATE_START_BYTE1;
                break;

            case PACKET_CONTROLLER_STATE_START_BYTE2:
                // 第二个包头必须是 0xBB，否则重新寻找包头。
                self->state = (self->rx_buffer[self->rx_buffer_index] == 0xBB)
                            ? PACKET_CONTROLLER_STATE_CMD
                            : PACKET_CONTROLLER_STATE_START_BYTE1;
                break;

            case PACKET_CONTROLLER_STATE_CMD:
                // 命令必须落在有效命令范围内，否则当前包无效。
                self->state = (self->rx_buffer[self->rx_buffer_index] < PACKET_CMD_NONE
                            && self->rx_buffer[self->rx_buffer_index] > PACKET_CMD_HEAD)
                            ? PACKET_CONTROLLER_STATE_LENGTH
                            : PACKET_CONTROLLER_STATE_START_BYTE1;
                if(self->state == PACKET_CONTROLLER_STATE_START_BYTE1)
                {
                    self->rx_buffer_index++;
                    return PACKET_PARSE_RESULT_BAD_CMD;
                }
                else
                {
                    self->frame.cmd_or_type = self->rx_buffer[self->rx_buffer_index];
                }
                break;

            case PACKET_CONTROLLER_STATE_LENGTH:
                // length 表示后续 content 的字节数，不包含 checksum。
                self->frame.length = self->rx_buffer[self->rx_buffer_index];
                self->state = (self->frame.length == 0)
                            ? PACKET_CONTROLLER_STATE_CHECKSUM
                            : PACKET_CONTROLLER_STATE_DATA;
                if(self->state == PACKET_CONTROLLER_STATE_DATA)
                {
                    self->content_index = 0;
                }
                break;

            case PACKET_CONTROLLER_STATE_DATA:
                // 逐字节保存 payload，直到达到 length 指定的长度。
                self->frame.content[self->content_index++] = self->rx_buffer[self->rx_buffer_index];
                if(self->content_index >= self->frame.length)
                {
                    self->state = PACKET_CONTROLLER_STATE_CHECKSUM;
                }
                break;

            case PACKET_CONTROLLER_STATE_CHECKSUM:
            {
                // 收到 checksum 后立即校验，成功则返回完整包结果。
                uint8_t expected_checksum = packet_protocol_calculate_checksum(&self->frame);
                uint8_t received_checksum = self->rx_buffer[self->rx_buffer_index];
                self->frame.checksum = received_checksum;
                self->rx_buffer_index++;
                // 当前包已经结束，下一次解析重新从包头开始。
                self->state = PACKET_CONTROLLER_STATE_START_BYTE1;
                if (expected_checksum == received_checksum) {
                    return PACKET_PARSE_RESULT_OK;
                }
                return PACKET_PARSE_RESULT_BAD_CHECKSUM;
            }
            
            default:
                self->state = PACKET_CONTROLLER_STATE_START_BYTE1;
                break;
        }
    }
    return PACKET_PARSE_RESULT_IN_PROGRESS;
}

/**
 * @brief 将浮点型数组按小端格式打包成字节数组
 * @param values 浮点数数组指针
 * @param value_count 数组元素个数
 * @param out_bytes 输出缓冲区
 * @param out_bytes_size 输出缓冲区大小
 * @param out_bytes_len 输出实际字节数
 * @return 构建数据结果
 */
PacketBuildResult packet_protocol_pack_float_array_le(const float *values,
                                             uint16_t value_count,
                                             uint8_t *out_bytes,
                                             uint16_t out_bytes_size,
                                             uint16_t *out_bytes_len)
{
    uint16_t bytes_len;

    if (out_bytes == NULL || out_bytes_len == NULL) {
        return PACKET_BUILD_ERR_NULL;
    }

    if (value_count > 0U && values == NULL) {
        return PACKET_BUILD_ERR_NULL;
    }

    bytes_len = value_count * sizeof(float);

    if (bytes_len > out_bytes_size) {
        return PACKET_BUILD_ERR_OUT_TOO_SMALL;
    }

    if (value_count > 0U) {
        memcpy(out_bytes, values, bytes_len);
    }

    *out_bytes_len = bytes_len;
    return PACKET_BUILD_OK;
}


static uint8_t packet_protocol_is_valid_tx_type(uint8_t type)
{
    return (type >= PACKET_TX_TYPE_ACK && type < PACKET_TX_TYPE_NONE);
}

/**
 * @brief 构建发送给上位机的数据包
 * @param cmd_or_type 命令或数据类型，发送方向通常使用 PacketTxType
 * @param content 数据内容指针，content_length 为 0 时可以为 NULL
 * @param content_length 数据内容字节数
 * @param out_frame 输出缓冲区，写入 AA BB type length content checksum
 * @param out_frame_size 输出缓冲区大小
 * @param out_frame_len 输出实际帧长度
 * @return 组帧结果
 */
PacketBuildResult packet_protocol_build_frame(uint8_t cmd_or_type,
                                     const uint8_t *content,
                                     uint16_t content_length,
                                     uint8_t *out_frame,
                                     uint16_t out_frame_size,
                                     uint16_t *out_frame_len)
{
    PacketRawFrame frame;
    uint16_t frame_len;

    if (out_frame == NULL || out_frame_len == NULL) {
        return PACKET_BUILD_ERR_NULL;
    }

    if (content_length > 0U && content == NULL) {
        return PACKET_BUILD_ERR_NULL;
    }

    if (!packet_protocol_is_valid_tx_type(cmd_or_type)) {
        return PACKET_BUILD_ERR_TYPE;
    }

    if (content_length > PACKET_PROTOCOL_MAX_CONTENT_LEN) {
        return PACKET_BUILD_ERR_PAYLOAD_TOO_LONG;
    }

    frame_len = (uint16_t)content_length + 5U;
    if (out_frame_size < frame_len) {
        return PACKET_BUILD_ERR_OUT_TOO_SMALL;
    }

    packet_protocol_raw_frame_init(&frame);
    frame.cmd_or_type = cmd_or_type;
    frame.length = (uint8_t)content_length;
    if (content_length > 0U) {
        memcpy(frame.content, content, content_length);
    }
    frame.checksum = packet_protocol_calculate_checksum(&frame);

    out_frame[0] = frame.start_byte1;
    out_frame[1] = frame.start_byte2;
    out_frame[2] = frame.cmd_or_type;
    out_frame[3] = frame.length;
    if (content_length > 0U) {
        memcpy(&out_frame[4], frame.content, content_length);
    }
    out_frame[4U + content_length] = frame.checksum;
    *out_frame_len = frame_len;

    return PACKET_BUILD_OK;
}

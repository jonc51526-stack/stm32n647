#include "command_protocol.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 函数名: command_protocol_trim_whitespace
 * 描述: 去除字符串前后的空白字符
 * 参数: str - 待处理的字符串
 */
static void command_protocol_trim_whitespace(char *str)
{
    if (str == NULL) {
        return;
    }

    int len = (int)strlen(str);

    while (len > 0 && isspace((unsigned char)str[len - 1])) {
        str[--len] = '\0';
    }

    char *start = str;
    while (isspace((unsigned char)*start)) {
        start++;
    }

    if (start != str) {
        memmove(str, start, strlen(start) + 1);
    }
}

/*
 * 函数名: command_protocol_parse_float_array
 * 描述: 解析逗号分隔的浮点数数组
 * 参数: str - 逗号分隔的数字字符串，如 "100.5,200.5,300,400"
 * 参数: out - 输出数组
 * 参数: max_count - 最大解析个数
 * 返回: 实际解析到的个数
 */
static int command_protocol_parse_float_array(const char *str, float *out, int max_count)
{
    if (str == NULL || out == NULL || max_count <= 0) {
        return 0;
    }

    int count = 0;
    char *end = (char *)str;

    while (count < max_count) {
        while (*end != '-' && *end != '+' && *end != '.' &&
               (*end < '0' || *end > '9') && *end != '\0') {
            end++;
        }
        if (*end == '\0') {
            break;
        }

        char *next = end;
        double val = strtod(end, &next);
        if (next == end) {
            break;
        }

        out[count++] = (float)val;
        end = next;
    }

    return count;
}

/*
 * 函数名: command_protocol_get_type
 * 描述: 根据命令名称获取对应的命令类型
 * 参数: cmd_name - 命令名称
 * 返回: CommandType 命令类型
 */
static CommandType command_protocol_get_type(const char *cmd_name)
{
    if (cmd_name == NULL) {
        return CMD_UNKNOWN;
    }

    if (strcmp(cmd_name, CMD_STR_MOTOR) == 0) {
        return CMD_MOTOR;
    }
    if (strcmp(cmd_name, CMD_STR_GET) == 0) {
        return CMD_GET_SENSOR;
    }
    if (strcmp(cmd_name, CMD_STR_DUMP) == 0) {
        return CMD_DUMP;
    }
    if (strcmp(cmd_name, CMD_STR_GRIPPER) == 0) {
        return CMD_GRIPPER;
    }
    if (strcmp(cmd_name, CMD_STR_STEPPER) == 0) {
        return CMD_STEPPER;
    }
    if (strcmp(cmd_name, CMD_STR_SET_PID) == 0) {
        return CMD_SET_PID;
    }

    return CMD_UNKNOWN;
}

/*
 * 函数名: command_protocol_parse
 * 描述: 解析上位机发送的命令字符串
 * 参数: line - 命令字符串，如 "MOTOR:100,200,300,400"
 * 参数: params - 输出参数数组（最大 PARAM_MAX 个 float）
 * 返回: CommandType 命令类型
 */
CommandType command_protocol_parse(const char *line, float *params)
{
    if (line == NULL || params == NULL) {
        return CMD_UNKNOWN;
    }
    // 复制一份字符串进行处理，避免修改原始字符串
    char buffer[64];
    strncpy(buffer, line, sizeof(buffer) - 1);
    buffer[sizeof(buffer) - 1] = '\0';

    // 去除字符串前后的空白字符
    command_protocol_trim_whitespace(buffer);
    if (strlen(buffer) < 2) {
        printf("Invalid command\n");
        return CMD_UNKNOWN;
    }

    // 查找冒号位置，分离命令名和参数
    char *colon = strchr(buffer, ':');
    if (colon == NULL) {
        printf("[ERR] Missing colon: %s\n", buffer);
        return CMD_UNKNOWN;
    }

    // 将冒号替换为字符串结束符，分离命令名和参数部分
    *colon = '\0';
    char *cmd_name = buffer;
    char *args = colon + 1;
    // 去除命令名和参数部分的空白字符
    command_protocol_trim_whitespace(cmd_name);
    command_protocol_trim_whitespace(args);

    // 初始化输出参数数组
    memset(params, 0, sizeof(float) * PARAM_MAX);

    // 获取命令类型
    CommandType type = command_protocol_get_type(cmd_name);

    switch (type) {
    case CMD_MOTOR:
        if (command_protocol_parse_float_array(args, params, PARAM_MAX) == 4) {
            return CMD_MOTOR;
        }
        printf("[ERR] Invalid MOTOR command parameters: %s\n", args);
        return CMD_UNKNOWN;

    case CMD_GET_SENSOR:
        return CMD_GET_SENSOR;

    case CMD_DUMP:
        return CMD_DUMP;

    case CMD_GRIPPER:
        if (command_protocol_parse_float_array(args, params, PARAM_MAX) >= 1) {
            return CMD_GRIPPER;
        }
        printf("[ERR] Invalid GRIPPER command parameters: %s\n", args);
        return CMD_UNKNOWN;

    case CMD_STEPPER:
        if (command_protocol_parse_float_array(args, params, 1) == 1) {
            return CMD_STEPPER;
        }
        printf("[ERR] Invalid STEPPER command parameters: %s\n", args);
        return CMD_UNKNOWN;

    case CMD_SET_PID:
        if (command_protocol_parse_float_array(args, params, PARAM_MAX) == 4) {
            return CMD_SET_PID;
        }
        printf("[ERR] Invalid SET_PID command parameters: %s\n", args);
        return CMD_UNKNOWN;

    default:
        printf("[ERR] Invalid command: %s\n", args);
        return CMD_UNKNOWN;
    }
}

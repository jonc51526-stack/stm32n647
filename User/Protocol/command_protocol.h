#ifndef COMMAND_PROTOCOL_H
#define COMMAND_PROTOCOL_H

#define PARAM_MAX 5

#define CMD_STR_MOTOR   "MOTOR"
#define CMD_STR_GET     "GET"
#define CMD_STR_DUMP    "DUMP"
#define CMD_STR_GRIPPER "GRIPPER"
#define CMD_STR_STEPPER "STEPPER"
#define CMD_STR_SET_PID "SET_PID"

typedef enum {
    CMD_UNKNOWN = 0,        // 未定义命令
    CMD_MOTOR,              // 电机控制命令
    CMD_GET_SENSOR,         // 获取传感器数据命令
    CMD_DUMP,               // 数据转储命令
    CMD_GRIPPER,            // 抓取器控制命令
    CMD_STEPPER,            // 步进电机控制命令
    CMD_SET_PID,            // 设置PID参数命令
} CommandType;

CommandType command_protocol_parse(const char *line, float *params);

#endif /* COMMAND_PROTOCOL_H */

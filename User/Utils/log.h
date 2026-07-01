#ifndef USER_LOG_H
#define USER_LOG_H

#include "SEGGER_RTT.h"

#ifndef LOG_RTT_BUFFER_INDEX
  #define LOG_RTT_BUFFER_INDEX  (0u)
#endif

#define LOG_LEVEL_DEBUG  (0u)
#define LOG_LEVEL_INFO   (1u)
#define LOG_LEVEL_WARN   (2u)
#define LOG_LEVEL_ERROR  (3u)

#define LOG_COLOR(level) \
  (((level) == LOG_LEVEL_DEBUG) ? RTT_CTRL_TEXT_CYAN : \
   ((level) == LOG_LEVEL_INFO)  ? RTT_CTRL_TEXT_GREEN : \
   ((level) == LOG_LEVEL_WARN)  ? RTT_CTRL_TEXT_YELLOW : \
   ((level) == LOG_LEVEL_ERROR) ? RTT_CTRL_TEXT_RED : \
                                  RTT_CTRL_RESET)

#define LOG_LEVEL_NAME(level) \
  (((level) == LOG_LEVEL_DEBUG) ? "DEBUG" : \
   ((level) == LOG_LEVEL_INFO)  ? "INFO" : \
   ((level) == LOG_LEVEL_WARN)  ? "WARN" : \
   ((level) == LOG_LEVEL_ERROR) ? "ERROR" : \
                                  "UNKNOWN")

#define LOG_TERMINAL(level) \
  (((level) == LOG_LEVEL_DEBUG) ? 1u : \
   ((level) == LOG_LEVEL_INFO)  ? 2u : \
   ((level) == LOG_LEVEL_WARN)  ? 3u : \
   ((level) == LOG_LEVEL_ERROR) ? 4u : \
                                  0u)

#define LOG_PRINT(level, fmt, ...) do { \
    SEGGER_RTT_SetTerminal((unsigned char)LOG_TERMINAL(level)); \
    SEGGER_RTT_printf(LOG_RTT_BUFFER_INDEX, "%s[%s] " fmt "%s\r\n", \
                      LOG_COLOR(level), \
                      LOG_LEVEL_NAME(level), \
                      ##__VA_ARGS__, \
                      RTT_CTRL_RESET); \
    SEGGER_RTT_SetTerminal(0u); \
  } while (0)

#define LOG_DEBUG(fmt, ...)  LOG_PRINT(LOG_LEVEL_DEBUG, fmt, ##__VA_ARGS__)
#define LOG_INFO(fmt, ...)   LOG_PRINT(LOG_LEVEL_INFO,  fmt, ##__VA_ARGS__)
#define LOG_WARN(fmt, ...)   LOG_PRINT(LOG_LEVEL_WARN,  fmt, ##__VA_ARGS__)
#define LOG_ERROR(fmt, ...)  LOG_PRINT(LOG_LEVEL_ERROR, fmt, ##__VA_ARGS__)

#endif

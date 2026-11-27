#ifndef __DEBUG_H__
#define __DEBUG_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    DEBUG_LEVEL_NONE    = 0,
    DEBUG_LEVEL_ERROR   = 1,
    DEBUG_LEVEL_WARN    = 2,
    DEBUG_LEVEL_INFO    = 3,
    DEBUG_LEVEL_DEBUG   = 4,
    DEBUG_LEVEL_VERBOSE = 5,
} Debug_Level;

#define DBG_ERROR(tag, fmt, ...) \
    Debug_Log(DEBUG_LEVEL_ERROR, tag, "ERR", fmt, ##__VA_ARGS__)

#define DBG_WARN(tag, fmt, ...) \
    Debug_Log(DEBUG_LEVEL_WARN, tag, "WRN", fmt, ##__VA_ARGS__)

#define DBG_INFO(tag, fmt, ...) \
    Debug_Log(DEBUG_LEVEL_INFO, tag, "INF", fmt, ##__VA_ARGS__)

#define DBG_DEBUG(tag, fmt, ...) \
    Debug_Log(DEBUG_LEVEL_DEBUG, tag, "DBG", fmt, ##__VA_ARGS__)

#define DBG_VERBOSE(tag, fmt, ...) \
    Debug_Log(DEBUG_LEVEL_VERBOSE, tag, "VRB", fmt, ##__VA_ARGS__)

#define DBG_ERROR_IF(cond, tag, fmt, ...)   do { if (cond) DBG_ERROR(tag, fmt, ##__VA_ARGS__); } while(0)
#define DBG_WARN_IF(cond, tag, fmt, ...)    do { if (cond) DBG_WARN(tag, fmt, ##__VA_ARGS__); } while(0)
#define DBG_INFO_IF(cond, tag, fmt, ...)    do { if (cond) DBG_INFO(tag, fmt, ##__VA_ARGS__); } while(0)

#define DBG_ASSERT(cond, tag, msg) \
    do { \
        if (!(cond)) { \
            DBG_ERROR(tag, "ASSERT FAILED: %s | %s:%d", msg, __FILE__, __LINE__); \
            Error_Handler(); \
        } \
    } while(0)

#define DBG_ASSERT_RET(cond, tag, msg, err_ret) \
    do { \
        if (!(cond)) { \
            DBG_ERROR(tag, "ASSERT FAILED: %s | %s:%d", msg, __FILE__, __LINE__); \
            return (err_ret); \
        } \
    } while(0)

#define TAG_MAIN        "MAIN"
#define TAG_SYSTEM      "SYSCLK"
#define TAG_GPIO        "GPIO"
#define TAG_USART       "USART"
#define TAG_I2C         "I2C"
#define TAG_TIM         "TIM"
#define TAG_MOTOR       "MOTOR"
#define TAG_MPU         "MPU9250"
#define TAG_AHRS        "AHRS"
#define TAG_CHASSIS     "CHASSIS"
#define TAG_PID         "PID"
#define TAG_CMD         "CMD"

void Debug_Init(Debug_Level level);

void Debug_SetLevel(Debug_Level level);

Debug_Level Debug_GetLevel(void);

const char *Debug_LevelName(Debug_Level level);

void Debug_Log(Debug_Level level, const char *tag, const char *type_str,
               const char *fmt, ...);

void Debug_PrintSysInfo(void);

bool Debug_ParseCommand(const char *cmd);

void Debug_BlinkError(uint8_t count, uint16_t period_ms);

#ifdef __cplusplus
}
#endif

#endif

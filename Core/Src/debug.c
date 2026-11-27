#include "debug.h"
#include "uart_io.h"
#include "gpio.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

static Debug_Level g_debug_level = DEBUG_LEVEL_INFO;

void Debug_Init(Debug_Level level)
{
    g_debug_level = level;
    UART_IO_Printf("\r\n========================================\r\n");
    UART_IO_Printf("  DEBUG SYSTEM INITIALIZED\r\n");
    UART_IO_Printf("  Level: %s (%d)\r\n", Debug_LevelName(level), (int)level);
    UART_IO_Printf("  Levels: NONE(0) ERR(1) WARN(2) INFO(3) DEBUG(4) VERBOSE(5)\r\n");
    UART_IO_Printf("  CMD: DEBUG,<0-5>  to change level\r\n");
    UART_IO_Printf("========================================\r\n\r\n");
}

void Debug_SetLevel(Debug_Level level)
{
    g_debug_level = level;

    UART_IO_Printf("\r\n[DEBUG] Level changed to: %s (%d)\r\n",
                   Debug_LevelName(level), (int)level);
}

Debug_Level Debug_GetLevel(void)
{
    return g_debug_level;
}

const char *Debug_LevelName(Debug_Level level)
{
    switch (level) {
        case DEBUG_LEVEL_NONE:    return "NONE";
        case DEBUG_LEVEL_ERROR:   return "ERROR";
        case DEBUG_LEVEL_WARN:    return "WARN";
        case DEBUG_LEVEL_INFO:    return "INFO";
        case DEBUG_LEVEL_DEBUG:   return "DEBUG";
        case DEBUG_LEVEL_VERBOSE: return "VERBOSE";
        default:                  return "???";
    }
}

void Debug_Log(Debug_Level level, const char *tag, const char *type_str,
               const char *fmt, ...)
{
    if (level > g_debug_level) return;
    if (g_debug_level == DEBUG_LEVEL_NONE) return;

    uint32_t tick = HAL_GetTick();

    UART_IO_Printf("[%8lu] %-8s %-3s ", (unsigned long)tick, tag, type_str);

    va_list args;
    va_start(args, fmt);
    static char msg_buf[256];
    vsnprintf(msg_buf, sizeof(msg_buf), fmt, args);
    va_end(args);
    UART_IO_Print(msg_buf);
    UART_IO_Print("\r\n");
}

void Debug_PrintSysInfo(void)
{
    UART_IO_Printf("\r\n========== SYSTEM INFO ==========\r\n");
    UART_IO_Printf("  Tick:      %lu ms\r\n", (unsigned long)HAL_GetTick());
    UART_IO_Printf("  SysClock:  %lu Hz\r\n", (unsigned long)HAL_RCC_GetSysClockFreq());
    UART_IO_Printf("  HCLK:      %lu Hz\r\n", (unsigned long)HAL_RCC_GetHCLKFreq());
    UART_IO_Printf("  PCLK1:     %lu Hz\r\n", (unsigned long)HAL_RCC_GetPCLK1Freq());
    UART_IO_Printf("  PCLK2:     %lu Hz\r\n", (unsigned long)HAL_RCC_GetPCLK2Freq());
    UART_IO_Printf("  Debug Lvl: %s (%d)\r\n", Debug_LevelName(g_debug_level), (int)g_debug_level);
    UART_IO_Printf("==================================\r\n");
}

bool Debug_ParseCommand(const char *cmd)
{

    if (strncmp(cmd, "DEBUG", 5) != 0) {
        return false;
    }

    if (cmd[5] == '\0' || cmd[5] == '\r' || cmd[5] == ' ') {
        Debug_PrintSysInfo();
        return true;
    }

    if (cmd[5] == ',') {
        int level = -1;
        if (sscanf(cmd + 6, "%d", &level) == 1) {
            if (level >= DEBUG_LEVEL_NONE && level <= DEBUG_LEVEL_VERBOSE) {
                Debug_SetLevel((Debug_Level)level);
            } else {
                UART_IO_Printf("ERR DEBUG level must be 0-5\r\n");
            }
        } else {

            const char *name = cmd + 6;
            while (*name == ' ') name++;
            if (strncmp(name, "NONE", 4) == 0)    Debug_SetLevel(DEBUG_LEVEL_NONE);
            else if (strncmp(name, "ERROR", 5) == 0) Debug_SetLevel(DEBUG_LEVEL_ERROR);
            else if (strncmp(name, "WARN", 4) == 0)  Debug_SetLevel(DEBUG_LEVEL_WARN);
            else if (strncmp(name, "INFO", 4) == 0)  Debug_SetLevel(DEBUG_LEVEL_INFO);
            else if (strncmp(name, "DEBUG", 5) == 0) Debug_SetLevel(DEBUG_LEVEL_DEBUG);
            else if (strncmp(name, "VERBOSE", 7) == 0) Debug_SetLevel(DEBUG_LEVEL_VERBOSE);
            else UART_IO_Printf("ERR Unknown level. Use: 0-5 or NONE/ERROR/WARN/INFO/DEBUG/VERBOSE\r\n");
        }
        return true;
    }

    return false;
}

void Debug_BlinkError(uint8_t count, uint16_t period_ms)
{

    uint16_t half = period_ms / 2;
    uint8_t i = 0;

    while (count == 0 || i < count) {

        HAL_Delay(half);
        HAL_Delay(half);
        if (count > 0) i++;
    }
}

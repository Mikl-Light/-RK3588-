#ifndef __TELEMETRY_H__
#define __TELEMETRY_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    TELEMETRY_MODE_ASCII = 0,
    TELEMETRY_MODE_BINARY = 1,
} Telemetry_Mode;

typedef struct {
    uint16_t interval_ms;
    bool     enabled;
    Telemetry_Mode mode;
} Telemetry_Config;

void Telemetry_Init(const Telemetry_Config *cfg);

void Telemetry_Update(void);

void Telemetry_SendNow(void);

void Telemetry_SetEnabled(bool enabled);

void Telemetry_SetInterval(uint16_t interval_ms);

void Telemetry_SetMode(Telemetry_Mode mode);

#ifdef __cplusplus
}
#endif

#endif

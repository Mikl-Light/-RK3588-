#ifndef __OTA_H
#define __OTA_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define OTA_FLAG_ADDR       0x0800FC00U
#define OTA_FLAG_MAGIC      0x31544F41U

#define FIRMWARE_VERSION    "v3.4.10-FAILSAFE"
#define FIRMWARE_DATE       "26.11.01"

bool OTA_HandleCommand(const char *cmd);

#ifdef __cplusplus
}
#endif

#endif

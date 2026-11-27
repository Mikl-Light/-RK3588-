#include "telemetry.h"
#include "odometry.h"
#include "uart_io.h"
#include <stdio.h>
#include <string.h>

#define DEFAULT_INTERVAL_MS   20
#define DEFAULT_ENABLED       false
#define DEFAULT_MODE          TELEMETRY_MODE_ASCII

#define BIN_HEADER0          0xAA
#define BIN_HEADER1          0x55
#define BIN_TYPE             0x02
#define BIN_DIAG_SIZE        28
#define BIN_PAYLOAD_LEN      109
#define BIN_FRAME_SIZE       112

static Telemetry_Config g_cfg;
static uint32_t g_last_send_tick = 0;

static uint8_t Telemetry_Crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00;
    while (len--) {
        crc ^= *data++;
        for (uint8_t i = 0; i < 8; i++) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

void Telemetry_Init(const Telemetry_Config *cfg)
{
    if (cfg != NULL) {
        g_cfg = *cfg;
    } else {
        g_cfg.interval_ms = DEFAULT_INTERVAL_MS;
        g_cfg.enabled     = DEFAULT_ENABLED;
        g_cfg.mode        = DEFAULT_MODE;
    }
    g_last_send_tick = 0;
}

static void Telemetry_SendAscii(void)
{
    const Odom_Data *d = Odom_GetData();
    if (d == NULL) return;

    UART_IO_Printf(
        "$T,%lu,"
        "%ld,%ld,%ld,%ld,"
        "%d,%d,%d,"
        "%d,%d,%d,"
        "%d,%d,%d,"
        "%d,%d,%d,"
        "%d,%d,%d,"
        "%d,%d,%d,%d,"
        "%u,%d,%d,%d,%d,%d,%d"
        "\r\n",

        (unsigned long)HAL_GetTick(),

        (long)d->enc_delta[0], (long)d->enc_delta[1],
        (long)d->enc_delta[2], (long)d->enc_delta[3],

        (int)(d->accel_x * 1000.0f),
        (int)(d->accel_y * 1000.0f),
        (int)(d->accel_z * 1000.0f),

        (int)(d->gyro_x * 100.0f),
        (int)(d->gyro_y * 100.0f),
        (int)(d->gyro_z * 100.0f),

        (int)(d->mag_x * 100.0f),
        (int)(d->mag_y * 100.0f),
        (int)(d->mag_z * 100.0f),

        (int)(d->pose.x * 1000.0f),
        (int)(d->pose.y * 1000.0f),

        (int)(d->pose.heading * 10.0f),

        (int)(d->pose.vx * 1000.0f),
        (int)(d->pose.vy * 1000.0f),

        (int)(d->pose.omega * 1000.0f),

        (int)(d->wheel_rpm[0] * 10.0f),
        (int)(d->wheel_rpm[1] * 10.0f),
        (int)(d->wheel_rpm[2] * 10.0f),
        (int)(d->wheel_rpm[3] * 10.0f),

        (unsigned int)d->diag.flags,
        (int)(d->diag.q_xy * 10000.0f),
        (int)(d->diag.q_yaw * 10000.0f),
        (int)(d->diag.r_heading * 10000.0f),
        (int)(d->diag.cov_x * 10000.0f),
        (int)(d->diag.cov_y * 10000.0f),
        (int)(d->diag.cov_yaw * 10000.0f)
    );
}

static void Telemetry_SendBinary(void)
{
    const Odom_Data *d = Odom_GetData();
    if (d == NULL) return;

    uint8_t frame[BIN_FRAME_SIZE];
    uint16_t p = 0;

    frame[p++] = BIN_HEADER0;
    frame[p++] = BIN_HEADER1;
    frame[p++] = BIN_TYPE;

    uint16_t plen = BIN_PAYLOAD_LEN;
    memcpy(&frame[p], &plen, sizeof(plen)); p += 2;

    uint32_t tick = HAL_GetTick();
    memcpy(&frame[p], &tick, sizeof(tick)); p += 4;

    for (int i = 0; i < 4; i++) {
        memcpy(&frame[p], &d->enc_raw[i], sizeof(int32_t)); p += 4;
    }
    for (int i = 0; i < 3; i++) {
        memcpy(&frame[p], &d->accel_raw[i], sizeof(int16_t)); p += 2;
    }
    for (int i = 0; i < 3; i++) {
        memcpy(&frame[p], &d->gyro_raw[i], sizeof(int16_t)); p += 2;
    }
    for (int i = 0; i < 3; i++) {
        memcpy(&frame[p], &d->mag_raw[i], sizeof(int16_t)); p += 2;
    }

    float pose[3] = { d->pose.x, d->pose.y, d->pose.heading * 0.01745329252f };
    memcpy(&frame[p], pose, sizeof(pose)); p += 12;

    float twist[3] = { d->pose.vx, d->pose.vy, d->pose.omega };
    memcpy(&frame[p], twist, sizeof(twist)); p += 12;

    memcpy(&frame[p], d->wheel_rpm, sizeof(d->wheel_rpm)); p += 16;

    frame[p++] = d->diag.flags;
    frame[p++] = 0x00;
    frame[p++] = 0x00;
    frame[p++] = 0x00;

    float diag_floats[6] = {
        d->diag.q_xy, d->diag.q_yaw, d->diag.r_heading,
        d->diag.cov_x, d->diag.cov_y, d->diag.cov_yaw
    };
    memcpy(&frame[p], diag_floats, sizeof(diag_floats)); p += 24;

    frame[p] = Telemetry_Crc8(&frame[2], BIN_PAYLOAD_LEN);

    UART_IO_SendBytes(frame, BIN_FRAME_SIZE);
}

void Telemetry_SendNow(void)
{
    if (g_cfg.mode == TELEMETRY_MODE_BINARY) {
        Telemetry_SendBinary();
    } else {
        Telemetry_SendAscii();
    }
}

void Telemetry_Update(void)
{
    if (!g_cfg.enabled) return;

    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - g_last_send_tick;

    if (g_cfg.interval_ms == 0 || elapsed >= g_cfg.interval_ms) {
        Telemetry_SendNow();
        g_last_send_tick = now;
    }
}

void Telemetry_SetEnabled(bool enabled)
{
    g_cfg.enabled = enabled;
    if (enabled) {
        g_last_send_tick = HAL_GetTick();
    }
}

void Telemetry_SetInterval(uint16_t interval_ms)
{
    g_cfg.interval_ms = interval_ms;
}

void Telemetry_SetMode(Telemetry_Mode mode)
{
    g_cfg.mode = mode;
}

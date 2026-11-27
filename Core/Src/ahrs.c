#include "ahrs.h"
#include "debug.h"
#include "mpu9250.h"
#include <math.h>
#include <stdbool.h>

#define AHRS_TAU         0.5f
#define AHRS_ALPHA       0.98f

#define AHRS_TAU_COMP    0.35f
#define MAG_DECLINATION  0.0f

#define ZARU_SETTLE_MS        1000u
#define ZARU_TAU_S            2.0f
#define ZARU_MAX_RESIDUAL_DPS 8.0f
#define ZARU_MAX_OFFSET_DPS   10.0f

static float MagHeadingDeg(float mx, float my)
{
#if 1

    float north = my;
    float east  = mx;
#else
    float north = -my;
    float east  = mx;
#endif

    float deg = atan2f(east, north) * 57.29578f;
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

float AHRS_ComputeMagHeadingDeg(float mx, float my)
{
    float deg = MagHeadingDeg(mx, my) + MAG_DECLINATION;
    if (deg < 0.0f) deg += 360.0f;
    if (deg >= 360.0f) deg -= 360.0f;
    return deg;
}

static float yaw_deg = 0.0f;
static float yaw_rate_dps = 0.0f;
static float mag_gyro_diff = 0.0f;
static float gyro_z_offset = 0.0f;
static bool  mag_fusion_enabled = true;

static bool     stationary = false;
static uint32_t stationary_since_ms = 0;

static uint32_t i2c_fail_cnt = 0;
#define I2C_FAIL_THRESHOLD  5
#define I2C_RETRY_INTERVAL  10

void AHRS_Init(void)
{
    yaw_deg = 0.0f;
    gyro_z_offset = 0.0f;

    mag_fusion_enabled = true;

    const MPU9250_Calib *c = MPU9250_GetCalibration();
    if (c != NULL) {
        gyro_z_offset = c->gyro_offset_z;
        DBG_DEBUG(TAG_AHRS, "Loaded gyro Z offset: %.3f dps", gyro_z_offset);
    } else {
        DBG_WARN(TAG_AHRS, "No MPU9250 calibration data, gyro offset = 0");
    }

    if (mag_fusion_enabled) {

        float mx, my, mz;
        if (MPU9250_ReadMag(&mx, &my, &mz) == 0) {
            float mag_deg = MagHeadingDeg(mx, my);
            yaw_deg = mag_deg;
            DBG_INFO(TAG_AHRS, "Initial heading from magnetometer: %.1f°", yaw_deg);
        } else {
            DBG_WARN(TAG_AHRS, "Magnetometer read failed, initial heading = 0°");
        }
    } else {
        DBG_INFO(TAG_AHRS, "Mag fusion OFF: yaw starts at 0° (gyro only)");
    }
}

void AHRS_Update(float dt)
{
    if (dt <= 0.0f) return;

    float gx, gy, gz;
    if (MPU9250_ReadGyro(&gx, &gy, &gz) != 0) {

        i2c_fail_cnt++;

        static uint32_t last_warn_ms = 0;
        uint32_t now_ms = HAL_GetTick();
        if (now_ms - last_warn_ms > 1000U) {
            last_warn_ms = now_ms;
            DBG_WARN(TAG_AHRS, "Gyro read FAILED (%lu), yaw frozen!",
                     (unsigned long)i2c_fail_cnt);
        }
        yaw_rate_dps = 0.0f;
        return;
    }
    float gz_raw = gz;
    gz -= gyro_z_offset;
    yaw_rate_dps = gz;

    i2c_fail_cnt = 0;

    float gyro_yaw = yaw_deg + gz * dt;

    while (gyro_yaw < 0.0f)    gyro_yaw += 360.0f;
    while (gyro_yaw >= 360.0f) gyro_yaw -= 360.0f;

    float mx, my, mz;
    float mag_yaw = gyro_yaw;
    if (mag_fusion_enabled) {
        if (MPU9250_ReadMag(&mx, &my, &mz) == 0) {
            float raw_mag = MagHeadingDeg(mx, my);
            raw_mag += MAG_DECLINATION;

            if (raw_mag < 0.0f)    raw_mag += 360.0f;
            if (raw_mag >= 360.0f) raw_mag -= 360.0f;

            mag_yaw = raw_mag;
        }

    }

    float diff = mag_yaw - gyro_yaw;
    if (diff > 180.0f)       diff -= 360.0f;
    else if (diff < -180.0f) diff += 360.0f;
    mag_gyro_diff = diff;

    float alpha_eff = AHRS_TAU / (AHRS_TAU + dt);
    yaw_deg = gyro_yaw + (1.0f - alpha_eff) * diff;

    while (yaw_deg < 0.0f)    yaw_deg += 360.0f;
    while (yaw_deg >= 360.0f) yaw_deg -= 360.0f;

    if (stationary) {
        uint32_t now_ms = HAL_GetTick();
        if (stationary_since_ms == 0) {
            stationary_since_ms = now_ms;
        }

        if ((now_ms - stationary_since_ms) >= ZARU_SETTLE_MS &&
            gz <= ZARU_MAX_RESIDUAL_DPS && gz >= -ZARU_MAX_RESIDUAL_DPS) {

            float k = dt / ZARU_TAU_S;
            if (k > 0.1f) k = 0.1f;
            gyro_z_offset += (gz_raw - gyro_z_offset) * k;

            if (gyro_z_offset >  ZARU_MAX_OFFSET_DPS) gyro_z_offset =  ZARU_MAX_OFFSET_DPS;
            if (gyro_z_offset < -ZARU_MAX_OFFSET_DPS) gyro_z_offset = -ZARU_MAX_OFFSET_DPS;
        }
    } else {
        stationary_since_ms = 0;
    }
}

float AHRS_GetHeading(void)
{

    if (!mag_fusion_enabled) {
        return yaw_deg;
    }

    if (yaw_rate_dps > -1.0f && yaw_rate_dps < 1.0f) {
        return yaw_deg;
    }

    if (mag_gyro_diff * yaw_rate_dps <= 0.0f) {
        return yaw_deg;
    }

    float heading = yaw_deg + AHRS_TAU_COMP * yaw_rate_dps;

    while (heading < 0.0f)    heading += 360.0f;
    while (heading >= 360.0f) heading -= 360.0f;
    return heading;
}

void AHRS_RecalibrateGyro(uint16_t samples)
{
    if (samples == 0) {
        samples = 500;
    }
    if (samples > 5000) {
        samples = 5000;
    }

    float sum = 0.0f;
    uint16_t ok = 0;
    for (uint16_t i = 0; i < samples; i++) {
        float gx, gy, gz;
        if (MPU9250_ReadGyro(&gx, &gy, &gz) == 0) {
            sum += gz;
            ok++;
        }
        HAL_Delay(1);
    }

    if (ok == 0) {
        DBG_ERROR(TAG_AHRS, "GYROCAL failed: no gyro samples");
        return;
    }

    float new_offset = sum / (float)ok;
    gyro_z_offset = new_offset;
    DBG_INFO(TAG_AHRS, "GYROCAL done: samples=%u, gyro_z_offset=%.3f dps",
             (unsigned int)ok, (double)new_offset);
}

void AHRS_GetData(AHRS_Data *data)
{
    if (data == NULL) return;
    data->yaw = yaw_deg;

    float mx, my, mz;
    if (MPU9250_ReadMag(&mx, &my, &mz) == 0) {
        data->mag_heading = MagHeadingDeg(mx, my);
    }

    float gx, gy, gz;
    if (MPU9250_ReadGyro(&gx, &gy, &gz) == 0) {
        data->gyro_z = gz - gyro_z_offset;
    }
}

float AHRS_AngleDiff(float target, float current)
{
    float diff = target - current;

    while (diff > 180.0f)  diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;

    return diff;
}

void AHRS_OverrideHeadingDeg(float heading_deg)
{

    while (heading_deg < 0.0f)    heading_deg += 360.0f;
    while (heading_deg >= 360.0f) heading_deg -= 360.0f;
    yaw_deg = heading_deg;
}

void AHRS_SetMagFusion(bool enable)
{
    mag_fusion_enabled = enable;
    if (enable) {

        float mx, my, mz;
        if (MPU9250_ReadMag(&mx, &my, &mz) == 0) {
            yaw_deg = MagHeadingDeg(mx, my);
            DBG_INFO(TAG_AHRS, "Mag fusion ON, heading reset to %.1f°", yaw_deg);
        } else {
            DBG_WARN(TAG_AHRS, "Mag fusion ON but mag read failed");
        }
    } else {
        DBG_INFO(TAG_AHRS, "Mag fusion OFF (gyro only)");
    }
}

bool AHRS_IsMagFusionEnabled(void)
{
    return mag_fusion_enabled;
}

void AHRS_SetStationary(bool is_stationary)
{
    stationary = is_stationary;
    if (!is_stationary) {
        stationary_since_ms = 0;
    }
}

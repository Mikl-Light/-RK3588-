#ifndef __AHRS_H__
#define __AHRS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float yaw;
    float gyro_z;
    float mag_heading;
} AHRS_Data;

void AHRS_Init(void);

void AHRS_Update(float dt);

float AHRS_GetHeading(void);

void AHRS_GetData(AHRS_Data *data);

float AHRS_AngleDiff(float target, float current);

void AHRS_SetMagFusion(bool enable);

bool AHRS_IsMagFusionEnabled(void);

void AHRS_RecalibrateGyro(uint16_t samples);

float AHRS_ComputeMagHeadingDeg(float mx, float my);

void AHRS_OverrideHeadingDeg(float heading_deg);

void AHRS_SetStationary(bool is_stationary);

#ifdef __cplusplus
}
#endif

#endif

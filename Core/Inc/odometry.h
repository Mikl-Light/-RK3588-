#ifndef __ODOMETRY_H__
#define __ODOMETRY_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float wheel_radius;
    float wheel_base_x;
    float wheel_base_y;
    float encoder_cnt_per_rev;
    float gear_ratio;
} Odom_Config;

typedef struct {
    float x;
    float y;
    float heading;
    float vx;
    float vy;
    float omega;
} Odom_Pose;

typedef struct {
    uint8_t flags;
    uint8_t reserved[3];
    float q_xy;
    float q_yaw;
    float r_heading;
    float cov_x;
    float cov_y;
    float cov_yaw;
} Odom_Diag;

#define ODOM_DIAG_STATIONARY      0x01U
#define ODOM_DIAG_HEADING_VALID   0x02U
#define ODOM_DIAG_ENC_SLIP        0x04U
#define ODOM_DIAG_ACCEL_SLIP      0x08U
#define ODOM_DIAG_ZUPT_ACTIVE     0x10U

typedef struct {

    int32_t enc_raw[4];
    int32_t enc_delta[4];
    float   wheel_rpm[4];
    float   wheel_mps[4];

    float accel_x, accel_y, accel_z;
    float gyro_x,  gyro_y,  gyro_z;
    float mag_x,   mag_y,   mag_z;
    float imu_temp;

    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    int16_t mag_raw[3];

    Odom_Pose pose;

    Odom_Diag diag;
} Odom_Data;

void Odom_Init(const Odom_Config *cfg);

void Odom_GetDefaultConfig(Odom_Config *cfg);

void Odom_Update(float dt);

const Odom_Pose *Odom_GetPose(void);

const Odom_Data *Odom_GetData(void);

void Odom_Reset(void);

void Odom_SetPose(float x, float y, float heading);

#ifdef __cplusplus
}
#endif

#endif

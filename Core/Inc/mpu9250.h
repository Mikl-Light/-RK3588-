#ifndef __MPU9250_H__
#define __MPU9250_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "i2c.h"
#include <stdint.h>

#define MPU9250_ADDR            0x68
#define AK8963_ADDR             0x0C

#define MPU9250_REG_WHO_AM_I      0x75
#define MPU9250_REG_PWR_MGMT_1    0x6B
#define MPU9250_REG_SMPLRT_DIV    0x19
#define MPU9250_REG_CONFIG        0x1A
#define MPU9250_REG_GYRO_CONFIG   0x1B
#define MPU9250_REG_ACCEL_CONFIG  0x1C
#define MPU9250_REG_ACCEL_CONFIG2 0x1D
#define MPU9250_REG_INT_PIN_CFG   0x37
#define MPU9250_REG_USER_CTRL     0x6A

#define MPU9250_REG_ACCEL_XOUT_H  0x3B
#define MPU9250_REG_TEMP_OUT_H    0x41
#define MPU9250_REG_GYRO_XOUT_H   0x43

#define AK8963_REG_WIA            0x00
#define AK8963_REG_ST1            0x02
#define AK8963_REG_HXL            0x03
#define AK8963_REG_ST2            0x09
#define AK8963_REG_CNTL1          0x0A
#define AK8963_REG_CNTL2          0x0B
#define AK8963_REG_ASAX           0x10

typedef enum {
    GYRO_FS_250  = 0x00,
    GYRO_FS_500  = 0x08,
    GYRO_FS_1000 = 0x10,
    GYRO_FS_2000 = 0x18,
} MPU9250_GyroRange;

typedef enum {
    ACCEL_FS_2G  = 0x00,
    ACCEL_FS_4G  = 0x08,
    ACCEL_FS_8G  = 0x10,
    ACCEL_FS_16G = 0x18,
} MPU9250_AccelRange;

typedef enum {
    DLPF_256HZ = 0x00,
    DLPF_188HZ = 0x01,
    DLPF_98HZ  = 0x02,
    DLPF_42HZ  = 0x03,
    DLPF_20HZ  = 0x04,
    DLPF_10HZ  = 0x05,
    DLPF_5HZ   = 0x06,
} MPU9250_DLPF;

typedef enum {
    MAG_MODE_POWERDOWN  = 0x00,
    MAG_MODE_SINGLE     = 0x01,
    MAG_MODE_CONT_8HZ   = 0x02,
    MAG_MODE_CONT_100HZ = 0x06,
} AK8963_Mode;

typedef struct {

    float accel_x;
    float accel_y;
    float accel_z;

    float gyro_x;
    float gyro_y;
    float gyro_z;

    float mag_x;
    float mag_y;
    float mag_z;

    float temperature;

    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    int16_t mag_raw[3];
} MPU9250_Data;

typedef struct {
    float gyro_offset_x;
    float gyro_offset_y;
    float gyro_offset_z;
    float accel_offset_x;
    float accel_offset_y;
    float accel_offset_z;
    float mag_offset_x;
    float mag_offset_y;
    float mag_offset_z;
    float mag_scale_x;
    float mag_scale_y;
    float mag_scale_z;
} MPU9250_Calib;

#define MAG_CAL_ENABLE     1
#define MAG_CAL_HARD_X     (15.9369f)
#define MAG_CAL_HARD_Y     (-2.2348f)
#define MAG_CAL_S00        (0.110162f)
#define MAG_CAL_S01        (0.980542f)
#define MAG_CAL_S10        (-1.007315f)
#define MAG_CAL_S11        (0.113170f)

int MPU9250_Init(MPU9250_GyroRange gyro_range, MPU9250_AccelRange accel_range,
                 MPU9250_DLPF dlpf, AK8963_Mode mag_mode);

uint8_t MPU9250_ReadWhoAmI(void);

uint8_t MPU9250_ReadMagWhoAmI(void);

int MPU9250_ReadAll(MPU9250_Data *data);

int MPU9250_ReadAccel(float *ax, float *ay, float *az);

int MPU9250_ReadGyro(float *gx, float *gy, float *gz);

int MPU9250_ReadMag(float *mx, float *my, float *mz);

int MPU9250_ReadTemp(float *temp);

void MPU9250_CalibrateGyro(uint16_t samples, MPU9250_Calib *calib);

void MPU9250_CalibrateMag(uint32_t duration_ms, MPU9250_Calib *calib);

void MPU9250_SetCalibration(const MPU9250_Calib *calib);
const MPU9250_Calib *MPU9250_GetCalibration(void);

#ifdef __cplusplus
}
#endif

#endif

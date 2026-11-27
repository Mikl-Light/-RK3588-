#include "mpu9250.h"
#include "debug.h"
#include "gpio.h"
#include <string.h>

#define I2C_TIMEOUT_MS       3
#define I2C_INIT_TIMEOUT_MS 50
#define I2C_COOLDOWN_MS    500
#define I2C_LOG_ENABLE       0

static float gyro_lsb_per_dps  = 131.0f;
static float accel_lsb_per_g   = 16384.0f;
static float mag_lsb_per_uT    = 0.15f;
static MPU9250_Calib calib_data = {0};

static float last_mag[3] = {0.0f, 0.0f, 0.0f};

static uint32_t i2c_fail_count = 0;
static uint32_t i2c_ok_count   = 0;

static uint32_t i2c_cooldown_until_ms = 0;

static float mag_asa_x = 1.0f;
static float mag_asa_y = 1.0f;
static float mag_asa_z = 1.0f;

static void I2C_GPIO_Recover(void)
{
    GPIO_InitTypeDef gpio = {0};

    hi2c1.Instance->CR1 &= ~I2C_CR1_PE;

    gpio.Pin   = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    for (volatile int d = 0; d < 50; d++) { __NOP(); }

    for (int i = 0; i < 9; i++) {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET) break;
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 50; d++) { __NOP(); }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        for (volatile int d = 0; d < 50; d++) { __NOP(); }
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 50; d++) { __NOP(); }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 50; d++) { __NOP(); }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    for (volatile int d = 0; d < 50; d++) { __NOP(); }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    for (volatile int d = 0; d < 50; d++) { __NOP(); }

    gpio.Mode      = GPIO_MODE_AF_OD;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &gpio);

    hi2c1.Instance->CR1 |= I2C_CR1_PE;
    for (volatile int d = 0; d < 1000; d++) { __NOP(); }
}

static bool I2C_Recover(void)
{
    uint32_t now = HAL_GetTick();

    if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) == RESET) {
        if (i2c_cooldown_until_ms != 0) {

            i2c_cooldown_until_ms = 0;
#if I2C_LOG_ENABLE
            DBG_INFO(TAG_MPU, "I2C1 recovered OK");
#endif
        }
        return true;
    }

    if (now < i2c_cooldown_until_ms) {
        return false;
    }

#if I2C_LOG_ENABLE
    DBG_WARN(TAG_MPU, "I2C1 BUSY stuck (EMI from motors), recovering...");
#endif

    hi2c1.Instance->CR1 &= ~I2C_CR1_PE;
    for (volatile int i = 0; i < 1000; i++) { __NOP(); }
    hi2c1.Instance->CR1 |= I2C_CR1_SWRST;
    for (volatile int i = 0; i < 1000; i++) { __NOP(); }
    hi2c1.Instance->CR1 &= ~I2C_CR1_SWRST;
    hi2c1.Instance->CR1 |= I2C_CR1_PE;
    for (volatile int i = 0; i < 1000; i++) { __NOP(); }

    if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) == RESET) {

        HAL_I2C_Init(&hi2c1);
        i2c_cooldown_until_ms = 0;
#if I2C_LOG_ENABLE
        DBG_INFO(TAG_MPU, "I2C1 recovered OK (SWRST, re-init)");
#endif
        return true;
    }

    I2C_GPIO_Recover();

    if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) == RESET) {

        HAL_I2C_Init(&hi2c1);
        i2c_cooldown_until_ms = 0;
#if I2C_LOG_ENABLE
        DBG_INFO(TAG_MPU, "I2C1 recovered OK (GPIO, re-init)");
#endif
        return true;
    }

    i2c_cooldown_until_ms = now + I2C_COOLDOWN_MS;
#if I2C_LOG_ENABLE
    DBG_ERROR(TAG_MPU, "I2C1 recovery FAILED, cooldown %dms", I2C_COOLDOWN_MS);
#endif
    return false;
}

static HAL_StatusTypeDef I2C_SafeRead(uint8_t dev_addr, uint8_t reg,
                                       uint8_t *data, uint8_t len, uint32_t timeout_ms)
{
    HAL_StatusTypeDef ret;

    if (i2c_cooldown_until_ms != 0) {
        uint32_t now = HAL_GetTick();
        if (now < i2c_cooldown_until_ms) {
            return HAL_BUSY;
        }

        i2c_cooldown_until_ms = 0;
        if (!I2C_Recover()) {
            return HAL_BUSY;
        }
    }

    ret = HAL_I2C_Mem_Read(&hi2c1, dev_addr << 1, reg,
                           I2C_MEMADD_SIZE_8BIT, data, len, timeout_ms);

    if (ret == HAL_OK) {
        i2c_fail_count = 0;
        i2c_ok_count++;
        return HAL_OK;
    }

    i2c_fail_count++;
    i2c_ok_count = 0;
    if (i2c_fail_count >= 3) {
        I2C_Recover();
        i2c_fail_count = 0;
    }

    return ret;
}

static HAL_StatusTypeDef I2C_SafeWrite(uint8_t dev_addr, uint8_t reg,
                                        uint8_t *data, uint8_t len, uint32_t timeout_ms)
{
    HAL_StatusTypeDef ret;

    if (i2c_cooldown_until_ms != 0) {
        uint32_t now = HAL_GetTick();
        if (now < i2c_cooldown_until_ms) {
            return HAL_BUSY;
        }
        i2c_cooldown_until_ms = 0;
        if (!I2C_Recover()) {
            return HAL_BUSY;
        }
    }

    ret = HAL_I2C_Mem_Write(&hi2c1, dev_addr << 1, reg,
                            I2C_MEMADD_SIZE_8BIT, data, len, timeout_ms);

    if (ret == HAL_OK) {
        i2c_fail_count = 0;
        i2c_ok_count++;
        return HAL_OK;
    }

    i2c_fail_count++;
    i2c_ok_count = 0;
    if (i2c_fail_count >= 3) {
        I2C_Recover();
        i2c_fail_count = 0;
    }

    return ret;
}

static HAL_StatusTypeDef MPU_WriteReg(uint8_t reg, uint8_t value)
{
    return I2C_SafeWrite(MPU9250_ADDR, reg, &value, 1, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef MPU_ReadReg(uint8_t reg, uint8_t *data, uint8_t len)
{
    return I2C_SafeRead(MPU9250_ADDR, reg, data, len, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef MPU_ReadReg8(uint8_t reg, uint8_t *value)
{
    return MPU_ReadReg(reg, value, 1);
}

static HAL_StatusTypeDef AK_WriteReg(uint8_t reg, uint8_t value)
{
    return I2C_SafeWrite(AK8963_ADDR, reg, &value, 1, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef AK_ReadReg(uint8_t reg, uint8_t *data, uint8_t len)
{
    return I2C_SafeRead(AK8963_ADDR, reg, data, len, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef AK_ReadReg8(uint8_t reg, uint8_t *value)
{
    return AK_ReadReg(reg, value, 1);
}

static void MPU_I2CBypass_Enable(void)
{

    MPU_WriteReg(MPU9250_REG_INT_PIN_CFG, 0x02);
    HAL_Delay(1);
}

static void MPU_I2CBypass_Disable(void)
{
    MPU_WriteReg(MPU9250_REG_INT_PIN_CFG, 0x00);
    HAL_Delay(1);
}

static int AK8963_Init(AK8963_Mode mode)
{
    uint8_t id = 0;
    uint8_t raw[3];

    MPU_I2CBypass_Enable();

    AK_WriteReg(AK8963_REG_CNTL2, 0x01);
    HAL_Delay(10);

    if (AK_ReadReg8(AK8963_REG_WIA, &id) != HAL_OK) {
        DBG_ERROR(TAG_MPU, "AK8963 I2C read WIA failed! Check if magnetometer is present");
        MPU_I2CBypass_Disable();
        return -3;
    }
    DBG_DEBUG(TAG_MPU, "AK8963 WIA = 0x%02X (expected 0x48)", id);
    if (id != 0x48) {
        DBG_ERROR(TAG_MPU, "AK8963 WIA mismatch: got 0x%02X, expected 0x48", id);
        MPU_I2CBypass_Disable();
        return -4;
    }

    AK_WriteReg(AK8963_REG_CNTL1, 0x0F);
    HAL_Delay(10);

    if (AK_ReadReg(AK8963_REG_ASAX, raw, 3) == HAL_OK) {

        mag_asa_x = ((float)raw[0] - 128.0f) / 256.0f + 1.0f;
        mag_asa_y = ((float)raw[1] - 128.0f) / 256.0f + 1.0f;
        mag_asa_z = ((float)raw[2] - 128.0f) / 256.0f + 1.0f;
        DBG_DEBUG(TAG_MPU, "AK8963 ASA: X=%.3f Y=%.3f Z=%.3f", mag_asa_x, mag_asa_y, mag_asa_z);
    } else {
        DBG_WARN(TAG_MPU, "AK8963 ASA read failed, using default=1.0");
    }

    AK_WriteReg(AK8963_REG_CNTL1, 0x00);
    HAL_Delay(10);

    uint8_t cntl1_mode = (uint8_t)(mode | 0x10);
    int mode_ok = 0;
    for (int retry = 0; retry < 3; retry++) {
        if (AK_WriteReg(AK8963_REG_CNTL1, cntl1_mode) == HAL_OK) {
            uint8_t chk = 0;
            if (AK_ReadReg8(AK8963_REG_CNTL1, &chk) == HAL_OK && chk == cntl1_mode) {
                mode_ok = 1;
                break;
            }
        }
        HAL_Delay(10);
    }
    if (!mode_ok) {
        DBG_ERROR(TAG_MPU, "AK8963 CNTL1 mode write/verify failed (want 0x%02X)", cntl1_mode);
        return -5;
    }
    HAL_Delay(10);

    return 0;
}

int MPU9250_Init(MPU9250_GyroRange gyro_range, MPU9250_AccelRange accel_range,
                 MPU9250_DLPF dlpf, AK8963_Mode mag_mode)
{
    uint8_t whoami = 0;

    MPU_WriteReg(MPU9250_REG_PWR_MGMT_1, 0x80);
    HAL_Delay(100);

    MPU_WriteReg(MPU9250_REG_PWR_MGMT_1, 0x01);
    HAL_Delay(10);

    if (MPU_ReadReg8(MPU9250_REG_WHO_AM_I, &whoami) != HAL_OK) {
        DBG_ERROR(TAG_MPU, "I2C read WHO_AM_I failed! Check SDA/SCL wiring");
        return -1;
    }
    DBG_DEBUG(TAG_MPU, "MPU9250 WHO_AM_I = 0x%02X (expected 0x70)", whoami);
    if (whoami != 0x70) {
        DBG_ERROR(TAG_MPU, "WHO_AM_I mismatch: got 0x%02X, expected 0x70", whoami);
        return -2;
    }

    MPU_WriteReg(MPU9250_REG_SMPLRT_DIV, 0x00);

    MPU_WriteReg(MPU9250_REG_CONFIG, (uint8_t)dlpf);

    MPU_WriteReg(MPU9250_REG_GYRO_CONFIG, (uint8_t)gyro_range);

    MPU_WriteReg(MPU9250_REG_ACCEL_CONFIG, (uint8_t)accel_range);

    MPU_WriteReg(MPU9250_REG_ACCEL_CONFIG2, 0x03);

    switch (gyro_range) {
        case GYRO_FS_250:  gyro_lsb_per_dps = 131.0f;   break;
        case GYRO_FS_500:  gyro_lsb_per_dps = 65.5f;    break;
        case GYRO_FS_1000: gyro_lsb_per_dps = 32.8f;    break;
        case GYRO_FS_2000: gyro_lsb_per_dps = 16.4f;    break;
    }
    switch (accel_range) {
        case ACCEL_FS_2G:  accel_lsb_per_g = 16384.0f;  break;
        case ACCEL_FS_4G:  accel_lsb_per_g = 8192.0f;   break;
        case ACCEL_FS_8G:  accel_lsb_per_g = 4096.0f;   break;
        case ACCEL_FS_16G: accel_lsb_per_g = 2048.0f;   break;
    }

    int mag_ret = AK8963_Init(mag_mode);

    return mag_ret;
}

uint8_t MPU9250_ReadWhoAmI(void)
{
    uint8_t id = 0;
    MPU_ReadReg8(MPU9250_REG_WHO_AM_I, &id);
    return id;
}

uint8_t MPU9250_ReadMagWhoAmI(void)
{
    uint8_t id = 0;
    MPU_I2CBypass_Enable();
    AK_ReadReg8(AK8963_REG_WIA, &id);
    return id;
}

int MPU9250_ReadAll(MPU9250_Data *data)
{
    uint8_t raw[14];
    int16_t raw_val;

    if (MPU_ReadReg(MPU9250_REG_ACCEL_XOUT_H, raw, 14) != HAL_OK) {
        return -1;
    }

    raw_val = (int16_t)((raw[0] << 8) | raw[1]);
    data->accel_raw[0] = raw_val;
    data->accel_x = (float)raw_val / accel_lsb_per_g - calib_data.accel_offset_x;
    raw_val = (int16_t)((raw[2] << 8) | raw[3]);
    data->accel_raw[1] = raw_val;
    data->accel_y = (float)raw_val / accel_lsb_per_g - calib_data.accel_offset_y;
    raw_val = (int16_t)((raw[4] << 8) | raw[5]);
    data->accel_raw[2] = raw_val;
    data->accel_z = (float)raw_val / accel_lsb_per_g - calib_data.accel_offset_z;

    raw_val = (int16_t)((raw[6] << 8) | raw[7]);
    data->temperature = (float)raw_val / 333.87f + 21.0f;

    raw_val = (int16_t)((raw[8] << 8) | raw[9]);
    data->gyro_raw[0] = raw_val;
    data->gyro_x = (float)raw_val / gyro_lsb_per_dps - calib_data.gyro_offset_x;
    raw_val = (int16_t)((raw[10] << 8) | raw[11]);
    data->gyro_raw[1] = raw_val;
    data->gyro_y = (float)raw_val / gyro_lsb_per_dps - calib_data.gyro_offset_y;
    raw_val = (int16_t)((raw[12] << 8) | raw[13]);
    data->gyro_raw[2] = raw_val;
    data->gyro_z = (float)raw_val / gyro_lsb_per_dps - calib_data.gyro_offset_z;

    uint8_t st1 = 0;
    if (AK_ReadReg8(AK8963_REG_ST1, &st1) == HAL_OK && (st1 & 0x01)) {

        uint8_t m[7];
        if (AK_ReadReg(AK8963_REG_HXL, m, 7) == HAL_OK) {

            int16_t mcalc[3];
            float   rmx, rmy, rmz;
            mcalc[0] = (int16_t)((m[1] << 8) | m[0]);
            mcalc[1] = (int16_t)((m[3] << 8) | m[2]);
            mcalc[2] = (int16_t)((m[5] << 8) | m[4]);
            data->mag_raw[0] = mcalc[0];
            data->mag_raw[1] = mcalc[1];
            data->mag_raw[2] = mcalc[2];

            rmx = (float)mcalc[0] * mag_lsb_per_uT * mag_asa_x;
            rmy = (float)mcalc[1] * mag_lsb_per_uT * mag_asa_y;
            rmz = (float)mcalc[2] * mag_lsb_per_uT * mag_asa_z;

#if MAG_CAL_ENABLE

            {
                float dx = rmx - MAG_CAL_HARD_X;
                float dy = rmy - MAG_CAL_HARD_Y;
                data->mag_x = MAG_CAL_S00 * dx + MAG_CAL_S01 * dy;
                data->mag_y = MAG_CAL_S10 * dx + MAG_CAL_S11 * dy;
                data->mag_z = rmz;
            }
#else

            data->mag_x = (rmx - calib_data.mag_offset_x) * calib_data.mag_scale_x;
            data->mag_y = (rmy - calib_data.mag_offset_y) * calib_data.mag_scale_y;
            data->mag_z = (rmz - calib_data.mag_offset_z) * calib_data.mag_scale_z;
#endif

            last_mag[0] = data->mag_x;
            last_mag[1] = data->mag_y;
            last_mag[2] = data->mag_z;
        }
    } else {

        data->mag_x = last_mag[0];
        data->mag_y = last_mag[1];
        data->mag_z = last_mag[2];
    }

    return 0;
}

static int MPU9250_ReadGyroFast(float *gx, float *gy, float *gz)
{
    uint8_t raw[6];
    if (MPU_ReadReg(MPU9250_REG_GYRO_XOUT_H, raw, 6) != HAL_OK) {
        return -1;
    }

    int16_t raw_gx = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t raw_gy = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t raw_gz = (int16_t)((raw[4] << 8) | raw[5]);
    *gx = (float)raw_gx / gyro_lsb_per_dps - calib_data.gyro_offset_x;
    *gy = (float)raw_gy / gyro_lsb_per_dps - calib_data.gyro_offset_y;
    *gz = (float)raw_gz / gyro_lsb_per_dps - calib_data.gyro_offset_z;
    return 0;
}

int MPU9250_ReadAccel(float *ax, float *ay, float *az)
{
    MPU9250_Data data;
    if (MPU9250_ReadAll(&data) != 0) return -1;
    *ax = data.accel_x; *ay = data.accel_y; *az = data.accel_z;
    return 0;
}

int MPU9250_ReadGyro(float *gx, float *gy, float *gz)
{
    if (MPU9250_ReadGyroFast(gx, gy, gz) == 0) return 0;

    MPU9250_Data data;
    if (MPU9250_ReadAll(&data) != 0) return -1;
    *gx = data.gyro_x; *gy = data.gyro_y; *gz = data.gyro_z;
    return 0;
}

int MPU9250_ReadMag(float *mx, float *my, float *mz)
{
    MPU9250_Data data;
    if (MPU9250_ReadAll(&data) != 0) return -1;
    *mx = data.mag_x; *my = data.mag_y; *mz = data.mag_z;
    return 0;
}

int MPU9250_ReadTemp(float *temp)
{
    MPU9250_Data data;
    if (MPU9250_ReadAll(&data) != 0) return -1;
    *temp = data.temperature;
    return 0;
}

void MPU9250_CalibrateGyro(uint16_t samples, MPU9250_Calib *calib)
{
    if (samples == 0 || calib == NULL) return;

    float sum_gx = 0, sum_gy = 0, sum_gz = 0;

    memset(&calib_data, 0, sizeof(MPU9250_Calib));

    for (uint16_t i = 0; i < samples; i++) {

        uint8_t raw[6];
        if (MPU_ReadReg(MPU9250_REG_GYRO_XOUT_H, raw, 6) == HAL_OK) {
            int16_t gx = (int16_t)((raw[0] << 8) | raw[1]);
            int16_t gy = (int16_t)((raw[2] << 8) | raw[3]);
            int16_t gz = (int16_t)((raw[4] << 8) | raw[5]);
            sum_gx += (float)gx / gyro_lsb_per_dps;
            sum_gy += (float)gy / gyro_lsb_per_dps;
            sum_gz += (float)gz / gyro_lsb_per_dps;
        }
        HAL_Delay(1);
    }

    calib->gyro_offset_x = sum_gx / (float)samples;
    calib->gyro_offset_y = sum_gy / (float)samples;
    calib->gyro_offset_z = sum_gz / (float)samples;

    calib->accel_offset_x = 0.0f;
    calib->accel_offset_y = 0.0f;
    calib->accel_offset_z = 0.0f;
    calib->mag_offset_x = 0.0f;
    calib->mag_offset_y = 0.0f;
    calib->mag_offset_z = 0.0f;
    calib->mag_scale_x = 1.0f;
    calib->mag_scale_y = 1.0f;
    calib->mag_scale_z = 1.0f;

    memcpy(&calib_data, calib, sizeof(MPU9250_Calib));
}

void MPU9250_SetCalibration(const MPU9250_Calib *calib)
{
    if (calib) {
        memcpy(&calib_data, calib, sizeof(MPU9250_Calib));
    }
}

const MPU9250_Calib *MPU9250_GetCalibration(void)
{
    return &calib_data;
}

void MPU9250_CalibrateMag(uint32_t duration_ms, MPU9250_Calib *calib)
{
    if (calib == NULL || duration_ms == 0) return;

    if (duration_ms < 3000)  duration_ms = 3000;
    if (duration_ms > 60000) duration_ms = 60000;

    float mag_x_min =  1e9f, mag_x_max = -1e9f;
    float mag_y_min =  1e9f, mag_y_max = -1e9f;
    uint32_t sample_count = 0;
    uint32_t start_tick = HAL_GetTick();
    uint32_t last_report = start_tick;

    while (HAL_GetTick() - start_tick < duration_ms) {
        float mx, my, mz;
        if (MPU9250_ReadMag(&mx, &my, &mz) == 0) {
            if (mx < mag_x_min) mag_x_min = mx;
            if (mx > mag_x_max) mag_x_max = mx;
            if (my < mag_y_min) mag_y_min = my;
            if (my > mag_y_max) mag_y_max = my;
            sample_count++;
        }
        HAL_Delay(2);

        if (HAL_GetTick() - last_report >= 1000) {
            last_report = HAL_GetTick();
            uint32_t elapsed = last_report - start_tick;
            uint32_t remaining = duration_ms - elapsed;
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
            (void)remaining;
        }
    }

    if (sample_count < 50) {
        return;
    }

    float hard_x = (mag_x_max + mag_x_min) / 2.0f;
    float hard_y = (mag_y_max + mag_y_min) / 2.0f;

    float semi_x = (mag_x_max - mag_x_min) / 2.0f;
    float semi_y = (mag_y_max - mag_y_min) / 2.0f;
    if (semi_x <= 0.0f) semi_x = 1.0f;
    if (semi_y <= 0.0f) semi_y = 1.0f;
    float avg_radius = (semi_x + semi_y) / 2.0f;
    float scale_x = avg_radius / semi_x;
    float scale_y = avg_radius / semi_y;

    calib->mag_offset_x = hard_x;
    calib->mag_offset_y = hard_y;
    calib->mag_offset_z = 0.0f;
    calib->mag_scale_x  = scale_x;
    calib->mag_scale_y  = scale_y;
    calib->mag_scale_z  = 1.0f;

    calib_data.mag_offset_x = hard_x;
    calib_data.mag_offset_y = hard_y;
    calib_data.mag_offset_z = 0.0f;
    calib_data.mag_scale_x  = scale_x;
    calib_data.mag_scale_y  = scale_y;
    calib_data.mag_scale_z  = 1.0f;
}

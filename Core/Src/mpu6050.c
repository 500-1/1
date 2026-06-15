#include "mpu6050.h"
#include <math.h>

float mp_roll  = 0.0f;
float mp_pitch = 0.0f;

static float gx_offset = 0.0f;
static float gy_offset = 0.0f;
static float gz_offset = 0.0f;

/** Write one byte to a register */
static uint8_t MPU6050_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, reg,
                             I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

/** Burst-read n bytes starting from reg */
static uint8_t MPU6050_ReadBurst(I2C_HandleTypeDef *hi2c, uint8_t reg,
                                  uint8_t *buf, uint8_t len)
{
    return HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, reg,
                            I2C_MEMADD_SIZE_8BIT, buf, len, 100);
}

/** Wake up and set ranges */
uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c)
{
    /* Wake up (clear SLEEP bit) */
    if (MPU6050_WriteReg(hi2c, MPU6050_RA_PWR_MGMT_1, 0x00) != HAL_OK)
        return 1;

    HAL_Delay(10);

    /* Gyro +/- 250 deg/s */
    if (MPU6050_WriteReg(hi2c, MPU6050_RA_GYRO_CONFIG, 0x00) != HAL_OK)
        return 1;

    /* Accel +/- 2g */
    if (MPU6050_WriteReg(hi2c, MPU6050_RA_ACCEL_CONFIG, 0x00) != HAL_OK)
        return 1;

    return 0;
}

/** Calibrate gyro offsets: average samples while stationary */
uint8_t MPU6050_Calibrate(I2C_HandleTypeDef *hi2c, uint16_t samples)
{
    int32_t sum_gx = 0, sum_gy = 0, sum_gz = 0;
    uint8_t buf[14];

    for (uint16_t i = 0; i < samples; i++) {
        if (MPU6050_ReadBurst(hi2c, MPU6050_RA_ACCEL_XOUT_H, buf, 14) != HAL_OK)
            return 1;

        sum_gx += (int16_t)((buf[8]  << 8) | buf[9]);
        sum_gy += (int16_t)((buf[10] << 8) | buf[11]);
        sum_gz += (int16_t)((buf[12] << 8) | buf[13]);

        HAL_Delay(5);
    }

    gx_offset = (float)sum_gx / samples;
    gy_offset = (float)sum_gy / samples;
    gz_offset = (float)sum_gz / samples;

    return 0;
}

/** Read sensor, compute roll & pitch with complementary filter */
void MPU6050_Update(I2C_HandleTypeDef *hi2c)
{
    uint8_t buf[14];

    if (MPU6050_ReadBurst(hi2c, MPU6050_RA_ACCEL_XOUT_H, buf, 14) != HAL_OK)
        return;

    /* Unpack raw 16-bit values (big-endian) */
    int16_t ax_raw = (buf[0]  << 8) | buf[1];
    int16_t ay_raw = (buf[2]  << 8) | buf[3];
    int16_t az_raw = (buf[4]  << 8) | buf[5];
    int16_t gx_raw = (buf[8]  << 8) | buf[9];
    int16_t gy_raw = (buf[10] << 8) | buf[11];

    /* Convert to physical units */
    float ax = ax_raw / ACCEL_SCALE;
    float ay = ay_raw / ACCEL_SCALE;
    float az = az_raw / ACCEL_SCALE;
    float gx = (gx_raw - gx_offset) / GYRO_SCALE;
    float gy = (gy_raw - gy_offset) / GYRO_SCALE;

    /* Accelerometer angles (gravity reference) */
    float accel_roll  = atan2f(ay, az) * 57.29578f;
    float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;

    /* Gyro integration */
    float gyro_roll  = mp_roll  + gx * FILTER_DT;
    float gyro_pitch = mp_pitch + gy * FILTER_DT;

    /* Complementary filter */
    mp_roll  = FILTER_ALPHA * gyro_roll  + (1.0f - FILTER_ALPHA) * accel_roll;
    mp_pitch = FILTER_ALPHA * gyro_pitch + (1.0f - FILTER_ALPHA) * accel_pitch;
}

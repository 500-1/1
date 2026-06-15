#ifndef __MPU6050_H__
#define __MPU6050_H__

#include "main.h"

/* MPU6050 I2C address (AD0 = GND) */
#define MPU6050_ADDR       (0xD0)

/* Register addresses */
#define MPU6050_RA_PWR_MGMT_1   0x6B
#define MPU6050_RA_GYRO_CONFIG  0x1B
#define MPU6050_RA_ACCEL_CONFIG 0x1C
#define MPU6050_RA_ACCEL_XOUT_H 0x3B

/* Scale factors */
#define ACCEL_SCALE  (16384.0f)
#define GYRO_SCALE   (131.0f)

/* Complementary filter settings */
#define FILTER_ALPHA  (0.98f)
#define FILTER_DT     (0.0005f)

/* Euler angles (deg) */
extern float mp_roll;
extern float mp_pitch;

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c);
uint8_t MPU6050_Calibrate(I2C_HandleTypeDef *hi2c, uint16_t samples);
void    MPU6050_Update(I2C_HandleTypeDef *hi2c);

#endif

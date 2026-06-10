#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>

/*
 * MPU6050 I2C addresses
 * AD0 low  -> 0x68
 * AD0 high -> 0x69
 */
#define MPU6050_ADDR        0x68
#define MPU6050_ALT_ADDR    0x69

/*
 * MPU6050 register addresses
 */
#define CONFIG              0x1A
#define GYRO_CONFIG         0x1B
#define ACCEL_CONFIG        0x1C

#define PWR_MGMT_1          0x6B
#define PWR_MGMT_2          0x6C

#define ACCEL_XOUT_H        0x3B
#define WHO_AM_I            0x75

typedef struct {
    int16_t ax_raw;
    int16_t ay_raw;
    int16_t az_raw;

    int16_t temp_raw;

    int16_t gx_raw;
    int16_t gy_raw;
    int16_t gz_raw;

    float ax_g;
    float ay_g;
    float az_g;

    float temp_c;

    float gx_dps;
    float gy_dps;
    float gz_dps;
} mpu6050_data_t;

/*
 * Global IMU address selected after setup.
 * It will be either 0x68 or 0x69 if the sensor is found.
 */
extern uint8_t g_imu_addr;

bool mpu6050_setup(void);
void mpu6050_read_all(uint8_t addr, mpu6050_data_t *data);

#endif
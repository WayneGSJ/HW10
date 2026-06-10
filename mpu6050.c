#include "mpu6050.h"
#include "hardware/i2c.h"

#define IMU_I2C_BUS i2c0

uint8_t g_imu_addr = MPU6050_ADDR;

static void write_register(uint8_t device_addr, uint8_t register_addr, uint8_t data) {
    uint8_t packet[2];

    packet[0] = register_addr;
    packet[1] = data;

    i2c_write_blocking(IMU_I2C_BUS, device_addr, packet, 2, false);
}

static uint8_t read_register(uint8_t device_addr, uint8_t register_addr) {
    uint8_t result = 0;

    i2c_write_blocking(IMU_I2C_BUS, device_addr, &register_addr, 1, true);
    i2c_read_blocking(IMU_I2C_BUS, device_addr, &result, 1, false);

    return result;
}

static void read_registers(uint8_t device_addr, uint8_t first_register, uint8_t *data, size_t length) {
    i2c_write_blocking(IMU_I2C_BUS, device_addr, &first_register, 1, true);
    i2c_read_blocking(IMU_I2C_BUS, device_addr, data, length, false);
}

static int16_t bytes_to_int16(uint8_t msb, uint8_t lsb) {
    uint16_t combined = ((uint16_t)msb << 8) | lsb;
    return (int16_t)combined;
}

static bool valid_who_am_i(uint8_t value) {
    return value == 0x68 || value == 0x98;
}

static uint8_t find_mpu6050(void) {
    uint8_t id_value;

    id_value = read_register(MPU6050_ADDR, WHO_AM_I);
    if (valid_who_am_i(id_value)) {
        return MPU6050_ADDR;
    }

    id_value = read_register(MPU6050_ALT_ADDR, WHO_AM_I);
    if (valid_who_am_i(id_value)) {
        return MPU6050_ALT_ADDR;
    }

    return 0xFF;
}

static void configure_mpu6050(uint8_t device_addr) {
    /*
     * Wake up the MPU6050.
     * ACCEL_CONFIG = 0x00 gives +/- 2g range.
     * GYRO_CONFIG  = 0x18 gives +/- 2000 deg/s range.
     */
    write_register(device_addr, PWR_MGMT_1, 0x00);
    write_register(device_addr, ACCEL_CONFIG, 0x00);
    write_register(device_addr, GYRO_CONFIG, 0x18);
}

bool mpu6050_setup(void) {
    g_imu_addr = find_mpu6050();

    if (g_imu_addr == 0xFF) {
        return false;
    }

    configure_mpu6050(g_imu_addr);

    return true;
}

void mpu6050_read_all(uint8_t addr, mpu6050_data_t *data) {
    uint8_t raw_data[14];

    read_registers(addr, ACCEL_XOUT_H, raw_data, 14);

    data->ax_raw   = bytes_to_int16(raw_data[0],  raw_data[1]);
    data->ay_raw   = bytes_to_int16(raw_data[2],  raw_data[3]);
    data->az_raw   = bytes_to_int16(raw_data[4],  raw_data[5]);
    data->temp_raw = bytes_to_int16(raw_data[6],  raw_data[7]);
    data->gx_raw   = bytes_to_int16(raw_data[8],  raw_data[9]);
    data->gy_raw   = bytes_to_int16(raw_data[10], raw_data[11]);
    data->gz_raw   = bytes_to_int16(raw_data[12], raw_data[13]);

    /*
     * Scale factors:
     * +/-2g accel range:       16384 LSB/g
     * +/-2000 dps gyro range:  131 LSB/(deg/s)
     */
    data->ax_g = data->ax_raw / 16384.0f;
    data->ay_g = data->ay_raw / 16384.0f;
    data->az_g = data->az_raw / 16384.0f;

    data->temp_c = data->temp_raw / 340.0f + 36.53f;

    data->gx_dps = data->gx_raw / 131.0f;
    data->gy_dps = data->gy_raw / 131.0f;
    data->gz_dps = data->gz_raw / 131.0f;
}
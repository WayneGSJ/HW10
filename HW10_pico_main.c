#include <stdio.h>
#include <stdbool.h>

#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"

#include "mpu6050.h"

#define IMU_I2C          i2c0
#define SDA_PIN          0
#define SCL_PIN          1
#define I2C_SPEED        400000

#define USER_BUTTON      14
#define STATUS_LED       16

#define OUTPUT_DELAY_MS  30

static void setup_button(void) {
    gpio_init(USER_BUTTON);
    gpio_set_dir(USER_BUTTON, GPIO_IN);
    gpio_pull_up(USER_BUTTON);
}

static void setup_led(void) {
    gpio_init(STATUS_LED);
    gpio_set_dir(STATUS_LED, GPIO_OUT);
    gpio_put(STATUS_LED, 0);
}

static void setup_i2c_bus(void) {
    i2c_init(IMU_I2C, I2C_SPEED);

    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);

    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);
}

static int read_button_state(void) {
    /*
     * The button is connected to ground.
     * With the internal pull-up enabled:
     * not pressed = 1
     * pressed     = 0
     */
    if (gpio_get(USER_BUTTON) == 0) {
        return 1;
    }

    return 0;
}

static void blink_error_forever(void) {
    while (true) {
        gpio_put(STATUS_LED, 1);
        sleep_ms(100);

        gpio_put(STATUS_LED, 0);
        sleep_ms(100);
    }
}

static void send_csv_packet(mpu6050_data_t *imu, int button_value) {
    printf("%.3f,%.3f,%d\n", imu->ax_g, imu->ay_g, button_value);
}

int main(void) {
    stdio_init_all();

    /*
     * Wait for USB serial connection to be ready.
     * This makes the first printed data easier to see on the PC side.
     */
    sleep_ms(2000);

    setup_button();
    setup_led();
    setup_i2c_bus();

    sleep_ms(50);

    if (!mpu6050_setup()) {
        blink_error_forever();
    }

    mpu6050_data_t imu_data;
    bool led_on = false;

    while (true) {
        mpu6050_read_all(g_imu_addr, &imu_data);

        int button_value = read_button_state();

        led_on = !led_on;
        gpio_put(STATUS_LED, led_on);

        send_csv_packet(&imu_data, button_value);

        sleep_ms(OUTPUT_DELAY_MS);
    }

    return 0;
}
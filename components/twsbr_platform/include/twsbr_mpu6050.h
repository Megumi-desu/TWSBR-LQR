/*
 * twsbr_mpu6050.h - MPU6050 (or MPU-6500) on driver/i2c_master.h
 *
 * Call mpu_init() and mpu_int_init() from the control task (core 1), so the I2C
 * and INT interrupts are allocated on that core.
 */
#pragma once

#include <stdint.h>

#include "esp_err.h"

typedef struct {
    uint8_t who_am_i;
    float bias_gx_dps;
    float bias_gy_dps;
    float bias_gz_dps;
} mpu_info_t;

typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
} mpu_raw_t;

/* I2C bus, WHO_AM_I (0x68 or 0x70) and sensor configuration. */
esp_err_t mpu_init(mpu_info_t *info);

/* Data-ready INT on PIN_MPU_INT; the ISR only stores a timestamp and a count. */
esp_err_t mpu_int_init(void);

/* Blocks until one still calibration succeeds; ESP_FAIL after max_attempts. */
esp_err_t mpu_calibrate_gyro(mpu_info_t *info, int max_attempts);

esp_err_t mpu_read_raw(mpu_raw_t *out);

void mpu_int_get(int64_t *last_us, uint32_t *count);

const char *mpu_chip_name(uint8_t who_am_i);

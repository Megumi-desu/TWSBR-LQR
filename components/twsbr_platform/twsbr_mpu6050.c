/*
 * twsbr_mpu6050.c - ported from Testing-TWSBR/main/mpu6050.c and imu_setup.c
 */
#include "twsbr_mpu6050.h"

#include <stdbool.h>
#include <stddef.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "twsbr_config.h"

#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_CONFIG2   0x1D    /* MPU-6500 only */
#define REG_INT_PIN_CFG     0x37
#define REG_INT_ENABLE      0x38
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

#define WHO_MPU6050         0x68
#define WHO_MPU6500         0x70

#define VAL_PWR_MGMT_1      0x01    /* wake up, clock = gyro X PLL */
#define VAL_GYRO_CONFIG     0x08    /* +/-500 dps */
#define VAL_ACCEL_CONFIG    0x00    /* +/-2 g */
#define VAL_INT_PIN_CFG     0x00    /* active high, push-pull, 50 us pulse */
#define VAL_INT_ENABLE      0x01    /* DATA_RDY_EN */

#define BURST_LEN           14

static const char *TAG = "mpu";

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;

static portMUX_TYPE s_int_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t s_int_last_us;
static volatile uint32_t s_int_count;

static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), TWSBR_I2C_TIMEOUT_MS);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, data, len, TWSBR_I2C_TIMEOUT_MS);
}

const char *mpu_chip_name(uint8_t who_am_i)
{
    if (who_am_i == WHO_MPU6050) {
        return "MPU6050";
    }
    if (who_am_i == WHO_MPU6500) {
        return "MPU-6500";
    }
    return "unknown";
}

esp_err_t mpu_init(mpu_info_t *info)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = TWSBR_I2C_PORT,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        return err;
    }
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_I2C_ADDR,
        .scl_speed_hz = TWSBR_I2C_SCL_HZ,
    };
    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t who = 0;
    err = read_regs(REG_WHO_AM_I, &who, 1);
    if (err != ESP_OK) {
        return err;
    }
    info->who_am_i = who;
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X (%s)", who, mpu_chip_name(who));
    if (who != WHO_MPU6050 && who != WHO_MPU6500) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    err = write_reg(REG_PWR_MGMT_1, VAL_PWR_MGMT_1);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(100));     /* gyro start-up */

    const uint8_t seq[][2] = {
        { REG_SMPLRT_DIV,   MPU_SMPLRT_DIV },
        { REG_CONFIG,       MPU_DLPF_CFG },
        { REG_GYRO_CONFIG,  VAL_GYRO_CONFIG },
        { REG_ACCEL_CONFIG, VAL_ACCEL_CONFIG },
        { REG_INT_PIN_CFG,  VAL_INT_PIN_CFG },
        { REG_INT_ENABLE,   VAL_INT_ENABLE },
    };
    for (size_t i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
        err = write_reg(seq[i][0], seq[i][1]);
        if (err != ESP_OK) {
            return err;
        }
    }
    if (who == WHO_MPU6500) {
        err = write_reg(REG_ACCEL_CONFIG2, MPU_DLPF_CFG);
        if (err != ESP_OK) {
            return err;
        }
    }
    vTaskDelay(pdMS_TO_TICKS(50));      /* DLPF settling */
    return ESP_OK;
}

static inline int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

esp_err_t mpu_read_raw(mpu_raw_t *out)
{
    uint8_t b[BURST_LEN];
    const esp_err_t err = read_regs(REG_ACCEL_XOUT_H, b, sizeof(b));
    if (err != ESP_OK) {
        return err;
    }
    out->ax = be16(&b[0]);
    out->ay = be16(&b[2]);
    out->az = be16(&b[4]);
    out->gx = be16(&b[8]);
    out->gy = be16(&b[10]);
    out->gz = be16(&b[12]);
    return ESP_OK;
}

static void IRAM_ATTR mpu_int_isr(void *arg)
{
    (void)arg;
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_int_mux);
    s_int_last_us = now;
    s_int_count = s_int_count + 1U;
    portEXIT_CRITICAL_ISR(&s_int_mux);
}

esp_err_t mpu_int_init(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << PIN_MPU_INT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_POSEDGE,
    };
    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) {
        return err;
    }
    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    return gpio_isr_handler_add(PIN_MPU_INT, mpu_int_isr, NULL);
}

void mpu_int_get(int64_t *last_us, uint32_t *count)
{
    portENTER_CRITICAL(&s_int_mux);
    const int64_t t = s_int_last_us;
    const uint32_t c = s_int_count;
    portEXIT_CRITICAL(&s_int_mux);
    *last_us = t;
    *count = c;
}

/* One calibration attempt; true if the robot was still and there was no I2C error. */
static bool calibrate_once(mpu_info_t *info)
{
    int32_t sum[3] = { 0 };
    int16_t lo[6], hi[6];
    for (int i = 0; i < 6; i++) {
        lo[i] = INT16_MAX;
        hi[i] = INT16_MIN;
    }

    TickType_t last_wake = xTaskGetTickCount();
    for (int n = 0; n < CAL_N_SAMPLES; n++) {
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CAL_PERIOD_MS));
        mpu_raw_t r;
        const esp_err_t err = mpu_read_raw(&r);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "calibration: I2C error (%s)", esp_err_to_name(err));
            return false;
        }
        const int16_t v[6] = { r.ax, r.ay, r.az, r.gx, r.gy, r.gz };
        for (int i = 0; i < 6; i++) {
            if (v[i] < lo[i]) {
                lo[i] = v[i];
            }
            if (v[i] > hi[i]) {
                hi[i] = v[i];
            }
        }
        sum[0] += r.gx;
        sum[1] += r.gy;
        sum[2] += r.gz;
    }

    for (int i = 0; i < 6; i++) {
        const float span = (float)((int32_t)hi[i] - (int32_t)lo[i]);
        const bool moving = (i < 3) ? (span / MPU_ACC_LSB_PER_G > CAL_ACC_RANGE_MAX_G)
                                    : (span / MPU_GYRO_LSB_PER_DPS > CAL_GYRO_RANGE_MAX_DPS);
        if (moving) {
            ESP_LOGW(TAG, "calibration rejected: the robot moved (axis %d)", i);
            return false;
        }
    }

    const float n = (float)CAL_N_SAMPLES;
    info->bias_gx_dps = ((float)sum[0] / n) / MPU_GYRO_LSB_PER_DPS;
    info->bias_gy_dps = ((float)sum[1] / n) / MPU_GYRO_LSB_PER_DPS;
    info->bias_gz_dps = ((float)sum[2] / n) / MPU_GYRO_LSB_PER_DPS;
    return true;
}

esp_err_t mpu_calibrate_gyro(mpu_info_t *info, int max_attempts)
{
    ESP_LOGI(TAG, "gyro bias calibration, keep the robot STILL");
    for (int attempt = 1; attempt <= max_attempts; attempt++) {
        if (calibrate_once(info)) {
            ESP_LOGI(TAG, "gyro bias [dps]: gx=%.4f gy=%.4f gz=%.4f", (double)info->bias_gx_dps,
                     (double)info->bias_gy_dps, (double)info->bias_gz_dps);
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(CAL_RETRY_DELAY_MS));
    }
    return ESP_FAIL;
}

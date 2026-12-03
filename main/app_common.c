/*
 * app_common.c - see app_common.h
 */
#include "app_common.h"

#include <stdarg.h>
#include <stdio.h>

#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "twsbr_config.h"
#include "twsbr_led.h"
#include "twsbr_motor.h"

void text_init(text_t *t, char *buf, size_t size)
{
    t->buf = buf;
    t->size = size;
    t->len = 0;
    t->overflow = false;
    buf[0] = '\0';
}

void text_add(text_t *t, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(t->buf + t->len, t->size - t->len, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= t->size - t->len) {
        t->overflow = true;
        t->buf[t->len] = '\0';
    } else {
        t->len += (size_t)n;
    }
}

void app_header_common(text_t *t, const platform_info_t *info, const char *record_type,
                       const char *app, float vs_start)
{
    const esp_app_desc_t *desc = esp_app_get_description();
    esp_chip_info_t chip;
    esp_chip_info(&chip);

    text_add(t, "record_type: %s\napp: %s\n", record_type, app);
    text_add(t, "firmware_name: %s\nfirmware_version: %s\ngit: none\n",
             desc->project_name, desc->version);
    text_add(t, "build_date: %s %s\nidf_version: %s\nchip_revision: %u\n",
             desc->date, desc->time, desc->idf_ver, (unsigned)chip.revision);
    text_add(t, "ts_s: %.6f\nfreertos_hz: %u\ncpu_mhz: %u\n", (double)CTRL_TS_S,
             (unsigned)configTICK_RATE_HZ, (unsigned)CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);

    text_add(t, "theta_pos: forward\nu_pos: forward\nx_pos: forward\nyaw_pos: ccw_from_top\n");
    text_add(t, "encoder_counts: signed\nsign_motor_l: %.0f\nsign_motor_r: %.0f\n",
             (double)SIGN_MOTOR_L, (double)SIGN_MOTOR_R);
    text_add(t, "sign_enc_l: %d\nsign_enc_r: %d\n", SIGN_ENC_L, SIGN_ENC_R);
    text_add(t, "sign_sx: %.0f\nsign_sy: %.0f\nsign_sz: %.0f\nsign_syaw: %.0f\n",
             (double)SIGN_SX, (double)SIGN_SY, (double)SIGN_SZ, (double)SIGN_SYAW);

    text_add(t, "pins_motor_l: %d,%d\npins_motor_r: %d,%d\n",
             (int)PIN_MOTOR_L_IN1, (int)PIN_MOTOR_L_IN2,
             (int)PIN_MOTOR_R_IN1, (int)PIN_MOTOR_R_IN2);
    text_add(t, "pins_enc_l: %d,%d\npins_enc_r: %d,%d\n",
             (int)PIN_ENC_L_A, (int)PIN_ENC_L_B, (int)PIN_ENC_R_A, (int)PIN_ENC_R_B);
    text_add(t, "pins_i2c: %d,%d\npin_imu_int: %d\n",
             (int)PIN_I2C_SDA, (int)PIN_I2C_SCL, (int)PIN_MPU_INT);
    text_add(t, "pins_sd: %d,%d,%d,%d\npin_vbat: %d\n", (int)PIN_SD_SCK, (int)PIN_SD_MISO,
             (int)PIN_SD_MOSI, (int)PIN_SD_CS, (int)PIN_VBAT_ADC);

    text_add(t, "cpr_wheel: %.2f\nr_m: %.6f\nr_source: %s\n", (double)ENC_COUNTS_PER_REV,
             (double)WHEEL_RADIUS_M, WHEEL_RADIUS_SOURCE);
    text_add(t, "wheel_mass_kg: %.4f\nbody_mass_kg: %.4f\nip_kgm2: %.6f\n",
             (double)WHEEL_MASS_KG, (double)BODY_MASS_KG, (double)BODY_IP_KGM2);
    text_add(t, "iw_kgm2: not_measured\nl_m: %.4f\n", (double)BODY_COM_L_M);
    text_add(t, "vm_source: %s\n", VM_SOURCE_TEXT);

    text_add(t, "imu_chip: %s\nwho_am_i: 0x%02X\nsmplrt_div: %d\ndlpf_cfg: %d\n",
             mpu_chip_name(info->imu.who_am_i), info->imu.who_am_i, MPU_SMPLRT_DIV, MPU_DLPF_CFG);
    text_add(t, "gyro_fs_dps: %d\naccel_fs_g: %d\ngyro_lsb_per_dps: %.1f\naccel_lsb_per_g: %.1f\n",
             MPU_GYRO_FS_DPS, MPU_ACCEL_FS_G, (double)MPU_GYRO_LSB_PER_DPS,
             (double)MPU_ACC_LSB_PER_G);
    text_add(t, "gyro_bias_x_dps: %.5f\ngyro_bias_y_dps: %.5f\ngyro_bias_z_dps: %.5f\n",
             (double)info->imu.bias_gx_dps, (double)info->imu.bias_gy_dps,
             (double)info->imu.bias_gz_dps);
    text_add(t, "tau_cf_s: %.4f\nphi0_rad: %.6f\nphi0_status: not_measured\n",
             (double)CF_TAU_S, (double)PHI0_RAD);

    text_add(t, "adc_atten_db: 6\nadc_bits: 12\nadc_cali: %s\nvbat_divider: %.4f\nvbat_n_avg: %d\n",
             info->adc_cali_efuse ? "efuse" : "default_vref", (double)VBAT_DIVIDER_RATIO,
             VBAT_N_AVG);
    text_add(t, "pwm_hz: %u\npwm_bits: %u\ndecay: slow\nvc_l_v: not_measured\nvc_r_v: not_measured\n",
             (unsigned)MOTOR_PWM_FREQ_HZ, (unsigned)MOTOR_PWM_RES_BITS);
    text_add(t, "va_source: nominal\nvs_nominal_v: %.4f\n", (double)VS_NOMINAL_V);
    text_add(t, "vs_start_v: %.4f\n", (double)vs_start);
}

void app_halt(const char *msg, esp_err_t err)
{
    (void)motor_disable_all();
    led_set(LED_BLINK_FAST);
    for (;;) {
        ESP_LOGE("app", "HALTED: %s (%s). Motors are off. Press EN after fixing.",
                 msg, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

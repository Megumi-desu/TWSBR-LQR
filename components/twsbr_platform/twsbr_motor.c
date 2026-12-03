/*
 * twsbr_motor.c - ported from Testing-TWSBR/main/motor.c
 *
 * Difference from the reference: duty 0 is brake (both inputs 1), and coast is a
 * separate call (AT8236 datasheet table 1).
 */
#include "twsbr_motor.h"

#include <math.h>
#include <stdint.h>

#include "driver/ledc.h"
#include "twsbr_config.h"

#define MOTOR_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define MOTOR_LEDC_TIMER    LEDC_TIMER_0

typedef struct {
    int gpio_in1;
    int gpio_in2;
    ledc_channel_t ch_in1;
    ledc_channel_t ch_in2;
    float sign;
} motor_hw_t;

static const motor_hw_t s_hw[MOTOR_COUNT] = {
    [MOTOR_L] = { PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, LEDC_CHANNEL_0, LEDC_CHANNEL_1, SIGN_MOTOR_L },
    [MOTOR_R] = { PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, LEDC_CHANNEL_2, LEDC_CHANNEL_3, SIGN_MOTOR_R },
};

static esp_err_t set_channel(ledc_channel_t ch, uint32_t duty)
{
    esp_err_t err = ledc_set_duty(MOTOR_LEDC_MODE, ch, duty);
    if (err == ESP_OK) {
        err = ledc_update_duty(MOTOR_LEDC_MODE, ch);
    }
    return err;
}

static esp_err_t set_pair(motor_side_t side, uint32_t in1, uint32_t in2)
{
    const esp_err_t e1 = set_channel(s_hw[side].ch_in1, in1);
    const esp_err_t e2 = set_channel(s_hw[side].ch_in2, in2);
    return (e1 != ESP_OK) ? e1 : e2;
}

static esp_err_t channel_init(int gpio, ledc_channel_t ch)
{
    const ledc_channel_config_t cfg = {
        .gpio_num = gpio,
        .speed_mode = MOTOR_LEDC_MODE,
        .channel = ch,
        .timer_sel = MOTOR_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    return ledc_channel_config(&cfg);
}

esp_err_t motor_init(void)
{
    const ledc_timer_config_t tcfg = {
        .speed_mode = MOTOR_LEDC_MODE,
        .duty_resolution = (ledc_timer_bit_t)MOTOR_PWM_RES_BITS,
        .timer_num = MOTOR_LEDC_TIMER,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&tcfg);
    for (int m = 0; m < MOTOR_COUNT && err == ESP_OK; m++) {
        err = channel_init(s_hw[m].gpio_in1, s_hw[m].ch_in1);
        if (err == ESP_OK) {
            err = channel_init(s_hw[m].gpio_in2, s_hw[m].ch_in2);
        }
    }
    return err;
}

float motor_quantize(float duty)
{
    if (isnan(duty)) {
        return 0.0f;
    }
    float mag = fabsf(duty);
    if (mag > 1.0f) {
        mag = 1.0f;
    }
    const float q = roundf(mag * (float)MOTOR_PWM_MAX_DUTY) / (float)MOTOR_PWM_MAX_DUTY;
    if (q == 0.0f) {
        return 0.0f;
    }
    return (duty > 0.0f) ? q : -q;
}

esp_err_t motor_set_duty(motor_side_t side, float duty)
{
    if ((int)side < 0 || side >= MOTOR_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    const float u_drv = s_hw[side].sign * motor_quantize(duty);
    const uint32_t off = MOTOR_PWM_MAX_DUTY -
                         (uint32_t)(fabsf(u_drv) * (float)MOTOR_PWM_MAX_DUTY + 0.5f);
    uint32_t in1 = MOTOR_PWM_MAX_DUTY;      /* duty 0: both high = brake */
    uint32_t in2 = MOTOR_PWM_MAX_DUTY;
    if (u_drv > 0.0f) {
        in2 = off;                          /* AT8236 "forward" */
    } else if (u_drv < 0.0f) {
        in1 = off;                          /* AT8236 "reverse" */
    }
    const esp_err_t err = set_pair(side, in1, in2);
    if (err != ESP_OK) {
        (void)set_pair(side, 0U, 0U);
    }
    return err;
}

esp_err_t motor_disable(motor_side_t side)
{
    if ((int)side < 0 || side >= MOTOR_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    return set_pair(side, 0U, 0U);
}

esp_err_t motor_disable_all(void)
{
    const esp_err_t e1 = motor_disable(MOTOR_L);
    const esp_err_t e2 = motor_disable(MOTOR_R);
    return (e1 != ESP_OK) ? e1 : e2;
}

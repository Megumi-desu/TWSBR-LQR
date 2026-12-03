/*
 * twsbr_encoder.c - ported from Testing-TWSBR/main/encoder.c
 *
 * One PCNT unit per encoder, two channels (x4). Overflow is accumulated through
 * watch points. The 1 us glitch filter also rejects the ~80 ns low pulses that the
 * ESP32 ADC errata puts on GPIO36/39 (right encoder).
 */
#include "twsbr_encoder.h"

#include <stddef.h>

#include "driver/pulse_cnt.h"
#include "twsbr_config.h"

#define ENC_PCNT_LIMIT      30000
#define ENC_N               2

static const int s_pin_a[ENC_N] = { PIN_ENC_L_A, PIN_ENC_R_A };
static const int s_pin_b[ENC_N] = { PIN_ENC_L_B, PIN_ENC_R_B };
static const int32_t s_sign[ENC_N] = { SIGN_ENC_L, SIGN_ENC_R };

static pcnt_unit_handle_t s_unit[ENC_N];
static int32_t s_zero[ENC_N];

static esp_err_t unit_init(int i)
{
    const pcnt_unit_config_t ucfg = {
        .low_limit = -ENC_PCNT_LIMIT,
        .high_limit = ENC_PCNT_LIMIT,
        .flags.accum_count = 1,
    };
    pcnt_unit_handle_t unit = NULL;
    esp_err_t err = pcnt_new_unit(&ucfg, &unit);
    if (err != ESP_OK) {
        return err;
    }

    const pcnt_glitch_filter_config_t fcfg = { .max_glitch_ns = ENC_GLITCH_NS };
    err = pcnt_unit_set_glitch_filter(unit, &fcfg);

    const pcnt_chan_config_t a_cfg = { .edge_gpio_num = s_pin_a[i], .level_gpio_num = s_pin_b[i] };
    const pcnt_chan_config_t b_cfg = { .edge_gpio_num = s_pin_b[i], .level_gpio_num = s_pin_a[i] };
    pcnt_channel_handle_t ch_a = NULL;
    pcnt_channel_handle_t ch_b = NULL;
    if (err == ESP_OK) {
        err = pcnt_new_channel(unit, &a_cfg, &ch_a);
    }
    if (err == ESP_OK) {
        err = pcnt_new_channel(unit, &b_cfg, &ch_b);
    }
    if (err == ESP_OK) {
        err = pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                           PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    }
    if (err == ESP_OK) {
        err = pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                            PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    }
    if (err == ESP_OK) {
        err = pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                           PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    }
    if (err == ESP_OK) {
        err = pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                            PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_add_watch_point(unit, -ENC_PCNT_LIMIT);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_add_watch_point(unit, ENC_PCNT_LIMIT);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_enable(unit);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_clear_count(unit);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_start(unit);
    }
    if (err == ESP_OK) {
        s_unit[i] = unit;
    }
    return err;
}

esp_err_t encoder_init(void)
{
    esp_err_t err = unit_init(0);
    if (err == ESP_OK) {
        err = unit_init(1);
    }
    return err;
}

static esp_err_t read_counts(int32_t out[ENC_N])
{
    for (int i = 0; i < ENC_N; i++) {
        if (s_unit[i] == NULL) {
            return ESP_ERR_INVALID_STATE;
        }
        int v = 0;
        const esp_err_t err = pcnt_unit_get_count(s_unit[i], &v);
        if (err != ESP_OK) {
            return err;
        }
        out[i] = (int32_t)v;
    }
    return ESP_OK;
}

esp_err_t encoder_read(int32_t *n_left, int32_t *n_right)
{
    int32_t c[ENC_N];
    const esp_err_t err = read_counts(c);
    if (err == ESP_OK) {
        *n_left = s_sign[0] * (c[0] - s_zero[0]);
        *n_right = s_sign[1] * (c[1] - s_zero[1]);
    }
    return err;
}

esp_err_t encoder_zero(void)
{
    int32_t c[ENC_N];
    const esp_err_t err = read_counts(c);
    if (err == ESP_OK) {
        s_zero[0] = c[0];
        s_zero[1] = c[1];
    }
    return err;
}

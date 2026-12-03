/*
 * twsbr_encoder.h - two quadrature encoders on PCNT (x4)
 *
 * Counts are returned in the ROBOT frame (already multiplied by SIGN_ENC_x,
 * + = forward), relative to the last encoder_zero().
 */
#pragma once

#include <stdint.h>

#include "esp_err.h"

esp_err_t encoder_init(void);
esp_err_t encoder_read(int32_t *n_left, int32_t *n_right);
esp_err_t encoder_zero(void);

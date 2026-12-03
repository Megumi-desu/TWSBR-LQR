/*
 * twsbr_vbat.h - motor supply voltage (AT8236 VM) through ADC1 on GPIO32
 *
 * Call from one task only (the oneshot driver is not thread-safe).
 */
#pragma once

#include <stdbool.h>

#include "esp_err.h"

esp_err_t vbat_init(void);

/* Mean of VBAT_N_AVG conversions, converted to supply volts. No filtering. */
esp_err_t vbat_read(float *volts);

/* true if the eFuse calibration is used, false if the default Vref is used */
bool vbat_cali_from_efuse(void);

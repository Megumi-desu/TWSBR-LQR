/*
 * twsbr_led.h - built-in LED (GPIO2) status
 */
#pragma once

#include "esp_err.h"

typedef enum {
    LED_OFF = 0,        /* not recording */
    LED_ON,             /* recording */
    LED_BLINK_SLOW,     /* 2 Hz: file closed correctly */
    LED_BLINK_FAST,     /* 10 Hz: SD write error */
} led_mode_t;

esp_err_t led_init(void);
void led_set(led_mode_t mode);

/*
 * twsbr_led.c - LED driven by a 50 ms esp_timer
 */
#include "twsbr_led.h"

#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_timer.h"
#include "twsbr_config.h"

#define LED_TICK_US     50000U

static atomic_int s_mode;
static esp_timer_handle_t s_timer;

static void led_tick(void *arg)
{
    (void)arg;
    static uint32_t n;
    n++;
    int level = 0;
    switch ((led_mode_t)atomic_load(&s_mode)) {
    case LED_ON:
        level = 1;
        break;
    case LED_BLINK_SLOW:
        level = (int)((n / 5U) & 1U);       /* 250 ms on, 250 ms off */
        break;
    case LED_BLINK_FAST:
        level = (int)(n & 1U);              /* 50 ms on, 50 ms off */
        break;
    default:
        level = 0;
        break;
    }
    (void)gpio_set_level(PIN_LED_BUILTIN, (uint32_t)level);
}

esp_err_t led_init(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << PIN_LED_BUILTIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) {
        return err;
    }
    atomic_store(&s_mode, (int)LED_OFF);
    const esp_timer_create_args_t args = { .callback = led_tick, .name = "led" };
    err = esp_timer_create(&args, &s_timer);
    if (err != ESP_OK) {
        return err;
    }
    return esp_timer_start_periodic(s_timer, LED_TICK_US);
}

void led_set(led_mode_t mode)
{
    atomic_store(&s_mode, (int)mode);
}

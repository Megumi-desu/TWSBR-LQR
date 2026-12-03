/*
 * main.c - TWSBR discrete LQR firmware (Shinta)
 *
 * First action: motor pins LOW (coast). The motors are driven only by lqr_engine.c
 * inside the control cycle, and only during a run started from the console.
 */
#include "app_common.h"
#include "app_lqr.h"
#include "twsbr_led.h"
#include "twsbr_safe_io.h"

void app_main(void)
{
    safe_outputs_init();
    const esp_err_t err = led_init();
    if (err != ESP_OK) {
        app_halt("LED init failed", err);
    }
    app_lqr_run();
}

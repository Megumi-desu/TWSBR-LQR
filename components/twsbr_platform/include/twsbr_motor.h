/*
 * twsbr_motor.h - two motors through the AT8236, LEDC PWM
 *
 * Duty is in the ROBOT frame: + = forward. The sign factors are applied inside.
 *   motor_set_duty(d != 0) : slow decay (drive / brake)
 *   motor_set_duty(0)      : IN1 = IN2 = 1, brake (proposal 3.2), V_a = 0
 *   motor_disable()        : IN1 = IN2 = 0, coast; the "motor off" state
 */
#pragma once

#include "esp_err.h"

typedef enum {
    MOTOR_L = 0,
    MOTOR_R = 1,
    MOTOR_COUNT
} motor_side_t;

/* LEDC timer + 4 channels, all duty 0 (motors disabled). Call after safe_outputs_init(). */
esp_err_t motor_init(void);

/* Clamp to [-1, 1] and round to the 11-bit PWM step. NaN gives 0. */
float motor_quantize(float duty);

esp_err_t motor_set_duty(motor_side_t side, float duty);
esp_err_t motor_disable(motor_side_t side);
esp_err_t motor_disable_all(void);

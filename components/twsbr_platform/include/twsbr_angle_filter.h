/*
 * twsbr_angle_filter.h - complementary filter, proposal eq. 3.6/3.7
 *   phi_hat = a*(phi_hat + Ts*omega) + (1 - a)*phi_acc,  a = tau/(tau + Ts)
 */
#pragma once

#include <stdbool.h>

typedef struct {
    float a;
    float ts;
    float phi_hat;
    bool initialized;
} angle_filter_t;

void angle_filter_init(angle_filter_t *f, float tau_s, float ts_s);

/* phi_acc [rad], omega [rad/s]; returns phi_hat [rad] */
float angle_filter_update(angle_filter_t *f, float phi_acc, float omega);

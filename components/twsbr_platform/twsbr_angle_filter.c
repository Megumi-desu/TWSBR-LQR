/*
 * twsbr_angle_filter.c - ported from Testing-TWSBR/main/comp_filter.c
 */
#include "twsbr_angle_filter.h"

void angle_filter_init(angle_filter_t *f, float tau_s, float ts_s)
{
    f->a = tau_s / (tau_s + ts_s);
    f->ts = ts_s;
    f->phi_hat = 0.0f;
    f->initialized = false;
}

float angle_filter_update(angle_filter_t *f, float phi_acc, float omega)
{
    if (!f->initialized) {
        f->phi_hat = phi_acc;
        f->initialized = true;
    } else {
        f->phi_hat = f->a * (f->phi_hat + f->ts * omega) + (1.0f - f->a) * phi_acc;
    }
    return f->phi_hat;
}

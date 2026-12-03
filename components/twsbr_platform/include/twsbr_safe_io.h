/*
 * twsbr_safe_io.h - safe output levels, first thing in app_main
 */
#pragma once

/* All motor pins LOW (AT8236 IN1=IN2=0 = coast) and SD CS HIGH. */
void safe_outputs_init(void);

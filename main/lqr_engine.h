/*
 * lqr_engine.h - discrete LQR inside the control cycle (no printf, no SD)
 *
 * The command task starts a run with lqr_engine_send() and reads reports with
 * lqr_engine_receive(). Everything that touches the motors happens in lqr_engine_hook().
 *
 * Record fields during a run (rec80_v1, meaning also written to the header):
 *   eta = p_ref [m], u = LQR output before saturation [V], ud = u after saturation [V],
 *   duty_x = (ud + dead-zone compensation of wheel x) / VS_NOMINAL_V.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ctrl_cycle.h"

typedef enum {
    LQR_REF_BAL = 0,        /* regulator: p_ref = 0 */
    LQR_REF_STEP,
    LQR_REF_TRAP,
    LQR_REF_COUNT
} lqr_ref_t;

typedef enum {
    LQRC_START = 0,
} lqr_cmd_type_t;

typedef struct {
    lqr_cmd_type_t type;
    lqr_ref_t ref;
    float d;                /* distance [m], sign = direction */
    float k[4];
    float theta0;           /* [rad], subtracted from phi_hat */
    uint32_t stop_gen;      /* rejected if a stop came after the command */
} lqr_cmd_t;

typedef enum {
    LQRM_STARTED = 0,
    LQRM_REJECTED,
    LQRM_REF_START,
    LQRM_ENDED,             /* run over: stop key, safety or fault; motors coast */
} lqr_msg_type_t;

typedef struct {
    lqr_msg_type_t type;
    const char *note;       /* static string or NULL */
    bool safety;            /* ENDED by a limit, not by the stop key */
    bool undervoltage;      /* ENDED: supply below the limit, end the session */
    uint32_t k;
    float theta_deg;
    float p;
    float vs;
} lqr_msg_t;

void lqr_engine_init(void);
void lqr_engine_hook(const cycle_in_t *in, cycle_out_t *out);
bool lqr_engine_send(const lqr_cmd_t *cmd);
bool lqr_engine_receive(lqr_msg_t *msg);

/* U_max = VS_NOMINAL_V - max(Vdz) [V] */
float lqr_umax(void);

/* Trapezoid phase times, Eq. 2.32 (triangle if |D| < vmax^2/amax) */
void lqr_trap_times(float d, float *ta, float *tc, float *t_total, float *vpeak);

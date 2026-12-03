/*
 * lqr_engine.c - see lqr_engine.h
 *
 * Cycle k (ctrl_cycle.c): D_(k-1) is applied first, then the sensors are read and
 * this hook computes D_k, applied at the start of k+1 (one-sample delay, as in the
 * simulation of desain_lqr.m).
 */
#include "lqr_engine.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "lqr_config.h"
#include "twsbr_logger.h"
#include "twsbr_record.h"

#define PI_F            (3.14159265f)
#define DEG2RAD         (PI_F / 180.0f)
#define RAD2DEG         (180.0f / PI_F)
#define CMD_QUEUE_LEN   2
#define MSG_QUEUE_LEN   8
#define START_WAIT_CYCLES 20U       /* START waits this long for the recording to begin */

#if LQR_VEL_WIN < 1 || LQR_VEL_WIN > LQR_VEL_WIN_MAX
#error "LQR_VEL_WIN must be 1..LQR_VEL_WIN_MAX"
#endif

typedef struct {
    bool pending;           /* START received, waiting for the first recorded cycle */
    uint32_t pending_n;
    lqr_cmd_t cmd;

    bool running;
    uint32_t c;             /* cycles since the start of the run */
    float n0;               /* mean counts at the start */
    float hist[LQR_VEL_WIN + 1];
    bool ref_started;

    uint32_t vs_under_n;
    uint32_t vs_over_n;
    uint32_t imu_err_n;
    uint32_t enc_err_n;
    uint32_t vs_err_n;
} engine_t;

static engine_t s;
static const float VDZ[MOTOR_COUNT][2] = {     /* [wheel][0 = forward, 1 = backward] */
    [MOTOR_L] = { LQR_VDZ_L_FWD, LQR_VDZ_L_BWD },
    [MOTOR_R] = { LQR_VDZ_R_FWD, LQR_VDZ_R_BWD },
};

static StaticQueue_t s_cmd_buf;
static uint8_t s_cmd_store[CMD_QUEUE_LEN * sizeof(lqr_cmd_t)];
static QueueHandle_t s_cmd_q;
static StaticQueue_t s_msg_buf;
static uint8_t s_msg_store[MSG_QUEUE_LEN * sizeof(lqr_msg_t)];
static QueueHandle_t s_msg_q;

void lqr_engine_init(void)
{
    memset(&s, 0, sizeof(s));
    s_cmd_q = xQueueCreateStatic(CMD_QUEUE_LEN, sizeof(lqr_cmd_t), s_cmd_store, &s_cmd_buf);
    s_msg_q = xQueueCreateStatic(MSG_QUEUE_LEN, sizeof(lqr_msg_t), s_msg_store, &s_msg_buf);
}

bool lqr_engine_send(const lqr_cmd_t *cmd)
{
    return xQueueSend(s_cmd_q, cmd, 0) == pdTRUE;
}

bool lqr_engine_receive(lqr_msg_t *msg)
{
    return xQueueReceive(s_msg_q, msg, 0) == pdTRUE;
}

float lqr_umax(void)
{
    float m = 0.0f;
    for (int w = 0; w < MOTOR_COUNT; w++) {
        m = fmaxf(m, fmaxf(VDZ[w][0], VDZ[w][1]));
    }
    return VS_NOMINAL_V - m;
}

/* ------------------------------------------------------------------ */
/* Reference, Eq. 2.31-2.34                                            */
/* ------------------------------------------------------------------ */

void lqr_trap_times(float d, float *ta, float *tc, float *t_total, float *vpeak)
{
    const float da = fabsf(d);
    if (da >= LQR_VMAX_REF * LQR_VMAX_REF / LQR_AMAX_REF) {
        *ta = LQR_VMAX_REF / LQR_AMAX_REF;
        *tc = da / LQR_VMAX_REF - *ta;
        *vpeak = LQR_VMAX_REF;
    } else {
        *ta = sqrtf(da / LQR_AMAX_REF);
        *tc = 0.0f;
        *vpeak = LQR_AMAX_REF * *ta;
    }
    *t_total = 2.0f * *ta + *tc;
}

static void reference(lqr_ref_t ref, float d, float t, float *pr, float *vr)
{
    *pr = 0.0f;
    *vr = 0.0f;
    if (t < 0.0f || ref == LQR_REF_BAL) {
        return;
    }
    if (ref == LQR_REF_STEP) {
        *pr = d;
        return;
    }
    const float sg = (d >= 0.0f) ? 1.0f : -1.0f;
    float ta, tc, tt, vp;
    lqr_trap_times(d, &ta, &tc, &tt, &vp);
    if (t < ta) {
        *pr = 0.5f * sg * LQR_AMAX_REF * t * t;
        *vr = sg * LQR_AMAX_REF * t;
    } else if (t < ta + tc) {
        *pr = sg * vp * (t - 0.5f * ta);
        *vr = sg * vp;
    } else if (t <= tt) {
        const float rr = tt - t;
        *pr = d - 0.5f * sg * LQR_AMAX_REF * rr * rr;
        *vr = sg * LQR_AMAX_REF * rr;
    } else {
        *pr = d;
    }
}

/* Dead-zone compensation, Eq. 2.36 */
static float dz_comp(float us, float vdz_fwd, float vdz_bwd)
{
    if (us >= LQR_UEPS_V) {
        return us + vdz_fwd;
    }
    if (us <= -LQR_UEPS_V) {
        return us - vdz_bwd;
    }
    const float vdz = (us >= 0.0f) ? vdz_fwd : vdz_bwd;
    return us * (1.0f + vdz / LQR_UEPS_V);
}

/* ------------------------------------------------------------------ */

static void send_msg(lqr_msg_type_t type, const cycle_in_t *in, const char *note, bool safety,
                     bool under, float theta, float p)
{
    const lqr_msg_t m = { .type = type, .note = note, .safety = safety, .undervoltage = under,
                          .k = in->k, .theta_deg = theta * RAD2DEG, .p = p, .vs = in->vs };
    (void)xQueueSend(s_msg_q, &m, 0);
}

static void event(const cycle_in_t *in, cycle_out_t *out, const char *type, const char *note,
                  float value)
{
    const logger_event_t ev = { .type = type, .note = note, .step = 0U, .k = in->k,
                                .duty = 0.0f, .vs = in->vs, .va = 0.0f, .current_a = NAN,
                                .value = value,
                                .n = (in->n[MOTOR_L] + in->n[MOTOR_R]) / 2 };
    (void)logger_push_event(&ev);
    out->status |= REC_ST_EVENT;
}

/* End the run: motors coast now (no one-sample delay) */
static void end_run(const cycle_in_t *in, cycle_out_t *out, const char *why, bool safety,
                    bool under, float theta, float p)
{
    s.running = false;
    out->disable_now = true;
    if (safety) {
        out->status |= REC_ST_SAFETY;
    }
    event(in, out, safety ? "safety" : "end", why, theta * RAD2DEG);
    send_msg(LQRM_ENDED, in, why, safety, under, theta, p);
}

static void try_start(const cycle_in_t *in, cycle_out_t *out)
{
    if (!in->recording) {
        if (++s.pending_n > START_WAIT_CYCLES) {
            s.pending = false;
            send_msg(LQRM_REJECTED, in, "recording did not start", false, false, 0.0f, 0.0f);
        }
        return;
    }
    s.pending = false;
    const float theta = in->phi_hat - s.cmd.theta0;
    const char *why = NULL;
    if (ctrl_cycle_stop_generation() != s.cmd.stop_gen || in->user_stop) {
        why = "stop key after the command";
    } else if (!in->imu_ok || !in->enc_ok || !in->vs_ok || in->motor_fault) {
        why = "sensor or motor error";
    } else if (fabsf(theta) > LQR_ARM_DEG * DEG2RAD) {
        why = "not upright (|theta| > arm limit)";
    }
    if (why != NULL) {
        send_msg(LQRM_REJECTED, in, why, false, false, theta, 0.0f);
        return;
    }

    s.running = true;
    s.c = 0;
    s.ref_started = false;
    s.n0 = 0.5f * ((float)in->n[MOTOR_L] + (float)in->n[MOTOR_R]);
    for (int i = 0; i <= LQR_VEL_WIN; i++) {
        s.hist[i] = 0.0f;           /* robot held still at the start */
    }
    s.vs_under_n = 0;
    s.vs_over_n = 0;
    s.imu_err_n = 0;
    s.enc_err_n = 0;
    s.vs_err_n = 0;
    event(in, out, "run_start", NULL, theta * RAD2DEG);
    send_msg(LQRM_STARTED, in, NULL, false, false, theta, 0.0f);
}

void lqr_engine_hook(const cycle_in_t *in, cycle_out_t *out)
{
    /* default: both motors coast (out is zeroed by ctrl_cycle) */
    lqr_cmd_t c;
    while (xQueueReceive(s_cmd_q, &c, 0) == pdTRUE) {
        /* a second START during a run is ignored (no REJECTED: that would close the file) */
        if (c.type == LQRC_START && !s.running && !s.pending) {
            s.cmd = c;
            s.pending = true;
            s.pending_n = 0;
        }
    }
    if (s.pending) {
        try_start(in, out);
    }
    if (!s.running) {
        return;
    }

    /* ---------------------------------------------------- state, Eq. 2.18-2.19 */
    const float theta = in->phi_hat - s.cmd.theta0;
    const float omega = in->omega;
    const float n_mean = 0.5f * ((float)in->n[MOTOR_L] + (float)in->n[MOTOR_R]);
    const float phi_enc = 2.0f * PI_F * (n_mean - s.n0) / ENC_COUNTS_PER_REV;
    const float p = WHEEL_RADIUS_M * (phi_enc + theta);
    const uint32_t w = (uint32_t)LQR_VEL_WIN + 1U;
    s.hist[s.c % w] = phi_enc;
    const float dphi = (phi_enc - s.hist[(s.c + 1U) % w]) / ((float)LQR_VEL_WIN * CTRL_TS_S);
    const float pdot = WHEEL_RADIUS_M * (dphi + omega);

    float pr = 0.0f;
    float vr = 0.0f;
    const float t_ref = ((float)s.c - (float)LQR_CYCLES(LQR_PRE_S)) * CTRL_TS_S;
    reference(s.cmd.ref, s.cmd.d, t_ref, &pr, &vr);
    if (!s.ref_started && t_ref >= 0.0f && s.cmd.ref != LQR_REF_BAL) {
        s.ref_started = true;
        event(in, out, "ref_start", NULL, s.cmd.d);
        send_msg(LQRM_REF_START, in, NULL, false, false, theta, p);
    }

    /* ---------------------------------------------------------------- safety */
    s.imu_err_n = in->imu_ok ? 0U : s.imu_err_n + 1U;
    s.enc_err_n = in->enc_ok ? 0U : s.enc_err_n + 1U;
    s.vs_err_n = in->vs_ok ? 0U : s.vs_err_n + 1U;
    s.vs_under_n = (in->vs_ok && in->vs < LQR_VS_UNDER_V) ? s.vs_under_n + 1U : 0U;
    s.vs_over_n = (in->vs_ok && in->vs > LQR_VS_OVER_V) ? s.vs_over_n + 1U : 0U;

    if (in->user_stop) {
        end_run(in, out, "stop key", false, false, theta, p);
        return;
    }
    const char *why = NULL;
    bool under = false;
    if (in->motor_fault) {
        why = "motor driver error";
    } else if (fabsf(theta) > LQR_TRIP_DEG * DEG2RAD) {
        why = "|theta| above the trip limit";
    } else if (fabsf(p - pr) > LQR_TRIP_POS_M) {
        why = "|p - p_ref| above the trip limit";
    } else if (s.imu_err_n >= LQR_ERR_CYCLES || s.enc_err_n >= LQR_ERR_CYCLES ||
               s.vs_err_n >= LQR_ERR_CYCLES) {
        why = "repeated IMU / encoder / ADC errors";
    } else if (s.vs_under_n >= LQR_VS_UNDER_CYCLES) {
        why = "supply below the undervoltage limit";
        under = true;
    } else if (s.vs_over_n >= LQR_VS_OVER_CYCLES) {
        why = "supply above the overvoltage limit";
    } else if (s.c >= LQR_CYCLES(LQR_RUN_MAX_S)) {
        why = "maximum run time";
    }
    if (why != NULL) {
        end_run(in, out, why, true, under, theta, p);
        return;
    }

    /* ----------------------------------------------------- law, Eq. 3.3-3.4 */
    const float *K = s.cmd.k;
    const float u = -(K[0] * (p - pr) + K[1] * (pdot - vr) + K[2] * theta + K[3] * omega);
    const float umax = lqr_umax();
    const float us = fminf(fmaxf(u, -umax), umax);                      /* Eq. 2.35 */
    if (fabsf(u) >= umax) {
        out->status |= REC_ST_SAT;
    }
    for (int m = 0; m < MOTOR_COUNT; m++) {
        const float vcmd = dz_comp(us, VDZ[m][0], VDZ[m][1]);            /* Eq. 2.36 */
        out->next[m].drive = true;
        out->next[m].duty = vcmd / VS_NOMINAL_V;                        /* Eq. 2.37 */
    }
    out->eta = pr;
    out->u = u;
    out->ud = us;
    s.c++;
}

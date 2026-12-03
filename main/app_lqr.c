/*
 * app_lqr.c - LQR application: serial commands, one file per run
 *
 * Automatic start (default, auto:on): the next run starts by itself when the robot
 * is held upright (|theta| < LQR_ARM_DEG) for LQR_AUTO_HOLD_S. It is re-armed only
 * after the robot has been tilted beyond LQR_AUTO_REARM_DEG (laid down, or fallen),
 * so it never restarts while the operator still holds it after a stop. The stop key
 * (SPACE or x) also cancels a pending automatic start.
 * bal | step:D | trap:D choose the type of the next run (kept for the replicates).
 * Manual start (auto:off): bal | step:D | trap:D start the run at once.
 *
 * A run: the file is opened, recording starts, the engine checks |theta| < arm limit
 * and starts the LQR. The run ends with the stop key (SPACE or x) or a safety limit;
 * the motors then coast, so the operator must catch the robot. The file is closed
 * automatically.
 */
#include "app_lqr.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "app_common.h"
#include "console.h"
#include "ctrl_cycle.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lqr_config.h"
#include "lqr_engine.h"
#include "twsbr_led.h"
#include "twsbr_logger.h"

#define RAD2DEG_F   (57.2957795f)

static const char *const REF_NAME[LQR_REF_COUNT] = { "bal", "step", "trap" };

static struct {
    float k[4];
    bool k_typed;
    float theta0;
    bool theta0_measured;

    bool file_open;
    bool running;
    bool close_request;
    bool session_dead;
    lqr_ref_t ref;          /* present / last run */
    float d;
    logger_file_t file;

    bool auto_on;
    bool auto_armed;        /* the robot was tilted beyond the re-arm angle */
    int64_t upright_since;  /* esp_timer us, 0 = not upright */
    uint32_t seen_gen;      /* stop-key generation last seen by auto_poll */
    lqr_ref_t next_ref;     /* type of the next automatic run */
    float next_d;
} app;

static platform_info_t s_info;
static char s_body[TWSBR_HEADER_BYTES - 256U];

static void print_help(void)
{
    printf("#\n# TWSBR LQR (Shinta). Catch the robot when a run ends: the motors coast.\n"
           "#   SPACE or x        STOP (no Enter, always active)\n"
           "#   AUTO START (auto:on): tilt the robot beyond %.0f deg (lay it down), then hold it\n"
           "#   upright (|theta| < %.0f deg) for %.1f s -> the next run starts by itself.\n"
           "#   auto:on | auto:off   automatic / manual start\n"
           "#   bal               next run: balance at p = 0 (regulator)\n"
           "#   step:0.3          next run: balance %.1f s, then step D [m] (D < 0 = backward)\n"
           "#   trap:0.3          next run: balance %.1f s, then trapezoid D [m]\n"
           "#                     (auto:off: these start the run at once)\n"
           "#   zero              hold the robot at its balance point, measure theta0 (%.0f s)\n"
           "#   k:K1,K2,K3,K4     set the gain (V/m, V.s/m, V/rad, V.s/rad)\n"
           "#   st   h\n#\n", (double)LQR_AUTO_REARM_DEG, (double)LQR_ARM_DEG,
           (double)LQR_AUTO_HOLD_S, (double)LQR_PRE_S, (double)LQR_PRE_S, (double)LQR_ZERO_S);
}

static void print_next(void)
{
    if (app.next_ref == LQR_REF_BAL) {
        printf("# next run: bal");
    } else {
        printf("# next run: %s D=%.2f m", REF_NAME[app.next_ref], (double)app.next_d);
    }
    if (!app.auto_on) {
        printf("  (auto:off, type the command to start)\n");
    } else if (app.auto_armed) {
        printf("  (auto: hold the robot upright %.1f s to start)\n", (double)LQR_AUTO_HOLD_S);
    } else {
        printf("  (auto: tilt beyond %.0f deg first, then hold upright)\n",
               (double)LQR_AUTO_REARM_DEG);
    }
}

static void print_status(void)
{
    cycle_snapshot_t snap;
    logger_status_t st;
    ctrl_cycle_snapshot(&snap);
    logger_get_status(&st);
    printf("# K = [%.4f %.4f %.4f %.4f] (%s)\n", (double)app.k[0], (double)app.k[1],
           (double)app.k[2], (double)app.k[3], app.k_typed ? "typed" : "default");
    printf("# theta0 = %.3f deg (%s), theta now = %.2f deg, vs = %.3f V, Umax = %.2f V\n",
           (double)(app.theta0 * RAD2DEG_F), app.theta0_measured ? "measured" : "NOT measured",
           (double)((snap.phi_hat - app.theta0) * RAD2DEG_F), (double)snap.vs,
           (double)lqr_umax());
    printf("# file=%s %s k=%" PRIu32 " written=%" PRIu32 " dropped=%" PRIu32
           " imu_err=%" PRIu32 " overruns=%" PRIu32 "%s\n",
           app.file_open ? app.file.stem : "(none)", app.running ? "RUNNING" : "idle",
           snap.k, st.written, st.dropped, snap.imu_errors, snap.overruns,
           app.session_dead ? "  SESSION ENDED (undervoltage)" : "");
    if (!app.file_open) {
        print_next();
    }
}

static void build_header(text_t *t, float vs)
{
    app_header_common(t, &s_info, "LQR", "lqr", vs);
    text_add(t, "controller: lqr_fsf_discrete\nexcitation: none\n");
    text_add(t, "start_mode: %s\nauto_hold_s: %.2f\nauto_rearm_deg: %.1f\n",
             app.auto_on ? "auto" : "manual", (double)LQR_AUTO_HOLD_S,
             (double)LQR_AUTO_REARM_DEG);
    text_add(t, "k1: %.6f\nk2: %.6f\nk3: %.6f\nk4: %.6f\nk_source: %s\n",
             (double)app.k[0], (double)app.k[1], (double)app.k[2], (double)app.k[3],
             app.k_typed ? "typed" : LQR_K_SOURCE);
    text_add(t, "k_law: u = -K (x - x_ref), x = p,pdot,theta,thetadot\n");
    text_add(t, "theta0_rad: %.6f\ntheta0_status: %s\n", (double)app.theta0,
             app.theta0_measured ? "zero_command" : "not_measured");
    text_add(t, "umax_v: %.4f\nueps_v: %.4f\n", (double)lqr_umax(), (double)LQR_UEPS_V);
    text_add(t, "vdz_l_fwd_v: %.4f\nvdz_l_bwd_v: %.4f\nvdz_r_fwd_v: %.4f\nvdz_r_bwd_v: %.4f\n",
             (double)LQR_VDZ_L_FWD, (double)LQR_VDZ_L_BWD, (double)LQR_VDZ_R_FWD,
             (double)LQR_VDZ_R_BWD);
    text_add(t, "vdz_source: b2_stop_threshold_1_replicate\nvel_win: %d\n", LQR_VEL_WIN);
    text_add(t, "reference: %s\nd_m: %.4f\nvmax_ref: %.3f\namax_ref: %.3f\npre_s: %.2f\n",
             REF_NAME[app.ref], (double)app.d, (double)LQR_VMAX_REF, (double)LQR_AMAX_REF,
             (double)LQR_PRE_S);
    if (app.ref == LQR_REF_TRAP) {
        float ta, tc, tt, vp;
        lqr_trap_times(app.d, &ta, &tc, &tt, &vp);
        text_add(t, "trap_ta_s: %.4f\ntrap_tc_s: %.4f\ntrap_t_s: %.4f\ntrap_vpeak: %.4f\n",
                 (double)ta, (double)tc, (double)tt, (double)vp);
    }
    text_add(t, "arm_deg: %.1f\ntrip_deg: %.1f\ntrip_pos_m: %.2f\nrun_max_s: %.0f\n",
             (double)LQR_ARM_DEG, (double)LQR_TRIP_DEG, (double)LQR_TRIP_POS_M,
             (double)LQR_RUN_MAX_S);
    text_add(t, "vs_under_v: %.2f\nvs_over_v: %.2f\n", (double)LQR_VS_UNDER_V,
             (double)LQR_VS_OVER_V);
    text_add(t, "field_eta: p_ref_m\nfield_u: u_lqr_before_saturation_v\nfield_ud: u_saturated_v\n");
    text_add(t, "duty_law: (ud + deadzone_comp) / vs_nominal_v\n");
}

static void handle_messages(void);

static void do_close(void)
{
    if (!app.file_open) {
        return;
    }
    if (app.running) {                  /* never stop recording while the motors are driven */
        ctrl_cycle_request_stop();
        vTaskDelay(pdMS_TO_TICKS(30));
        handle_messages();
    }
    ctrl_cycle_record(false);
    vTaskDelay(pdMS_TO_TICKS(30));
    app.file_open = false;
    app.running = false;
    app.close_request = false;
    const esp_err_t err = logger_close();
    logger_status_t st;
    logger_get_status(&st);
    led_set((err == ESP_OK) ? LED_BLINK_SLOW : LED_BLINK_FAST);
    printf("# %s %s: written=%" PRIu32 " dropped=%" PRIu32 " max_write=%" PRIu32 " us%s\n",
           app.file.stem, (err == ESP_OK) ? "closed" : "CLOSED WITH ERROR", st.written,
           st.dropped, st.max_write_us,
           (st.dropped != 0U) ? "  -> GAPS IN k" : "");
    app.auto_armed = false;     /* next automatic start only after a tilt */
    app.upright_since = 0;
    print_next();
}

/* Open the file and start a run now. Returns true if the start command was sent. */
static bool start_run(lqr_ref_t ref, float d, uint32_t stop_gen)
{
    cycle_snapshot_t snap;
    ctrl_cycle_snapshot(&snap);
    if (app.file_open) {
        printf("# a run is active, stop it first\n");
        return false;
    }
    if (app.session_dead) {
        printf("# session ended by undervoltage: fix the supply and press EN\n");
        return false;
    }
    if (!(snap.vs >= LQR_VS_OPEN_MIN_V && snap.vs <= LQR_VS_OPEN_MAX_V)) {
        printf("# refused: supply %.3f V is outside %.1f..%.1f V\n", (double)snap.vs,
               (double)LQR_VS_OPEN_MIN_V, (double)LQR_VS_OPEN_MAX_V);
        return false;
    }
    if (fabsf(snap.phi_hat - app.theta0) * RAD2DEG_F > LQR_ARM_DEG) {
        printf("# refused: theta = %.2f deg, hold the robot upright (|theta| < %.0f deg)\n",
               (double)((snap.phi_hat - app.theta0) * RAD2DEG_F), (double)LQR_ARM_DEG);
        return false;
    }
    if (!app.theta0_measured) {
        printf("# WARNING: theta0 not measured (zero). Bias -> position offset (K3/K1).\n");
    }

    app.ref = ref;
    app.d = d;
    char stem[32];
    if (ref == LQR_REF_BAL) {
        (void)snprintf(stem, sizeof(stem), "bal");
    } else {
        const long cm = lroundf(fabsf(d) * 100.0f);
        (void)snprintf(stem, sizeof(stem), "%s_%ldp%02ld_%s", REF_NAME[ref], cm / 100, cm % 100,
                       (d > 0.0f) ? "fwd" : "bwd");
    }
    text_t t;
    text_init(&t, s_body, sizeof(s_body));
    build_header(&t, snap.vs);
    const esp_err_t err = t.overflow ? ESP_ERR_INVALID_SIZE : logger_open(stem, s_body, &app.file);
    if (err != ESP_OK) {
        led_set(LED_BLINK_FAST);
        printf("# cannot create the file (%s). Motors stay off.\n", esp_err_to_name(err));
        return false;
    }
    app.file_open = true;
    app.close_request = false;
    ctrl_cycle_record(true);

    lqr_cmd_t c = { .type = LQRC_START, .ref = ref, .d = d, .theta0 = app.theta0,
                    .stop_gen = stop_gen };
    memcpy(c.k, app.k, sizeof(c.k));
    if (!lqr_engine_send(&c)) {
        printf("# engine busy, run not started\n");
        app.close_request = true;
        return false;
    }
    led_set(LED_ON);
    printf("# %s: starting %s", app.file.stem, REF_NAME[ref]);
    if (ref != LQR_REF_BAL) {
        printf(" D=%.2f m after %.1f s", (double)d, (double)LQR_PRE_S);
    }
    printf(". SPACE stops (catch the robot).\n");
    return true;
}


/* bal | step:D | trap:D : choose the next run (auto) or start it now (manual) */
static void do_ref_cmd(lqr_ref_t ref, const char *arg, uint32_t stop_gen)
{
    float d = 0.0f;
    if (ref != LQR_REF_BAL) {
        char *end = NULL;
        d = (arg != NULL) ? strtof(arg, &end) : NAN;
        if (arg == NULL || end == arg || *end != '\0' || !isfinite(d) || fabsf(d) < 0.01f ||
            fabsf(d) > LQR_D_MAX_M) {
            printf("# %s needs D in metres, 0.01 <= |D| <= %.2f, e.g. %s:0.3\n", REF_NAME[ref],
                   (double)LQR_D_MAX_M, REF_NAME[ref]);
            return;
        }
    } else if (arg != NULL) {
        printf("# bal takes no value\n");
        return;
    }
    if (app.file_open) {
        printf("# a run is active, stop it first\n");
        return;
    }
    app.next_ref = ref;
    app.next_d = d;
    if (app.auto_on) {
        print_next();
    } else {
        (void)start_run(ref, d, stop_gen);
    }
}

static void do_auto(const char *arg)
{
    if (arg != NULL && strcasecmp(arg, "on") == 0) {
        app.auto_on = true;
        app.auto_armed = false;         /* tilt first, even if the robot is upright now */
        app.upright_since = 0;
    } else if (arg != NULL && strcasecmp(arg, "off") == 0) {
        app.auto_on = false;
        app.upright_since = 0;
    } else {
        printf("# use auto:on or auto:off\n");
        return;
    }
    print_next();
}

/* Automatic start: re-armed by a tilt beyond LQR_AUTO_REARM_DEG, then fired by
 * |theta| < LQR_ARM_DEG held for LQR_AUTO_HOLD_S. Called about every 50 ms. */
static void auto_poll(void)
{
    /* The stop key also cancels a pending automatic start (operator holding the robot) */
    const uint32_t gen = ctrl_cycle_stop_generation();
    const bool stop_key = (gen != app.seen_gen);
    app.seen_gen = gen;
    if (stop_key) {
        if (app.auto_armed && !app.file_open) {
            printf("# auto start cancelled by the stop key: tilt beyond %.0f deg to re-arm\n",
                   (double)LQR_AUTO_REARM_DEG);
        }
        app.auto_armed = false;
    }
    if (stop_key || !app.auto_on || app.file_open || app.session_dead) {
        app.upright_since = 0;
        return;
    }
    cycle_snapshot_t snap;
    ctrl_cycle_snapshot(&snap);
    const float th = fabsf(snap.phi_hat - app.theta0) * RAD2DEG_F;
    if (th > LQR_AUTO_REARM_DEG) {
        if (!app.auto_armed) {
            app.auto_armed = true;
            printf("# auto armed: hold the robot upright %.1f s to start\n",
                   (double)LQR_AUTO_HOLD_S);
        }
        app.upright_since = 0;
        return;
    }
    if (!app.auto_armed || th >= LQR_ARM_DEG) {
        app.upright_since = 0;
        return;
    }
    const int64_t now = esp_timer_get_time();
    if (app.upright_since == 0) {
        app.upright_since = now;
    } else if ((float)(now - app.upright_since) * 1e-6f >= LQR_AUTO_HOLD_S) {
        app.auto_armed = false;         /* one start per tilt */
        app.upright_since = 0;
        printf("# auto start\n");
        if (!start_run(app.next_ref, app.next_d, gen)) {
            print_next();
        }
    }
}

static void do_set_k(char *arg)
{
    if (app.file_open) {
        printf("# not during a run\n");
        return;
    }
    float k[4];
    char *save = NULL;
    char *tok = (arg != NULL) ? strtok_r(arg, ",", &save) : NULL;
    int n = 0;
    while (tok != NULL && n < 4) {
        char *end = NULL;
        k[n] = strtof(tok, &end);
        if (end == tok || *end != '\0' || !isfinite(k[n]) || fabsf(k[n]) > LQR_K_ABS_MAX) {
            break;
        }
        n++;
        tok = strtok_r(NULL, ",", &save);
    }
    if (n != 4 || tok != NULL) {
        printf("# use k:K1,K2,K3,K4 (four numbers, |K| <= %.0f, no spaces)\n",
               (double)LQR_K_ABS_MAX);
        return;
    }
    memcpy(app.k, k, sizeof(k));
    app.k_typed = true;
    print_status();
}

static void do_zero(void)
{
    if (app.file_open) {
        printf("# not during a run\n");
        return;
    }
    app.auto_armed = false;     /* the robot is held upright: no automatic start after this */
    app.upright_since = 0;
    printf("# hold the robot at its balance point, still, for %.0f s ...\n", (double)LQR_ZERO_S);
    const int n = (int)(LQR_ZERO_S * 100.0f);
    float sum = 0.0f;
    float sum2 = 0.0f;
    float lo = INFINITY;
    float hi = -INFINITY;
    const uint32_t gen = ctrl_cycle_stop_generation();
    for (int i = 0; i < n; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        cycle_snapshot_t snap;
        ctrl_cycle_snapshot(&snap);
        sum += snap.phi_hat;
        sum2 += snap.phi_hat * snap.phi_hat;
        lo = fminf(lo, snap.phi_hat);
        hi = fmaxf(hi, snap.phi_hat);
    }
    if (ctrl_cycle_stop_generation() != gen) {
        printf("# zero cancelled\n");
        return;
    }
    const float mean = sum / (float)n;
    const float sd = sqrtf(fmaxf(0.0f, sum2 / (float)n - mean * mean));
    if ((hi - lo) * RAD2DEG_F > 1.0f) {
        printf("# rejected: angle moved %.2f deg during the measurement, try again\n",
               (double)((hi - lo) * RAD2DEG_F));
        return;
    }
    app.theta0 = mean;
    app.theta0_measured = true;
    printf("# theta0 = %.3f deg (sd %.3f deg)\n", (double)(mean * RAD2DEG_F),
           (double)(sd * RAD2DEG_F));
    print_next();
}

static void handle_line(console_line_t *line)
{
    char *arg = strchr(line->text, ':');
    if (arg != NULL) {
        *arg++ = '\0';
    }
    const char *cmd = line->text;
    if (strcasecmp(cmd, "bal") == 0) {
        do_ref_cmd(LQR_REF_BAL, arg, line->stop_gen);
    } else if (strcasecmp(cmd, "step") == 0) {
        do_ref_cmd(LQR_REF_STEP, arg, line->stop_gen);
    } else if (strcasecmp(cmd, "trap") == 0) {
        do_ref_cmd(LQR_REF_TRAP, arg, line->stop_gen);
    } else if (strcasecmp(cmd, "auto") == 0) {
        do_auto(arg);
    } else if (strcasecmp(cmd, "k") == 0) {
        do_set_k(arg);
    } else if (strcasecmp(cmd, "zero") == 0) {
        do_zero();
    } else if (strcasecmp(cmd, "st") == 0) {
        print_status();
    } else if (strcasecmp(cmd, "h") == 0) {
        print_help();
    } else {
        printf("# unknown command, h = help\n");
    }
}

static void handle_messages(void)
{
    lqr_msg_t m;
    while (lqr_engine_receive(&m)) {
        switch (m.type) {
        case LQRM_STARTED:
            app.running = true;
            printf("# k=%" PRIu32 " LQR running, theta=%.2f deg\n", m.k, (double)m.theta_deg);
            break;
        case LQRM_REJECTED:
            app.running = false;
            app.close_request = true;
            printf("# start rejected: %s (theta=%.2f deg). Motors off.\n",
                   (m.note != NULL) ? m.note : "-", (double)m.theta_deg);
            break;
        case LQRM_REF_START:
            printf("# k=%" PRIu32 " reference started (p=%.3f m)\n", m.k, (double)m.p);
            break;
        case LQRM_ENDED:
            app.running = false;
            app.close_request = true;
            if (m.undervoltage) {
                app.session_dead = true;
            }
            printf("# k=%" PRIu32 " %s: %s. theta=%.2f deg p=%.3f m vs=%.3f V. Motors off.\n",
                   m.k, m.safety ? "SAFETY STOP" : "stopped", (m.note != NULL) ? m.note : "-",
                   (double)m.theta_deg, (double)m.p, (double)m.vs);
            break;
        default:
            break;
        }
    }
}

static void cmd_task(void *arg)
{
    (void)arg;
    print_help();
    print_status();
    for (;;) {
        console_line_t line;
        if (console_get_line(&line, pdMS_TO_TICKS(50))) {
            handle_line(&line);
        }
        handle_messages();
        if (app.file_open) {
            logger_status_t st;
            logger_get_status(&st);
            if (st.error) {
                ctrl_cycle_request_stop();
                printf("# SD WRITE ERROR: motors off, closing\n");
                vTaskDelay(pdMS_TO_TICKS(30));
                handle_messages();
                do_close();
            } else if (app.close_request) {
                do_close();
            }
        }
        auto_poll();
    }
}

static StaticTask_t s_cmd_tcb;
static StackType_t s_cmd_stack[CMD_TASK_STACK];

void app_lqr_run(void)
{
    const float k0[4] = LQR_K_DEFAULT;
    memcpy(app.k, k0, sizeof(app.k));
    app.theta0 = 0.0f;
    app.auto_on = LQR_AUTO_DEFAULT;
    app.auto_armed = false;
    app.next_ref = LQR_REF_BAL;
    app.seen_gen = ctrl_cycle_stop_generation();

    esp_err_t err = logger_mount();
    if (err != ESP_OK) {
        app_halt("microSD mount failed", err);
    }
    lqr_engine_init();
    err = ctrl_cycle_start(lqr_engine_hook, &s_info);
    if (err != ESP_OK) {
        app_halt("hardware init failed", err);
    }
    err = console_start();
    if (err != ESP_OK) {
        app_halt("console init failed", err);
    }
    (void)xTaskCreateStaticPinnedToCore(cmd_task, "cmd", CMD_TASK_STACK, NULL, CMD_TASK_PRIO,
                                        s_cmd_stack, &s_cmd_tcb, CMD_TASK_CORE);
}

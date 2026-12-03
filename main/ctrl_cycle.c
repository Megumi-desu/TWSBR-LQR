/*
 * ctrl_cycle.c - see ctrl_cycle.h
 */
#include "ctrl_cycle.h"

#include <math.h>
#include <stdatomic.h>
#include <stddef.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "twsbr_angle_filter.h"
#include "twsbr_config.h"
#include "twsbr_encoder.h"
#include "twsbr_logger.h"
#include "twsbr_vbat.h"

#if configTICK_RATE_HZ != 1000
#error "CONFIG_FREERTOS_HZ must be 1000 (sdkconfig.defaults)"
#endif

#define PI_F            (3.14159265f)
#define DEG2RAD         (PI_F / 180.0f)
#define CAL_MAX_ATTEMPTS 60

static const char *TAG = "ctrl";

static StaticTask_t s_tcb;
static StackType_t s_stack[CTRL_TASK_STACK];
static StaticSemaphore_t s_ready_buf;
static SemaphoreHandle_t s_ready;

static cycle_hook_t s_hook;
static platform_info_t s_info;
static esp_err_t s_init_err;

static atomic_bool s_stop_req;
static atomic_uint s_stop_gen;
static atomic_bool s_record_req;

static portMUX_TYPE s_snap_mux = portMUX_INITIALIZER_UNLOCKED;
static cycle_snapshot_t s_snap;

void ctrl_cycle_request_stop(void)
{
    (void)atomic_fetch_add(&s_stop_gen, 1U);
    atomic_store(&s_stop_req, true);
}

uint32_t ctrl_cycle_stop_generation(void)
{
    return atomic_load(&s_stop_gen);
}

void ctrl_cycle_record(bool on)
{
    atomic_store(&s_record_req, on);
}

void ctrl_cycle_snapshot(cycle_snapshot_t *out)
{
    portENTER_CRITICAL(&s_snap_mux);
    *out = s_snap;
    portEXIT_CRITICAL(&s_snap_mux);
}

static esp_err_t hardware_init(void)
{
    esp_err_t err = motor_init();
    if (err == ESP_OK) {
        err = motor_disable_all();
    }
    if (err == ESP_OK) {
        err = encoder_init();
    }
    if (err == ESP_OK) {
        err = vbat_init();
    }
    if (err == ESP_OK) {
        s_info.adc_cali_efuse = vbat_cali_from_efuse();
        err = mpu_init(&s_info.imu);
    }
    if (err == ESP_OK) {
        err = mpu_calibrate_gyro(&s_info.imu, CAL_MAX_ATTEMPTS);
    }
    if (err == ESP_OK) {
        err = mpu_int_init();
    }
    return err;
}

static esp_err_t apply_motor(motor_side_t side, const motor_cmd_t *cmd)
{
    return cmd->drive ? motor_set_duty(side, cmd->duty) : motor_disable(side);
}

static uint16_t sat_u16(int64_t v)
{
    if (v < 0) {
        return 0U;
    }
    return (v > UINT16_MAX) ? UINT16_MAX : (uint16_t)v;
}

static void ctrl_task(void *arg)
{
    (void)arg;
    s_init_err = hardware_init();
    (void)xSemaphoreGive(s_ready);
    if (s_init_err != ESP_OK) {
        (void)motor_disable_all();
        vTaskSuspend(NULL);
    }

    angle_filter_t cf;
    angle_filter_init(&cf, CF_TAU_S, CTRL_TS_S);

    motor_cmd_t pending[MOTOR_COUNT] = { { false, 0.0f }, { false, 0.0f } };
    mpu_raw_t raw = { 0 };
    float phi_hat = 0.0f;
    float omega = 0.0f;
    float vs = 0.0f;
    int32_t n[MOTOR_COUNT] = { 0 };
    uint32_t int_count_prev = 0;
    uint32_t imu_errors = 0;
    uint32_t overruns = 0;
    uint32_t k = 0;
    int64_t t0 = 0;
    bool recording = false;

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        if (xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CTRL_PERIOD_MS)) == pdFALSE) {
            overruns++;
        }
        const int64_t t_wake = esp_timer_get_time();
        uint16_t status = 0;

        bool zero_encoders = false;
        const bool want = atomic_load(&s_record_req);
        if (want && !recording) {
            k = 0;
            t0 = t_wake;
            zero_encoders = true;
        }
        recording = want;

        cycle_in_t in = { 0 };

        /* 1. apply D_(k-1); a stop request overrides it */
        in.user_stop = atomic_exchange(&s_stop_req, false);
        if (in.user_stop) {
            pending[MOTOR_L].drive = false;
            pending[MOTOR_R].drive = false;
            status |= REC_ST_USER_STOP;
        }
        for (int m = 0; m < MOTOR_COUNT; m++) {
            if (apply_motor((motor_side_t)m, &pending[m]) != ESP_OK) {
                in.motor_fault = true;
            }
        }
        if (in.motor_fault) {
            (void)motor_disable_all();
            pending[MOTOR_L].drive = false;
            pending[MOTOR_R].drive = false;
            status |= REC_ST_SAFETY;
        }

        /* 2. encoders */
        in.enc_ok = true;
        if (zero_encoders && encoder_zero() != ESP_OK) {
            in.enc_ok = false;
        }
        if (encoder_read(&n[MOTOR_L], &n[MOTOR_R]) != ESP_OK) {
            in.enc_ok = false;
        }
        if (!in.enc_ok) {
            status |= REC_ST_ENC_ERR;
        }

        /* 3. IMU */
        int64_t int_last = 0;
        uint32_t int_count = 0;
        mpu_int_get(&int_last, &int_count);
        const int64_t t_imu = esp_timer_get_time();
        const uint16_t imu_age = (int_count == 0U) ? UINT16_MAX : sat_u16(t_imu - int_last);
        if (int_count != int_count_prev) {
            status |= REC_ST_IMU_NEW;
        }
        int_count_prev = int_count;
        mpu_raw_t r;
        in.imu_ok = (mpu_read_raw(&r) == ESP_OK);
        if (in.imu_ok) {
            raw = r;
            /* the accelerometer scale cancels inside atan2 */
            const float phi_acc = atan2f(SIGN_SX * (float)raw.ax, SIGN_SZ * (float)raw.az);
            omega = SIGN_SY * ((float)raw.gy / MPU_GYRO_LSB_PER_DPS - s_info.imu.bias_gy_dps)
                    * DEG2RAD;
            phi_hat = angle_filter_update(&cf, phi_acc, omega) - PHI0_RAD;
        } else {
            imu_errors++;
            status |= REC_ST_IMU_ERR;
        }

        /* 4. supply voltage */
        float v = 0.0f;
        in.vs_ok = (vbat_read(&v) == ESP_OK);
        if (in.vs_ok) {
            vs = v;
        } else {
            status |= REC_ST_VBAT_ERR;
        }

        /* 5. derived signals and the application */
        in.recording = recording;
        in.k = k;
        in.vs = vs;
        in.phi_hat = phi_hat;
        in.omega = omega;
        const float n_mean = 0.5f * ((float)n[MOTOR_L] + (float)n[MOTOR_R]);
        in.x = WHEEL_RADIUS_M * (2.0f * PI_F * n_mean / ENC_COUNTS_PER_REV + phi_hat);
        for (int m = 0; m < MOTOR_COUNT; m++) {
            in.n[m] = n[m];
            in.applied[m] = pending[m];
            in.va[m] = pending[m].drive ? pending[m].duty * VS_NOMINAL_V : 0.0f;
        }

        cycle_out_t out = { 0 };
        s_hook(&in, &out);

        for (int m = 0; m < MOTOR_COUNT; m++) {
            if (fabsf(out.next[m].duty) > 1.0f) {
                status |= REC_ST_SAT;
            }
            out.next[m].duty = out.next[m].drive ? motor_quantize(out.next[m].duty) : 0.0f;
        }
        if (out.disable_now) {
            (void)motor_disable_all();
            out.next[MOTOR_L] = (motor_cmd_t){ false, 0.0f };
            out.next[MOTOR_R] = (motor_cmd_t){ false, 0.0f };
        }
        status |= out.status;
        if (out.disable_now || (!in.applied[MOTOR_L].drive && !in.applied[MOTOR_R].drive)) {
            status |= REC_ST_DRIVE_OFF;
        }

        /* 6. record */
        if (recording) {
            twsbr_record_t rec = {
                .k = k,
                .t_us = (uint32_t)(t_wake - t0),
                .eta = out.eta,
                .u = out.u,
                .ud = out.ud,
                .duty_l = out.next[MOTOR_L].duty,
                .duty_r = out.next[MOTOR_R].duty,
                .vs = vs,
                .va_l = in.va[MOTOR_L],
                .va_r = in.va[MOTOR_R],
                .n_l = n[MOTOR_L],
                .n_r = n[MOTOR_R],
                .x = in.x,
                .phi_hat = phi_hat,
                .omega = omega,
                .ax = raw.ax, .ay = raw.ay, .az = raw.az,
                .gx = raw.gx, .gy = raw.gy, .gz = raw.gz,
                .imu_age_us = imu_age,
                .status = status,
                .reserved = 0,
            };
            rec.exec_us = sat_u16(esp_timer_get_time() - t_wake);
            (void)logger_push(&rec);        /* a full queue shows up as a gap in k */
            k++;
        }

        pending[MOTOR_L] = out.next[MOTOR_L];
        pending[MOTOR_R] = out.next[MOTOR_R];

        portENTER_CRITICAL(&s_snap_mux);
        s_snap.recording = recording;
        s_snap.k = k;
        s_snap.vs = vs;
        s_snap.n[MOTOR_L] = n[MOTOR_L];
        s_snap.n[MOTOR_R] = n[MOTOR_R];
        s_snap.phi_hat = phi_hat;
        s_snap.imu_errors = imu_errors;
        s_snap.overruns = overruns;
        portEXIT_CRITICAL(&s_snap_mux);
    }
}

esp_err_t ctrl_cycle_start(cycle_hook_t hook, platform_info_t *info)
{
    if (hook == NULL || info == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_hook = hook;
    atomic_store(&s_stop_req, false);
    atomic_store(&s_record_req, false);
    s_ready = xSemaphoreCreateBinaryStatic(&s_ready_buf);
    (void)xTaskCreateStaticPinnedToCore(ctrl_task, "ctrl", CTRL_TASK_STACK, NULL, CTRL_TASK_PRIO,
                                        s_stack, &s_tcb, CTRL_TASK_CORE);
    (void)xSemaphoreTake(s_ready, portMAX_DELAY);
    if (s_init_err != ESP_OK) {
        ESP_LOGE(TAG, "hardware init failed (%s)", esp_err_to_name(s_init_err));
    }
    *info = s_info;
    return s_init_err;
}

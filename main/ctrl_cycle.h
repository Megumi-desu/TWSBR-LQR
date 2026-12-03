/*
 * ctrl_cycle.h - the 5 ms control cycle shared by all applications (core 1)
 *
 * Order in cycle k (proposal 3.1):
 *   1. apply D_(k-1)          2. read encoders      3. read the IMU
 *   4. read the supply        5. filter, x, V_a, application hook -> D_k
 *   6. build the record and queue it without waiting
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "twsbr_motor.h"
#include "twsbr_mpu6050.h"

typedef struct {
    bool drive;             /* false = coast (motor off), duty ignored */
    float duty;             /* + = forward; 0 with drive = brake */
} motor_cmd_t;

typedef struct {
    bool recording;
    bool user_stop;         /* the stop key was handled in this cycle */
    bool motor_fault;       /* applying D_(k-1) failed, motors disabled */
    uint32_t k;
    bool vs_ok;
    float vs;               /* [V] */
    bool enc_ok;
    int32_t n[MOTOR_COUNT]; /* counts since k = 0, + = forward */
    bool imu_ok;
    float phi_hat;          /* [rad] */
    float omega;            /* [rad/s] */
    float x;                /* [m] */
    motor_cmd_t applied[MOTOR_COUNT];   /* D_(k-1) */
    float va[MOTOR_COUNT];              /* D_(k-1) * VS_NOMINAL_V */
} cycle_in_t;

typedef struct {
    motor_cmd_t next[MOTOR_COUNT];      /* D_k, applied at the start of k+1 */
    float eta;
    float u;
    float ud;
    uint16_t status;        /* extra REC_ST_ bits: SAT, SAFETY, EVENT */
    bool disable_now;       /* safety: coast immediately, without the one-sample delay */
} cycle_out_t;

/* Runs inside the control task: no printf, no SD, no blocking. */
typedef void (*cycle_hook_t)(const cycle_in_t *in, cycle_out_t *out);

typedef struct {
    mpu_info_t imu;
    bool adc_cali_efuse;
} platform_info_t;

typedef struct {
    bool recording;
    uint32_t k;
    float vs;
    int32_t n[MOTOR_COUNT];
    float phi_hat;
    uint32_t imu_errors;
    uint32_t overruns;      /* cycles that started late */
} cycle_snapshot_t;

/* Start the control task. It initializes motors (disabled), encoders, ADC and IMU,
 * calibrates the gyro, then runs the cycle. Blocks until initialization is done. */
esp_err_t ctrl_cycle_start(cycle_hook_t hook, platform_info_t *info);

/* Stop key: the motors are disabled at the start of the next cycle. */
void ctrl_cycle_request_stop(void);

/* Incremented on every stop request; lets a start command issued before a stop be rejected. */
uint32_t ctrl_cycle_stop_generation(void);

/* true: k and the encoder counts restart at zero on the next cycle. */
void ctrl_cycle_record(bool on);

void ctrl_cycle_snapshot(cycle_snapshot_t *out);

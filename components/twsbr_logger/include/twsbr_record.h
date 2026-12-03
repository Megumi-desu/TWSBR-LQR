/*
 * twsbr_record.h - fixed 80-byte record "rec80_v1" (proposal tables 3.1 and 3.5)
 *
 * Little-endian (ESP32 native). The layout is the same for every recording type.
 * Row k: duty_x is D_k (computed in cycle k, applied at the start of k+1),
 *        va_x is D_(k-1) * V (acting during interval k), V = header key vs_nominal_v;
 *        files without that key used V = vs_k. vs_k is always the measured value.
 */
#pragma once

#include <assert.h>
#include <stddef.h>
#include <stdint.h>

#define TWSBR_RECORD_FORMAT     "rec80_v1"
#define TWSBR_HEADER_VERSION    1
#define TWSBR_HEADER_BYTES      4096U

#define REC_ST_SAT          (1U << 0)   /* duty limited */
#define REC_ST_IMU_NEW      (1U << 1)   /* new INT pulse since the previous read */
#define REC_ST_IMU_ERR      (1U << 2)   /* I2C read failed, IMU fields hold the last value */
#define REC_ST_SAFETY       (1U << 3)   /* safety limit reached in this cycle */
#define REC_ST_EVENT        (1U << 4)   /* an event of this cycle is in the .EVT file */
#define REC_ST_DRIVE_OFF    (1U << 5)   /* motors coast; va is not the terminal voltage */
#define REC_ST_VBAT_ERR     (1U << 6)   /* ADC read failed, vs holds the last value */
#define REC_ST_ENC_ERR      (1U << 7)   /* PCNT read failed */
#define REC_ST_USER_STOP    (1U << 8)   /* stop key */

typedef struct {
    uint32_t k;
    uint32_t t_us;          /* relative to k = 0 */
    float    eta;           /* [V] */
    float    u;             /* [V] */
    float    ud;            /* [V] */
    float    duty_l;        /* [-], + = forward */
    float    duty_r;
    float    vs;            /* [V] */
    float    va_l;          /* [V] */
    float    va_r;
    int32_t  n_l;           /* counts, + = forward, zero at k = 0 */
    int32_t  n_r;
    float    x;             /* [m], eq. 3.5 */
    float    phi_hat;       /* [rad], + = leaning forward */
    float    omega;         /* [rad/s] */
    int16_t  ax, ay, az;    /* raw registers, sensor frame */
    int16_t  gx, gy, gz;
    uint16_t imu_age_us;
    uint16_t exec_us;
    uint16_t status;
    uint16_t reserved;      /* always 0 */
} twsbr_record_t;

static_assert(sizeof(twsbr_record_t) == 80, "record must be exactly 80 bytes");
static_assert(offsetof(twsbr_record_t, eta) == 8, "offset eta");
static_assert(offsetof(twsbr_record_t, n_l) == 40, "offset n_l");
static_assert(offsetof(twsbr_record_t, x) == 48, "offset x");
static_assert(offsetof(twsbr_record_t, ax) == 60, "offset ax");
static_assert(offsetof(twsbr_record_t, imu_age_us) == 72, "offset imu_age_us");
static_assert(offsetof(twsbr_record_t, status) == 76, "offset status");
static_assert(offsetof(twsbr_record_t, reserved) == 78, "offset reserved");

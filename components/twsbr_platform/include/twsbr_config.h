/*
 * twsbr_config.h
 *
 * The only place where pins, sign factors and platform constants are defined.
 * Pins follow the PCB schematic (DIFFERENT from Table 3.3 of the proposal).
 * Sources: Testing-TWSBR/main/twsbr_config.h (verified), docs/rancangan_tahap1.md.
 *
 * COPY of TWSBR-Identification/components/twsbr_platform/include/twsbr_config.h
 * (2026-12-03), without the application selection. When pins, signs, r, CPR or the
 * supply values change there, update this copy as well.
 */
#pragma once

#include "driver/gpio.h"

/* ------------------------------------------------------------------ */
/* Pins                                                                */
/* ------------------------------------------------------------------ */

#define PIN_MOTOR_L_IN1     GPIO_NUM_25
#define PIN_MOTOR_L_IN2     GPIO_NUM_26
#define PIN_MOTOR_R_IN1     GPIO_NUM_27
#define PIN_MOTOR_R_IN2     GPIO_NUM_14   /* May move the motor during reset/boot. NOT decided yet. */

#define PIN_ENC_L_A         GPIO_NUM_34   /* E1 = left motor  */
#define PIN_ENC_L_B         GPIO_NUM_35
#define PIN_ENC_R_A         GPIO_NUM_36   /* E2 = right motor */
#define PIN_ENC_R_B         GPIO_NUM_39

#define PIN_SD_SCK          GPIO_NUM_18
#define PIN_SD_MISO         GPIO_NUM_19
#define PIN_SD_MOSI         GPIO_NUM_23
#define PIN_SD_CS           GPIO_NUM_4

#define PIN_VBAT_ADC        GPIO_NUM_32

#define PIN_I2C_SDA         GPIO_NUM_21
#define PIN_I2C_SCL         GPIO_NUM_22
#define PIN_MPU_INT         GPIO_NUM_13

#define PIN_LED_BUILTIN     GPIO_NUM_2

/* ------------------------------------------------------------------ */
/* Sign factors (verified 2026-11-27 and 2026-11-28)                   */
/*   u_drv   = SIGN_MOTOR_x * duty_robot   (+ = robot forward)         */
/*   n_robot = SIGN_ENC_x   * pcnt_count   (+ = forward)               */
/*   phi_acc = atan2f(SX*ax, SZ*az), omega = SY*(gy - bias)            */
/* MPU6050 +X points to the rear of the robot.                         */
/* ------------------------------------------------------------------ */

#define SIGN_MOTOR_L        (-1.0f)
#define SIGN_MOTOR_R        (1.0f)
#define SIGN_ENC_L          (1)
#define SIGN_ENC_R          (-1)

#define SIGN_SX             (1.0f)
#define SIGN_SY             (-1.0f)
#define SIGN_SZ             (1.0f)
#define SIGN_SYAW           (1.0f)

/* ------------------------------------------------------------------ */
/* Mechanical values                                                   */
/* ------------------------------------------------------------------ */

/* 11 PPR * 18.8 * 4, calibrated (10 turns = 8243 counts) */
#define ENC_COUNTS_PER_REV  (11.0f * 18.8f * 4.0f)

/* PROVISIONAL: half of the 67.5 mm diameter.
 * TODO: replace with the effective radius from the rolling test (proposal eq. 3.13). */
#define WHEEL_RADIUS_M      (0.03375f)
#define WHEEL_RADIUS_SOURCE "half_diameter_provisional"

#define WHEEL_MASS_KG       (0.041f)
#define BODY_MASS_KG        (1.192f)      /* body without wheels */
#define BODY_IP_KGM2        (0.00291f)    /* bifilar test */
#define BODY_COM_L_M        (0.040f)      /* axle to body centre of mass, measured (stated by the author) */
/* Iw: not measured (estimated from data). */

/* Motor supply path (differs from proposal 3.2, see docs/rancangan_tahap1.md 0.4) */
#define VM_SOURCE_TEXT      "battery_buckboost_12v"

/* ------------------------------------------------------------------ */
/* Timing                                                              */
/* ------------------------------------------------------------------ */

#define CTRL_PERIOD_MS      5
#define CTRL_TS_S           (0.005f)

/* ------------------------------------------------------------------ */
/* I2C / MPU6050                                                       */
/* ------------------------------------------------------------------ */

#define TWSBR_I2C_PORT          0
#define TWSBR_I2C_SCL_HZ        400000U
#define TWSBR_I2C_TIMEOUT_MS    2
#define MPU6050_I2C_ADDR        0x68

#define MPU_SMPLRT_DIV          0     /* 1 kHz */
#define MPU_DLPF_CFG            2     /* MPU6050: accel 94 Hz, gyro 98 Hz (Ts = 5 ms) */
#define MPU_GYRO_FS_DPS         500
#define MPU_ACCEL_FS_G          2
#define MPU_ACC_LSB_PER_G       (16384.0f)
#define MPU_GYRO_LSB_PER_DPS    (65.5f)

#define CAL_N_SAMPLES           2000
#define CAL_PERIOD_MS           1
#define CAL_GYRO_RANGE_MAX_DPS  (2.0f)
#define CAL_ACC_RANGE_MAX_G     (0.10f)
#define CAL_RETRY_DELAY_MS      1000

/* ------------------------------------------------------------------ */
/* Angle filter                                                        */
/* ------------------------------------------------------------------ */

#define CF_TAU_S            (0.5f)    /* provisional */
#define PHI0_RAD            (0.0f)    /* balance angle offset, NOT measured yet */

/* ------------------------------------------------------------------ */
/* Motor PWM                                                           */
/* ------------------------------------------------------------------ */

#define MOTOR_PWM_FREQ_HZ   20000U
#define MOTOR_PWM_RES_BITS  11U
#define MOTOR_PWM_MAX_DUTY  (1U << MOTOR_PWM_RES_BITS)

/* ------------------------------------------------------------------ */
/* Encoders                                                            */
/* ------------------------------------------------------------------ */

#define ENC_GLITCH_NS       1000U

/* ------------------------------------------------------------------ */
/* Supply voltage                                                      */
/* ------------------------------------------------------------------ */

/* EFFECTIVE scale: supply voltage / voltage reported by the ESP32 ADC. It lumps the
 * divider (nominal 11) with the ADC error.
 * PROVISIONAL one-point calibration 2026-12-03: recording TEST_OFF_T05_r04, multimeter
 * 12.00 V on VM, mean of 60 printed readings 12.249 V with 11.75.
 * 11.75 * 12.00 / 12.249 = 11.51. To be verified at several voltages and on another day.
 * Earlier values: 10.92 (2026-11-28), 11.75 (2026-12-03, first session). */
#define VBAT_DIVIDER_RATIO      (11.51f)
#define VBAT_DEFAULT_VREF_MV    1100U
#define VBAT_N_AVG              8           /* conversions averaged per cycle */

/* Supply voltage used for V_a = D * V_s (decided 2026-12-03, DIFFERS from proposal 3.1/3.3,
 * which use the measured V_s). The ADC reading is too noisy (std about 0.15 V per cycle, mean
 * differs by up to 0.3 V between recordings) while VM is a regulated 12 V (multimeter).
 * The measured value is still recorded (field vs) and still drives the supply limits.
 * Any later duty computation from a voltage command must also divide by this value.
 * TODO: confirm VM = 12.00 V with the multimeter before and after every session. */
#define VS_NOMINAL_V            (12.00f)

/* ------------------------------------------------------------------ */
/* microSD                                                             */
/* ------------------------------------------------------------------ */

#define SD_MOUNT_POINT          "/sdcard"
#define SD_SPI_FREQ_KHZ         5000        /* 20 MHz failed on this module */
#define LOG_QUEUE_LEN           1024U       /* records: about 5 s at 200 Hz */
#define LOG_BLOCK_RECORDS       128U        /* 10240 bytes = 20 sectors */
#define LOG_FSYNC_BLOCKS        4U          /* fsync about every 2.6 s */
#define LOG_EVENT_QUEUE_LEN     32U

/* ------------------------------------------------------------------ */
/* Tasks                                                               */
/* ------------------------------------------------------------------ */

#define CTRL_TASK_CORE      1
#define CTRL_TASK_PRIO      20
#define CTRL_TASK_STACK     6144

#define LOG_TASK_CORE       0
#define LOG_TASK_PRIO       5
#define LOG_TASK_STACK      6144

#define KEY_TASK_CORE       0
#define KEY_TASK_PRIO       8       /* above the others: the stop key must always work */
#define KEY_TASK_STACK      3072

#define CMD_TASK_CORE       0
#define CMD_TASK_PRIO       4
#define CMD_TASK_STACK      8192

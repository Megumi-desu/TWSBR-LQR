/*
 * lqr_config.h - parameters of the discrete LQR (Shinta)
 *
 * Pins, signs, wheel radius, CPR, Ts and VS_NOMINAL_V come from twsbr_config.h
 * (components/twsbr_platform, copied from TWSBR-Identification). Everything here is
 * specific to the LQR.
 * Design values: "TWSBR-LQR Shinta" MATLAB (params_twsbr.m, desain_lqr.m), 2026-12-03.
 */
#pragma once

#include "twsbr_config.h"

#define LQR_CYCLES(sec)         ((uint32_t)((sec) * (1000.0f / (float)CTRL_PERIOD_MS) + 0.5f))

/* ------------------------------------------------------------------ */
/* Gain, u = -K (x - x_ref), x = [p, pdot, theta, thetadot]           */
/* Units V/m, V.s/m, V/rad, V.s/rad. Can be changed at run time (k:).  */
/* ------------------------------------------------------------------ */

/* FIRST-TRY candidate, NOT the thesis design: dlqr on the initial analytic model
 * (model_awal.m) with x_max = [0.20 1.0 0.20 2.0], u_max = 3 V.
 * Simulation: no chattering with encoder quantization, trapezoid 0.3/0.6 m without
 * saturation, but overshoot 25-36 %. The Bryson gain (Tabel 3.5, u_max 11.6 V)
 * K = [-96.54 -47.96 -51.21 -5.49] chatters about 25 V in simulation. */
#define LQR_K_DEFAULT           { -12.1023f, -16.0527f, -21.0538f, -2.0289f }
#define LQR_K_SOURCE            "dlqr model_awal xmax=0.2,1.0,0.2,2.0 umax=3"
#define LQR_K_ABS_MAX           (200.0f)    /* sanity limit for typed gains */

/* ------------------------------------------------------------------ */
/* Actuator, Eq. 2.35-2.37                                             */
/* ------------------------------------------------------------------ */

/* Dead zone per wheel and direction [V]: B2 stop thresholds (1 replicate), PROVISIONAL.
 * B2 start thresholds: L FWD 0.861, L BWD 0.686, R FWD 0.768, R BWD 0.668. */
#define LQR_VDZ_L_FWD           (0.298824f)
#define LQR_VDZ_L_BWD           (0.35742f)
#define LQR_VDZ_R_FWD           (0.398436f)
#define LQR_VDZ_R_BWD           (0.298824f)
#define LQR_UEPS_V              (0.05f)     /* transition band of the compensation */

/* Saturation of u before compensation: U_max = VS_NOMINAL_V - max(Vdz), computed in
 * lqr_engine.c (Tabel 3.5 rule). V_cmd -> duty uses VS_NOMINAL_V (12 V), not the ADC. */

/* ------------------------------------------------------------------ */
/* State estimation                                                    */
/* ------------------------------------------------------------------ */

#define LQR_VEL_WIN             4           /* m samples, Eq. 2.19 (assumption, Tabel 4.15) */
#define LQR_VEL_WIN_MAX         8

#define LQR_ZERO_S              (2.0f)      /* averaging time of the "zero" command */

/* ------------------------------------------------------------------ */
/* Reference, Eq. 2.31-2.34                                            */
/* ------------------------------------------------------------------ */

#define LQR_VMAX_REF            (0.30f)     /* m/s */
#define LQR_AMAX_REF            (0.40f)     /* m/s^2, <= 0.443 for theta_ss <= 5 deg */
#define LQR_D_MAX_M             (0.60f)     /* largest accepted |D| */
#define LQR_PRE_S               (2.0f)      /* balance before the reference starts */

/* ------------------------------------------------------------------ */
/* Safety (CLAUDE.md of TWSBR-Identification: 15 deg, 0.5 m, 10.5 V)  */
/* ------------------------------------------------------------------ */

#define LQR_ARM_DEG             (3.0f)      /* |theta| must be below this to start */

/* Automatic start (requested 2026-12-03): the next run starts when the robot is held
 * upright (|theta| < LQR_ARM_DEG) for LQR_AUTO_HOLD_S, but only after it was tilted
 * beyond LQR_AUTO_REARM_DEG since boot, the last run or the "zero" command. */
#define LQR_AUTO_DEFAULT        true
#define LQR_AUTO_HOLD_S         (1.0f)
#define LQR_AUTO_REARM_DEG      (10.0f)
#define LQR_TRIP_DEG            (15.0f)     /* |theta| above: motors off */
#define LQR_TRIP_POS_M          (0.50f)     /* |p - p_ref| above: motors off */
#define LQR_RUN_MAX_S           (120.0f)    /* a run is ended after this */

#define LQR_VS_OPEN_MIN_V       (11.0f)
#define LQR_VS_OPEN_MAX_V       (12.8f)
#define LQR_VS_UNDER_V          (10.5f)     /* converter output: does NOT protect the LiPo */
#define LQR_VS_UNDER_CYCLES     40U         /* 200 ms */
#define LQR_VS_OVER_V           (13.5f)     /* coarse regeneration guard */
#define LQR_VS_OVER_CYCLES      2U
#define LQR_ERR_CYCLES          10U         /* consecutive IMU/encoder/ADC errors */

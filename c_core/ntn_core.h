/*
 * Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
 *
 * PRIME NTN core - portable C99, no heap, no recursion, no OS dependency. Variable fleet size (<= NTN_MAX_DRONES).
 * Targets small flight computers (LEON3/4, ARM Cortex-R/A, RISC-V). Needs <math.h> only for the float path and orbit/Doppler.
 * Build with -DNTN_NO_FLOAT_WEIGHTS to ship only the integer (Q12 int16) network (no libm needed by the fixed path).
 * Geometry uses `double` (ECEF ranges ~7e6 m); the float NN uses `float`; the fixed NN is integer-only.
 * Observation/action contract MUST match src/ntn_engine/rl/obs.py.
 */
#ifndef NTN_CORE_H
#define NTN_CORE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define NTN_C_MPS      299792458.0
#define NTN_MU         3.986004418e14
#define NTN_RE         6371000.0
#define NTN_OMEGA_E    7.2921159e-5

/* ---------- orbit + Doppler / delay / timing ---------- */
typedef struct { double a, n, phase, q[9]; } ntn_orbit_t;
void   ntn_orbit_init(ntn_orbit_t *o, double alt_m, double inc_deg, double raan_deg, double phase_deg);
void   ntn_orbit_posvel(const ntn_orbit_t *o, double t_s, double pos[3], double vel[3]);
double ntn_range_rate(const double ue[3], const double ue_v[3], const double p[3], const double pv[3], double *range_m);
double ntn_doppler_hz(double fc_hz, double range_rate_mps);   /* + when approaching */

typedef struct {
    double doppler_ue_hz, doppler_ref_hz, residual_hz;
    double delay_ue_s, delay_ref_s, ta_ue_s, ta_common_s, diff_delay_s;
} ntn_comp_t;
/* Rel-17 structure: ta_ue = 2*d(UE,sat)/c ; ta_common = 2*feeder_delay (sat <-> UL time-sync reference point). */
void    ntn_compensation(double fc_hz, const double ue[3], const double p[3], const double pv[3],
                         const double ref[3], double feeder_delay_s, ntn_comp_t *out);
int32_t ntn_k_offset_slots(double max_ta_ue_s);               /* slots of 15 kHz SCS (= 1 ms), independent of cell SCS */
int32_t ntn_residual_ok(double residual_hz, double scs_hz, double frac);

/* ---------- handover brain ---------- */
#include "ntn_weights.h"
#define NTN_MAX_DRONES 16
#define NTN_NF   6                 /* telemetry: soc, drain/min, health, health slope, wind, tte */
#define NTN_OWN  10
#define NTN_ROW  15
#define NTN_POOL 25
#define NTN_MIN_SINR_DB (-6.0f)

enum { NTN_HO_NONE = 0, NTN_HO_CHO = 1, NTN_HO_HARD = 2 };
typedef struct { int32_t target; int32_t mode; } ntn_decision_t;
typedef struct { float sinr_raw_db, sinr_filt_db; float feat[NTN_NF]; uint8_t online; } ntn_drone_t;
typedef struct { int32_t serving, prev; float since_ho_s; } ntn_ctx_t;

void    ntn_build_obs(int32_t n, const ntn_drone_t *d, const ntn_ctx_t *c, float rows[][NTN_ROW], float pool[NTN_POOL]);
#ifndef NTN_NO_FLOAT_WEIGHTS
int32_t ntn_set_act(int32_t n, float rows[][NTN_ROW], const float pool[NTN_POOL]);      /* float network, greedy action */
float   ntn_risk_predict(const float f[NTN_NF]);                                        /* P(drone lost within 15 s) */
#endif
#ifndef NTN_NO_FIXED_WEIGHTS
int32_t ntn_set_logits_fx(int32_t n, float rows[][NTN_ROW], const float pool[NTN_POOL], int32_t *logits); /* n+1 Q12 logits */
int32_t ntn_set_act_fx(int32_t n, float rows[][NTN_ROW], const float pool[NTN_POOL]);   /* integer-only network */
int32_t ntn_risk_q12_fx(const float f[NTN_NF]);                                         /* risk probability in Q12 */
#endif
ntn_decision_t ntn_action_to_decision(int32_t a, int32_t n, const ntn_drone_t *d, int32_t serving);
ntn_decision_t ntn_set_decide(int32_t n, const ntn_drone_t *d, const ntn_ctx_t *c, int32_t use_fixed);

#ifdef __cplusplus
}
#endif
#endif

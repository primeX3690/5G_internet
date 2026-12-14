/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
 * 50 Hz handover loop on top of ntn_core: Kalman prediction through packet loss, signal watchdog with
 * safe fallback handover, and (Linux) a fixed-rate runner with a stall watchdog thread.
 * The step logic takes time as an argument (no clock reads), so it is deterministic and replayable. */
#ifndef NTN_RT_LOOP_H
#define NTN_RT_LOOP_H
#include <stdint.h>
#include "ntn_core.h"

typedef struct { double x, v, p00, p01, p11, t; int init; } ntn_kf_t;     /* constant-velocity Kalman */
void   ntn_kf_predict(ntn_kf_t *k, double t, double accel_var);
void   ntn_kf_update(ntn_kf_t *k, double t, double z, double r_var, double accel_var);

enum { NTN_RT_WAIT = 0, NTN_RT_OK = 1, NTN_RT_PREDICT = 2, NTN_RT_LOST = 3 };
enum { NTN_SRC_NONE = 0, NTN_SRC_ATTACH = 1, NTN_SRC_POLICY = 2, NTN_SRC_A3 = 3, NTN_SRC_FALLBACK = 4 };

typedef struct {
    double stale_s;        /* older than this => use prediction            (0.10) */
    double lost_s;         /* older than this => cell offline / watchdog   (1.00) */
    double dwell_s;        /* minimum time between non-emergency handovers (2.0)  */
    double a3_hyst_db;     /* backstop: neighbour better by this ...       (3.0)  */
    double a3_ttt_s;       /* ... for this long                            (0.16) */
    double fc_hz;          /* carrier for Doppler                          (2e9)  */
    int32_t use_policy;    /* 1 = neural policy (sim-trained), 0 = A3 + watchdog only */
    int32_t use_fixed;     /* integer-only network */
} ntn_rt_cfg_t;

typedef struct {
    int32_t state, serving, handover, target, mode, source, online_cells;
    float   serving_sinr_db;
    double  lat_deg, lon_deg, alt_m;              /* filtered or predicted */
    double  pos_age_s, serving_age_s;
    double  doppler_hz, ta_s, range_m;            /* valid when doppler_valid */
    int32_t doppler_valid;
} ntn_rt_out_t;

typedef struct {
    ntn_rt_cfg_t cfg;
    ntn_kf_t pos[3];                              /* north, east, up (m) from the first fix */
    double lat0, lon0, pos_t; int has_pos;
    int32_t n_cells;
    struct { ntn_kf_t sinr; double t_rx, rsrp; int seen; float feat[NTN_NF]; ntn_orbit_t orbit; int has_orbit; } cell[NTN_MAX_DRONES];
    int32_t serving, prev; double t_ho, a3_since; int32_t a3_cand;
} ntn_rt_t;

void    ntn_rt_default_cfg(ntn_rt_cfg_t *c);
int32_t ntn_rt_init(ntn_rt_t *rt, const ntn_rt_cfg_t *c, int32_t n_cells);       /* 0 ok, -1 bad n_cells */
int32_t ntn_rt_feed_pos(ntn_rt_t *rt, double t, double lat, double lon, double alt_m, double vn, double ve, double vd);
int32_t ntn_rt_feed_cell(ntn_rt_t *rt, double t, int32_t cell, double rsrp_dbm, double sinr_db);
int32_t ntn_rt_feed_features(ntn_rt_t *rt, int32_t cell, const float f[NTN_NF]);
int32_t ntn_rt_set_orbit(ntn_rt_t *rt, int32_t cell, double alt_m, double inc_deg, double raan_deg, double phase_deg);
void    ntn_rt_step(ntn_rt_t *rt, double t, double t_orbit, ntn_rt_out_t *out);

#ifndef _WIN32
typedef struct { uint64_t cycles, overruns, stalls; double max_late_ms, max_step_ms, sum_late_ms; int realtime; } ntn_rt_stats_t;
typedef int  (*ntn_rt_tick_fn)(void *ctx, double t_mono, double period_s);   /* return non-zero to stop */
typedef void (*ntn_rt_stall_fn)(void *ctx, double stalled_s);                /* called from watchdog thread */
double  ntn_rt_now(void);
int32_t ntn_rt_run(double period_s, double stall_s, ntn_rt_tick_fn tick, ntn_rt_stall_fn stall, void *ctx,
                   ntn_rt_stats_t *stats);
#endif
#endif

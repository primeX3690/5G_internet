/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential. */
#ifndef _WIN32
#define _GNU_SOURCE
#endif
#include "rt_loop.h"
#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846
#define SINR_ACCEL 25.0        /* process noise of SINR rate, (dB/s^2)^2 */
#define POS_ACCEL  9.0         /* (m/s^2)^2 */

void ntn_kf_predict(ntn_kf_t *k, double t, double q) {
    double dt = t - k->t;
    if (!k->init || dt <= 0) return;
    k->x += k->v * dt;
    k->p00 += dt * (2 * k->p01 + dt * k->p11) + q * dt * dt * dt * dt / 4;
    k->p01 += dt * k->p11 + q * dt * dt * dt / 2;
    k->p11 += q * dt * dt;
    k->t = t;
}
void ntn_kf_update(ntn_kf_t *k, double t, double z, double r, double q) {
    if (!k->init) { k->x = z; k->v = 0; k->p00 = r; k->p01 = 0; k->p11 = 100; k->t = t; k->init = 1; return; }
    ntn_kf_predict(k, t, q);
    double s = k->p00 + r, g0 = k->p00 / s, g1 = k->p01 / s, y = z - k->x;
    double p00 = k->p00, p01 = k->p01;
    k->x += g0 * y; k->v += g1 * y;
    k->p00 = (1 - g0) * p00; k->p01 = (1 - g0) * p01; k->p11 -= g1 * p01;
}

void ntn_rt_default_cfg(ntn_rt_cfg_t *c) {
    c->stale_s = 0.10; c->lost_s = 1.0; c->dwell_s = 2.0; c->a3_hyst_db = 3.0; c->a3_ttt_s = 0.16;
    c->fc_hz = 2.0e9; c->use_policy = 1; c->use_fixed = 0;
}

int32_t ntn_rt_init(ntn_rt_t *rt, const ntn_rt_cfg_t *c, int32_t n) {
    static const float healthy[NTN_NF] = {1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f};
    if (n < 1 || n > NTN_MAX_DRONES) return -1;
    memset(rt, 0, sizeof *rt);
    if (c) rt->cfg = *c; else ntn_rt_default_cfg(&rt->cfg);
    rt->n_cells = n; rt->serving = -1; rt->prev = -1; rt->t_ho = -1e9; rt->a3_cand = -1;
    for (int i = 0; i < n; i++) memcpy(rt->cell[i].feat, healthy, sizeof healthy);
    return 0;
}

int32_t ntn_rt_feed_pos(ntn_rt_t *rt, double t, double lat, double lon, double alt, double vn, double ve, double vd) {
    if (!isfinite(lat) || !isfinite(lon) || !isfinite(alt) || !isfinite(vn) || !isfinite(ve) || !isfinite(vd)
        || fabs(lat) > 90 || fabs(lon) > 180) return -1;
    if (rt->has_pos && t < rt->pos_t) return -1;                      /* out of order */
    if (!rt->has_pos) { rt->lat0 = lat; rt->lon0 = lon; }
    double z[3] = {(lat - rt->lat0) * PI / 180 * NTN_RE,
                   (lon - rt->lon0) * PI / 180 * NTN_RE * cos(rt->lat0 * PI / 180), alt};
    double v[3] = {vn, ve, -vd};
    for (int i = 0; i < 3; i++) {
        ntn_kf_update(&rt->pos[i], t, z[i], 4.0, POS_ACCEL);
        rt->pos[i].v = v[i];                                          /* the autopilot EKF velocity is better than ours */
    }
    rt->pos_t = t; rt->has_pos = 1;
    return 0;
}

int32_t ntn_rt_feed_cell(ntn_rt_t *rt, double t, int32_t i, double rsrp, double sinr) {
    if (i < 0 || i >= rt->n_cells || !isfinite(sinr) || !isfinite(rsrp) || sinr < -50 || sinr > 60) return -1;
    if (rt->cell[i].seen && t < rt->cell[i].t_rx) return -1;
    if (rt->cell[i].seen && t - rt->cell[i].t_rx > rt->cfg.lost_s) rt->cell[i].sinr.init = 0;  /* re-acquired */
    ntn_kf_update(&rt->cell[i].sinr, t, sinr, 2.0, SINR_ACCEL);
    rt->cell[i].t_rx = t; rt->cell[i].rsrp = rsrp; rt->cell[i].seen = 1;
    return 0;
}

int32_t ntn_rt_feed_features(ntn_rt_t *rt, int32_t i, const float f[NTN_NF]) {
    if (i < 0 || i >= rt->n_cells) return -1;
    memcpy(rt->cell[i].feat, f, sizeof rt->cell[i].feat);
    return 0;
}

int32_t ntn_rt_set_orbit(ntn_rt_t *rt, int32_t i, double alt, double inc, double raan, double phase) {
    if (i < 0 || i >= rt->n_cells) return -1;
    ntn_orbit_init(&rt->cell[i].orbit, alt, inc, raan, phase); rt->cell[i].has_orbit = 1;
    return 0;
}

static void doppler(const ntn_rt_t *rt, double t_orbit, ntn_rt_out_t *o) {
    int s = o->serving;
    if (s < 0 || !rt->has_pos || o->pos_age_s > rt->cfg.lost_s || !rt->cell[s].has_orbit) return;
    double la = o->lat_deg * PI / 180, lo = o->lon_deg * PI / 180, r = NTN_RE + o->alt_m;
    double ue[3] = {r * cos(la) * cos(lo), r * cos(la) * sin(lo), r * sin(la)};
    double vn = rt->pos[0].v, ve = rt->pos[1].v, vu = rt->pos[2].v;
    double uv[3] = {-sin(lo) * ve - sin(la) * cos(lo) * vn + cos(la) * cos(lo) * vu,
                     cos(lo) * ve - sin(la) * sin(lo) * vn + cos(la) * sin(lo) * vu,
                     cos(la) * vn + sin(la) * vu};
    double p[3], pv[3], range;
    ntn_orbit_posvel(&rt->cell[s].orbit, t_orbit, p, pv);
    double rr = ntn_range_rate(ue, uv, p, pv, &range);
    o->doppler_hz = ntn_doppler_hz(rt->cfg.fc_hz, rr); o->range_m = range;
    o->ta_s = 2 * range / NTN_C_MPS; o->doppler_valid = 1;
}

static void switch_to(ntn_rt_t *rt, ntn_rt_out_t *o, double t, int target, int mode, int source) {
    o->handover = rt->serving >= 0; o->target = target; o->mode = o->handover ? mode : NTN_HO_NONE; o->source = source;
    rt->prev = rt->serving; rt->serving = target; rt->t_ho = t; rt->a3_cand = -1;
}

void ntn_rt_step(ntn_rt_t *rt, double t, double t_orbit, ntn_rt_out_t *o) {
    ntn_drone_t d[NTN_MAX_DRONES];
    double sinr[NTN_MAX_DRONES] = {0}, age[NTN_MAX_DRONES] = {0};
    int best = -1;
    memset(o, 0, sizeof *o); o->target = -1;
    for (int i = 0; i < rt->n_cells; i++) {
        age[i] = rt->cell[i].seen ? t - rt->cell[i].t_rx : 1e9;
        int on = age[i] <= rt->cfg.lost_s;
        if (on) {
            ntn_kf_t k = rt->cell[i].sinr;                 /* predict on a copy: measurements own the state */
            double horizon = age[i] < 0.3 ? age[i] : 0.3;  /* never extrapolate a trend for long */
            sinr[i] = k.x + k.v * horizon;
            if (age[i] > rt->cfg.stale_s) sinr[i] -= 3.0 * (age[i] - rt->cfg.stale_s);   /* distrust old data */
            o->online_cells++;
            if (best < 0 || sinr[i] > sinr[best]) best = i;
        } else sinr[i] = -200.0;
        d[i].online = (uint8_t)on;
        d[i].sinr_filt_db = (float)sinr[i];
        d[i].sinr_raw_db = (float)(on ? sinr[i] : -200.0);
        memcpy(d[i].feat, rt->cell[i].feat, sizeof d[i].feat);
    }

    if (rt->serving < 0) {
        if (best >= 0 && sinr[best] > NTN_MIN_SINR_DB) switch_to(rt, o, t, best, NTN_HO_NONE, NTN_SRC_ATTACH);
    } else {
        int s = rt->serving;
        int serving_dead = age[s] > rt->cfg.lost_s;
        int serving_bad = serving_dead || sinr[s] <= NTN_MIN_SINR_DB;
        int done = 0;
        if (serving_dead) {                                 /* signal watchdog */
            if (best >= 0 && sinr[best] > NTN_MIN_SINR_DB) { switch_to(rt, o, t, best, NTN_HO_HARD, NTN_SRC_FALLBACK); }
            done = 1;
        }
        if (!done && rt->cfg.use_policy && rt->n_cells >= 2 && age[s] <= rt->cfg.stale_s) {
            ntn_ctx_t c = {s, rt->prev, (float)(t - rt->t_ho > 1e6 ? 1e6 : t - rt->t_ho)};
            ntn_decision_t dec = ntn_set_decide(rt->n_cells, d, &c, rt->cfg.use_fixed);
            int j = dec.target;
            /* guard rail: the policy was trained in simulation, so it may only pick a sane target */
            if (dec.mode != NTN_HO_NONE && j >= 0 && d[j].online && age[j] <= rt->cfg.stale_s
                && sinr[j] > NTN_MIN_SINR_DB && sinr[j] >= sinr[s] - 1.0
                && (t - rt->t_ho >= rt->cfg.dwell_s || serving_bad)) {
                switch_to(rt, o, t, j, dec.mode, NTN_SRC_POLICY); done = 1;
            }
        }
        if (!done) {                                        /* A3 backstop */
            if (best >= 0 && best != s && sinr[best] > NTN_MIN_SINR_DB && sinr[best] > sinr[s] + rt->cfg.a3_hyst_db
                && (t - rt->t_ho >= rt->cfg.dwell_s || serving_bad)) {
                if (rt->a3_cand != best) { rt->a3_cand = best; rt->a3_since = t; }
                if (t - rt->a3_since >= rt->cfg.a3_ttt_s - 1e-9) switch_to(rt, o, t, best, NTN_HO_HARD, NTN_SRC_A3);
            } else rt->a3_cand = -1;
        }
    }

    o->serving = rt->serving;
    if (rt->serving >= 0) { o->serving_sinr_db = (float)sinr[rt->serving]; o->serving_age_s = age[rt->serving]; }
    if (rt->has_pos) {
        o->pos_age_s = t - rt->pos_t;
        double h = o->pos_age_s > rt->cfg.lost_s ? rt->cfg.lost_s : (o->pos_age_s > 0 ? o->pos_age_s : 0);
        double n = rt->pos[0].x + rt->pos[0].v * h, e = rt->pos[1].x + rt->pos[1].v * h;
        o->lat_deg = rt->lat0 + n / NTN_RE * 180 / PI;
        o->lon_deg = rt->lon0 + e / (NTN_RE * cos(rt->lat0 * PI / 180)) * 180 / PI;
        o->alt_m = rt->pos[2].x + rt->pos[2].v * h;
    }
    if (!rt->has_pos && !o->online_cells && rt->serving < 0) o->state = NTN_RT_WAIT;
    else if (o->online_cells == 0 || (rt->serving >= 0 && o->serving_age_s > rt->cfg.lost_s)
             || (rt->has_pos && o->pos_age_s > rt->cfg.lost_s)) o->state = NTN_RT_LOST;
    else if ((rt->serving >= 0 && o->serving_age_s > rt->cfg.stale_s)
             || (rt->has_pos && o->pos_age_s > 2 * rt->cfg.stale_s + 0.1)) o->state = NTN_RT_PREDICT;
    else o->state = NTN_RT_OK;
    doppler(rt, t_orbit, o);
}

/* ------------------------------------------------------------------ fixed-rate runner (Linux) */
#ifndef _WIN32
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>

double ntn_rt_now(void) {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}

typedef struct {
    pthread_mutex_t mu; double beat; int running; double stall_s;
    ntn_rt_stall_fn fn; void *ctx; ntn_rt_stats_t *st;
} wd_t;

static void *watchdog(void *arg) {
    wd_t *w = arg; int tripped = 0;
    struct timespec nap = {0, 5000000};
    for (;;) {
        nanosleep(&nap, NULL);
        pthread_mutex_lock(&w->mu);
        int run = w->running; double age = ntn_rt_now() - w->beat;
        if (run && age > w->stall_s && !tripped) { tripped = 1; w->st->stalls++; pthread_mutex_unlock(&w->mu);
            if (w->fn) w->fn(w->ctx, age);
            continue; }
        if (age <= w->stall_s) tripped = 0;
        pthread_mutex_unlock(&w->mu);
        if (!run) return NULL;
    }
}

int32_t ntn_rt_run(double period, double stall_s, ntn_rt_tick_fn tick, ntn_rt_stall_fn stall, void *ctx,
                   ntn_rt_stats_t *st) {
    memset(st, 0, sizeof *st);
    wd_t w = {PTHREAD_MUTEX_INITIALIZER, ntn_rt_now(), 1, stall_s, stall, ctx, st};
    pthread_t th;
    if (pthread_create(&th, NULL, watchdog, &w)) return -1;
    struct sched_param sp = {.sched_priority = 40};     /* needs root or CAP_SYS_NICE; falls back quietly */
    st->realtime = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0 && mlockall(MCL_CURRENT | MCL_FUTURE) == 0;
    struct timespec next; clock_gettime(CLOCK_MONOTONIC, &next);
    long step_ns = (long)(period * 1e9 + 0.5);
    for (;;) {
        next.tv_nsec += step_ns;
        while (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL)) { }
        double now = ntn_rt_now(), late = now - ((double)next.tv_sec + 1e-9 * (double)next.tv_nsec);
        pthread_mutex_lock(&w.mu); w.beat = now; pthread_mutex_unlock(&w.mu);
        int stop = tick(ctx, now, period);
        double used = ntn_rt_now() - now;
        st->cycles++; st->sum_late_ms += late * 1e3;
        if (late * 1e3 > st->max_late_ms) st->max_late_ms = late * 1e3;
        if (used * 1e3 > st->max_step_ms) st->max_step_ms = used * 1e3;
        if (late + used > period) {                      /* deadline miss: resynchronise, do not burst */
            st->overruns++; clock_gettime(CLOCK_MONOTONIC, &next);
        }
        if (stop) break;
    }
    pthread_mutex_lock(&w.mu); w.running = 0; pthread_mutex_unlock(&w.mu);
    pthread_join(th, NULL);
    return 0;
}
#endif

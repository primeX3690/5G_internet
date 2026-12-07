/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential. */
#include "ntn_core.h"
#include <math.h>

#define PI 3.14159265358979323846

/* ------------------------------ orbit ------------------------------ */
static void mat3_mul(const double a[9], const double b[9], double c[9]) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            c[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
}
static void mat3_vec(const double m[9], const double v[3], double o[3]) {
    for (int i = 0; i < 3; i++) o[i] = m[3 * i] * v[0] + m[3 * i + 1] * v[1] + m[3 * i + 2] * v[2];
}

void ntn_orbit_init(ntn_orbit_t *o, double alt_m, double inc_deg, double raan_deg, double phase_deg) {
    double ci = cos(inc_deg * PI / 180.0), si = sin(inc_deg * PI / 180.0);
    double cr = cos(raan_deg * PI / 180.0), sr = sin(raan_deg * PI / 180.0);
    const double rx[9] = {1, 0, 0, 0, ci, -si, 0, si, ci};
    const double rz[9] = {cr, -sr, 0, sr, cr, 0, 0, 0, 1};
    o->a = NTN_RE + alt_m;
    o->n = sqrt(NTN_MU / (o->a * o->a * o->a));
    o->phase = phase_deg * PI / 180.0;
    mat3_mul(rz, rx, o->q);
}

void ntn_orbit_posvel(const ntn_orbit_t *o, double t, double pos[3], double vel[3]) {
    double u = o->phase + o->n * t, cu = cos(u), su = sin(u);
    double ro[3] = {o->a * cu, o->a * su, 0.0}, vo[3] = {-o->a * o->n * su, o->a * o->n * cu, 0.0};
    double re[3], ve[3], th = NTN_OMEGA_E * t, c = cos(-th), s = sin(-th);
    mat3_vec(o->q, ro, re); mat3_vec(o->q, vo, ve);
    const double rot[9] = {c, -s, 0, s, c, 0, 0, 0, 1};
    mat3_vec(rot, re, pos); mat3_vec(rot, ve, vel);
    vel[0] -= -NTN_OMEGA_E * pos[1];   /* omega x r = (-w*y, w*x, 0) */
    vel[1] -=  NTN_OMEGA_E * pos[0];
}

/* ------------------------- Doppler / timing ------------------------ */
double ntn_range_rate(const double ue[3], const double ue_v[3], const double p[3], const double pv[3], double *range_m) {
    double d[3] = {p[0] - ue[0], p[1] - ue[1], p[2] - ue[2]};
    double r = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    double rr = (d[0] * (pv[0] - ue_v[0]) + d[1] * (pv[1] - ue_v[1]) + d[2] * (pv[2] - ue_v[2])) / r;
    if (range_m) *range_m = r;
    return rr;
}
double ntn_doppler_hz(double fc_hz, double rr) { return -fc_hz * rr / NTN_C_MPS; }

void ntn_compensation(double fc, const double ue[3], const double p[3], const double pv[3],
                      const double ref[3], double feeder, ntn_comp_t *o) {
    const double z[3] = {0, 0, 0};
    double du, dr, rru = ntn_range_rate(ue, z, p, pv, &du), rrr = ntn_range_rate(ref, z, p, pv, &dr);
    o->doppler_ue_hz = ntn_doppler_hz(fc, rru);
    o->doppler_ref_hz = ntn_doppler_hz(fc, rrr);
    o->residual_hz = o->doppler_ue_hz - o->doppler_ref_hz;
    o->delay_ue_s = du / NTN_C_MPS; o->delay_ref_s = dr / NTN_C_MPS;
    o->ta_ue_s = 2.0 * du / NTN_C_MPS;
    o->ta_common_s = 2.0 * feeder;                 /* service link is NOT part of the common TA (Rel-17) */
    o->diff_delay_s = (du - dr) / NTN_C_MPS;
}

int32_t ntn_k_offset_slots(double ta) {
    double x = ta / 1e-3 - 1e-12;                  /* 15 kHz slot = 1 ms */
    int32_t k = (int32_t)x;
    return (x > (double)k) ? k + 1 : k;
}
int32_t ntn_residual_ok(double res, double scs, double frac) { return fabs(res) <= frac * scs; }

/* ------------------------- observation builder --------------------- */
static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float normf(float s) { return (clampf(s, -30.0f, 40.0f) + 30.0f) / 70.0f; }

void ntn_build_obs(int32_t n, const ntn_drone_t *d, const ntn_ctx_t *c, float rows[][NTN_ROW], float pool[NTN_POOL]) {
    float own[NTN_MAX_DRONES][NTN_OWN], mean[NTN_OWN] = {0}, mx[NTN_OWN], ctx3[3] = {0, 0, 0}, wind = 0.0f;
    for (int32_t i = 0; i < n; i++) {
        float on = d[i].online ? 1.0f : 0.0f; const float *f = d[i].feat;
        float dr = f[1] / 0.2f;
        own[i][0] = normf(d[i].sinr_raw_db) * on; own[i][1] = normf(d[i].sinr_filt_db) * on;
        own[i][2] = f[0] * on; own[i][3] = f[2] * on; own[i][4] = on;
        own[i][5] = (i == c->serving) ? 1.0f : 0.0f;
        own[i][6] = (i == c->prev && c->since_ho_s < 10.0f) ? 1.0f : 0.0f;
        own[i][7] = (dr > 2.0f ? 2.0f : dr) * on; own[i][8] = f[5] * on; own[i][9] = clampf(f[3], -1.0f, 1.0f) * on;
        wind += f[4];
    }
    if (c->serving >= 0 && c->serving < n) { ctx3[0] = own[c->serving][1]; ctx3[1] = own[c->serving][2]; ctx3[2] = own[c->serving][3]; }
    float g0 = (wind / (float)n) / 15.0f, g1 = clampf(c->since_ho_s, 0.0f, 20.0f) / 20.0f;
    for (int k = 0; k < NTN_OWN; k++) { mx[k] = own[0][k]; }
    for (int32_t i = 0; i < n; i++)
        for (int k = 0; k < NTN_OWN; k++) { mean[k] += own[i][k]; if (own[i][k] > mx[k]) mx[k] = own[i][k]; }
    for (int32_t i = 0; i < n; i++) {
        for (int k = 0; k < NTN_OWN; k++) rows[i][k] = own[i][k];
        for (int k = 0; k < 3; k++) rows[i][NTN_OWN + k] = ctx3[k];
        rows[i][13] = g0; rows[i][14] = g1;
    }
    for (int k = 0; k < NTN_OWN; k++) { pool[k] = mean[k] / (float)n; pool[NTN_OWN + k] = mx[k]; }
    for (int k = 0; k < 3; k++) pool[20 + k] = ctx3[k];
    pool[23] = g0; pool[24] = g1;
}

/* ----------------------------- float network ------------------------ */
#ifndef NTN_NO_FLOAT_WEIGHTS
static void dense_f(const float *a, int in, const float *W, int out, const float *b, int use_tanh, float *y) {
    for (int j = 0; j < out; j++) {
        float s = b[j];
        for (int i = 0; i < in; i++) s += a[i] * W[i * out + j];
        y[j] = use_tanh ? tanhf(s) : s;
    }
}

int32_t ntn_set_act(int32_t n, float rows[][NTN_ROW], const float pool[NTN_POOL]) {
    float h1[NTN_H1], h2[NTN_H1], o, best = -1e30f; int32_t arg = 0;
    for (int32_t i = 0; i < n; i++) {
        dense_f(rows[i], NTN_ROW, &NTN_SC_W0[0][0], NTN_H1, NTN_SC_B0, 1, h1);
        dense_f(h1, NTN_H1, &NTN_SC_W1[0][0], NTN_H1, NTN_SC_B1, 1, h2);
        o = NTN_SC_B2[0];
        for (int j = 0; j < NTN_H1; j++) o += h2[j] * NTN_SC_W2[j];
        if (o > best) { best = o; arg = i; }
    }
    float hin[NTN_ROW], hh[NTN_HD];
    for (int k = 0; k < NTN_OWN; k++) hin[k] = pool[k];
    for (int k = 0; k < 5; k++) hin[NTN_OWN + k] = pool[20 + k];
    dense_f(hin, NTN_ROW, &NTN_HD_W0[0][0], NTN_HD, NTN_HD_B0, 1, hh);
    o = NTN_HD_B1[0];
    for (int j = 0; j < NTN_HD; j++) o += hh[j] * NTN_HD_W1[j];
    if (o > best) { best = o; arg = n; }
    return arg;
}

float ntn_risk_predict(const float f[NTN_NF]) {
    float x[NTN_NF], h[NTN_RISK_H], z = NTN_RISK_B2[0];
    for (int i = 0; i < NTN_NF; i++) x[i] = (f[i] - NTN_RISK_MU[i]) / NTN_RISK_SD[i];
    for (int j = 0; j < NTN_RISK_H; j++) {
        float a = NTN_RISK_B1[j];
        for (int i = 0; i < NTN_NF; i++) a += x[i] * NTN_RISK_W1[i][j];
        h[j] = tanhf(a); z += h[j] * NTN_RISK_W2[j];
    }
    z = clampf(z, -30.0f, 30.0f);
    return 1.0f / (1.0f + expf(-z));
}
#endif

/* --------------------- fixed-point (Q12) network -------------------- */
#ifndef NTN_NO_FIXED_WEIGHTS
static int16_t q12f(float x) {
    float v = floorf(x * 4096.0f + 0.5f);
    return (int16_t)(v < -32768.0f ? -32768.0f : (v > 32767.0f ? 32767.0f : v));
}
static int32_t lut_eval(const int16_t *t, int32_t x, int32_t lim, int shift) {
    if (x >= lim) return t[256];
    if (x <= -lim) return t[0];
    int32_t pos = x + lim, idx = pos >> shift, frac = pos & ((1 << shift) - 1);
    return t[idx] + (((int32_t)t[idx + 1] - (int32_t)t[idx]) * frac >> shift);
}
static int32_t tanh_fx(int32_t x) { return lut_eval(NTN_TANH_LUT, x, 4 * 4096, 7); }
static int32_t sig_fx(int32_t x) { return lut_eval(NTN_SIG_LUT, x, 8 * 4096, 8); }

static void dense_fx(const int16_t *a, int in, const int16_t *W, int out, const int16_t *b, int use_tanh, int16_t *y) {
    for (int j = 0; j < out; j++) {
        int32_t acc = 0;
        for (int i = 0; i < in; i++) acc += ((int32_t)W[i * out + j] * (int32_t)a[i]) >> 4;
        int32_t z = ((acc + 128) >> 8) + b[j];
        z = z < -32768 ? -32768 : (z > 32767 ? 32767 : z);
        y[j] = (int16_t)(use_tanh ? tanh_fx(z) : z);
    }
}

int32_t ntn_set_logits_fx(int32_t n, float rows[][NTN_ROW], const float pool[NTN_POOL], int32_t *lg) {
    int16_t a[NTN_ROW], h1[NTN_H1], h2[NTN_H1], o[1]; int32_t arg = 0;
    for (int32_t i = 0; i < n; i++) {
        for (int k = 0; k < NTN_ROW; k++) a[k] = q12f(rows[i][k]);
        dense_fx(a, NTN_ROW, &NTN_Q_SC_W0[0][0], NTN_H1, NTN_Q_SC_B0, 1, h1);
        dense_fx(h1, NTN_H1, &NTN_Q_SC_W1[0][0], NTN_H1, NTN_Q_SC_B1, 1, h2);
        dense_fx(h2, NTN_H1, &NTN_Q_SC_W2[0], 1, NTN_Q_SC_B2, 0, o);
        lg[i] = o[0];
    }
    int16_t hin[NTN_ROW], hh[NTN_HD];
    for (int k = 0; k < NTN_OWN; k++) hin[k] = q12f(pool[k]);
    for (int k = 0; k < 5; k++) hin[NTN_OWN + k] = q12f(pool[20 + k]);
    dense_fx(hin, NTN_ROW, &NTN_Q_HD_W0[0][0], NTN_HD, NTN_Q_HD_B0, 1, hh);
    dense_fx(hh, NTN_HD, &NTN_Q_HD_W1[0], 1, NTN_Q_HD_B1, 0, o);
    lg[n] = o[0];
    for (int32_t i = 1; i <= n; i++) if (lg[i] > lg[arg]) arg = i;
    return arg;
}

int32_t ntn_set_act_fx(int32_t n, float rows[][NTN_ROW], const float pool[NTN_POOL]) {
    int32_t lg[NTN_MAX_DRONES + 1];
    return ntn_set_logits_fx(n, rows, pool, lg);
}

int32_t ntn_risk_q12_fx(const float f[NTN_NF]) {
    int16_t x[NTN_NF], h[NTN_RISK_H], o[1];
    for (int i = 0; i < NTN_NF; i++) {
        float mu = 0.0f, sd = 1.0f;
#ifndef NTN_NO_FLOAT_WEIGHTS
        mu = NTN_RISK_MU[i]; sd = NTN_RISK_SD[i];
#endif
        x[i] = q12f((f[i] - mu) / sd);
    }
    dense_fx(x, NTN_NF, &NTN_Q_RISK_W1[0][0], NTN_RISK_H, NTN_Q_RISK_B1, 1, h);
    dense_fx(h, NTN_RISK_H, &NTN_Q_RISK_W2[0], 1, NTN_Q_RISK_B2, 0, o);
    return sig_fx(o[0]);
}
#endif

/* ------------------------------ decisions --------------------------- */
ntn_decision_t ntn_action_to_decision(int32_t a, int32_t n, const ntn_drone_t *d, int32_t serving) {
    ntn_decision_t r = {-1, NTN_HO_NONE};
    if (a < n) {
        if (a != serving) { r.target = a; r.mode = NTN_HO_CHO; }
        return r;
    }
    int32_t j = -1; float m = -1e30f;
    for (int32_t k = 0; k < n; k++) {
        if (!d[k].online || k == serving) continue;
        if (d[k].sinr_filt_db > m) { m = d[k].sinr_filt_db; j = k; }
    }
    if (j >= 0 && m > NTN_MIN_SINR_DB) { r.target = j; r.mode = NTN_HO_HARD; }
    return r;
}

ntn_decision_t ntn_set_decide(int32_t n, const ntn_drone_t *d, const ntn_ctx_t *c, int32_t use_fixed) {
    float rows[NTN_MAX_DRONES][NTN_ROW], pool[NTN_POOL]; int32_t a = 0;
    ntn_build_obs(n, d, c, rows, pool);
#if !defined(NTN_NO_FIXED_WEIGHTS)
    if (use_fixed) a = ntn_set_act_fx(n, rows, pool);
#endif
#if !defined(NTN_NO_FLOAT_WEIGHTS)
    if (!use_fixed) a = ntn_set_act(n, rows, pool);
#endif
    return ntn_action_to_decision(a, n, d, c->serving);
}

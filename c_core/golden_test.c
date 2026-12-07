/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Golden-vector test: C core vs Python reference. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "ntn_core.h"

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; if (fails < 10) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static int split(char *s, char **parts) {   /* split on " | " */
    int n = 0; parts[n++] = s;
    char *p;
    while ((p = strstr(parts[n - 1], " | ")) != NULL && n < 12) { *p = 0; parts[n++] = p + 3; }
    return n;
}
static int nd(const char *s, double *o) { int n = 0; char *e; while (1) { double v = strtod(s, &e); if (e == s) break; o[n++] = v; s = e; } return n; }
static int nf(const char *s, float *o) { int n = 0; char *e; while (1) { float v = strtof(s, &e); if (e == s) break; o[n++] = v; s = e; } return n; }

int main(int argc, char **argv) {
    FILE *f = fopen(argc > 1 ? argv[1] : "../tests/golden/ntn_golden.txt", "r");
    if (!f) { printf("golden file missing\n"); return 2; }
    static char line[200000]; char *parts[12]; static float fl[4000];
    int orb = 0, comp = 0, koff = 0, risk = 0, set = 0, fl_ok = 0, fl_n = 0;
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\n")] = 0;
        char *sp = strchr(line, ' '); *sp = 0; const char *tag = line; split(sp + 1, parts);
        if (!strcmp(tag, "ORBIT")) {
            double i[5], e[6], p[3], v[3]; ntn_orbit_t o; nd(parts[0], i); nd(parts[1], e);
            ntn_orbit_init(&o, i[0], i[1], i[2], i[3]); ntn_orbit_posvel(&o, i[4], p, v);
            for (int k = 0; k < 3; k++) { CHECK(fabs(p[k] - e[k]) < 1e-3, "orbit pos"); CHECK(fabs(v[k] - e[3 + k]) < 1e-6, "orbit vel"); }
            orb++;
        } else if (!strcmp(tag, "COMP")) {
            double i[14], e[8]; ntn_comp_t c; nd(parts[0], i); nd(parts[1], e);
            ntn_compensation(i[0], &i[1], &i[4], &i[7], &i[10], i[13], &c);
            double g[8] = {c.doppler_ue_hz, c.doppler_ref_hz, c.residual_hz, c.delay_ue_s, c.delay_ref_s, c.ta_ue_s, c.ta_common_s, c.diff_delay_s};
            for (int k = 0; k < 8; k++) CHECK(fabs(g[k] - e[k]) <= 1e-9 * (1.0 + fabs(e[k])) || fabs(g[k] - e[k]) < 1e-9, "comp[%d] %g vs %g", k, g[k], e[k]);
            comp++;
        } else if (!strcmp(tag, "KOFF")) {
            CHECK(ntn_k_offset_slots(atof(parts[0])) == atoi(parts[1]), "k_offset"); koff++;
        } else if (!strcmp(tag, "RISK")) {
            float x[NTN_NF]; nf(parts[0], x); double e[2]; nd(parts[1], e);
            CHECK(fabs(ntn_risk_predict(x) - e[0]) < 1e-4, "risk float");
            CHECK(ntn_risk_q12_fx(x) == (int32_t)e[1], "risk q12 %d vs %d", ntn_risk_q12_fx(x), (int)e[1]);
            risk++;
        } else if (!strcmp(tag, "SET")) {
            double h[4]; nd(parts[0], h); int n = (int)h[0]; ntn_ctx_t c = {(int32_t)h[1], (int32_t)h[2], (float)h[3]};
            int cnt = nf(parts[1], fl); ntn_drone_t dr[NTN_MAX_DRONES]; (void)cnt;
            for (int i = 0; i < n; i++) {
                const float *b = &fl[i * 9]; dr[i].sinr_raw_db = b[0]; dr[i].sinr_filt_db = b[1];
                for (int k = 0; k < NTN_NF; k++) { dr[i].feat[k] = b[2 + k]; }
                dr[i].online = b[8] > 0.5f;
            }
            float rows[NTN_MAX_DRONES][NTN_ROW], pool[NTN_POOL]; ntn_build_obs(n, dr, &c, rows, pool);
            static float er[4000]; float ep[NTN_POOL]; nf(parts[2], er); nf(parts[3], ep);
            for (int i = 0; i < n; i++) for (int k = 0; k < NTN_ROW; k++) CHECK(fabsf(rows[i][k] - er[i * NTN_ROW + k]) < 1e-5f, "rows");
            for (int k = 0; k < NTN_POOL; k++) CHECK(fabsf(pool[k] - ep[k]) < 1e-5f, "pool");
            double acts[2], lg[20], dec[4]; nd(parts[4], acts); int nl = nd(parts[5], lg); nd(parts[6], dec);
            int32_t got[NTN_MAX_DRONES + 1]; ntn_set_logits_fx(n, rows, pool, got);
            for (int k = 0; k < nl; k++) CHECK(got[k] == (int32_t)lg[k], "fixed logit %d: %d vs %d", k, got[k], (int)lg[k]);
            CHECK(ntn_set_act_fx(n, rows, pool) == (int32_t)acts[1], "fixed act");
            if (ntn_set_act(n, rows, pool) == (int32_t)acts[0]) { fl_ok++; }
            fl_n++;
            ntn_decision_t a = ntn_set_decide(n, dr, &c, 0), b = ntn_set_decide(n, dr, &c, 1);
            CHECK(a.target == (int)dec[0] && a.mode == (int)dec[1], "decision float"); CHECK(b.target == (int)dec[2] && b.mode == (int)dec[3], "decision fixed");
            set++;
        }
    }
    CHECK((double)fl_ok / fl_n >= 0.98, "float agreement %d/%d", fl_ok, fl_n);
    printf("c golden %s: orbit %d, comp %d, koff %d, risk %d, set %d; float agreement %d/%d\n", fails ? "FAILED" : "OK", orb, comp, koff, risk, set, fl_ok, fl_n);
    return fails ? 1 : 0;
}

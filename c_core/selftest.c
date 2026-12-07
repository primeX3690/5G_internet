/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. */
#include <stdio.h>
#include <math.h>
#include "ntn_core.h"

int main(void) {
    ntn_orbit_t o; double p[3], v[3], ue[3], z[3] = {0, 0, 0};
    ntn_orbit_init(&o, 600e3, 53.0, 0.0, 0.0);
    ntn_orbit_posvel(&o, 0.0, p, v);
    double r = sqrt(p[0]*p[0] + p[1]*p[1] + p[2]*p[2]);
    for (int i = 0; i < 3; i++) ue[i] = p[i] / r * NTN_RE;
    double rng, rr = ntn_range_rate(ue, z, p, v, &rng);
    int ok = fabs(rng - 600e3) < 1.0 && fabs(ntn_doppler_hz(2e9, rr)) < 1e-3;
    ok &= (ntn_k_offset_slots(2 * 600e3 / NTN_C_MPS) == 5);
    for (int n = 3; n <= NTN_MAX_DRONES; n += 5) {
        ntn_drone_t d[NTN_MAX_DRONES]; ntn_ctx_t c = {0, -1, 100.0f};
        for (int i = 0; i < n; i++) {
            d[i].sinr_raw_db = d[i].sinr_filt_db = 12.0f - 2.0f * i; d[i].online = 1;
            float f[NTN_NF] = {0.8f, 0.05f, 1.0f, 0.0f, 6.0f, 1.0f};
            for (int k = 0; k < NTN_NF; k++) d[i].feat[k] = f[k];
        }
        ntn_decision_t a = ntn_set_decide(n, d, &c, 0), b = ntn_set_decide(n, d, &c, 1);
        printf("n=%2d float: target=%d mode=%d | fixed: target=%d mode=%d\n", n, a.target, a.mode, b.target, b.mode);
    }
    printf("selftest: %s | risk float=%.4f fixed(q12)=%d\n", ok ? "PASS" : "FAIL",
           ntn_risk_predict((float[NTN_NF]){0.8f, 0.05f, 1.0f, 0.0f, 6.0f, 1.0f}), (int)ntn_risk_q12_fx((float[NTN_NF]){0.8f, 0.05f, 1.0f, 0.0f, 6.0f, 1.0f}));
    return ok ? 0 : 1;
}

/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential. */
#define NTN_SDK_BUILD
#include "ntn_sdk.h"
#include "license.h"
#include "rt_loop.h"
#include <stdlib.h>
#include <string.h>
#include <time.h>

struct ntn_sdk { ntn_rt_t rt; ntn_license_t lic; };

int32_t ntn_sdk_abi(void) { return NTN_SDK_ABI; }
int ntn_sdk_hwid(char out[65]) { return out ? ntn_hwid(out) : NTN_SDK_EARG; }
const char *ntn_sdk_strerror(int c) {
    if (c == NTN_SDK_EARG) return "invalid argument";
    if (c == NTN_SDK_EFEATURE) return "feature not in licence";
    return ntn_license_strerror(c);
}
int ntn_sdk_open(const char *lic, const char *state, int32_t n, double fc, ntn_sdk_t **out) {
    if (!out || !(fc > 0)) return NTN_SDK_EARG;
    *out = NULL;
    ntn_license_t l;
    int rc = ntn_license_check(lic, state, &l);
    if (rc) return rc;
    ntn_sdk_t *h = calloc(1, sizeof *h);
    ntn_rt_cfg_t c; ntn_rt_default_cfg(&c); c.fc_hz = fc;
    if (!h || ntn_rt_init(&h->rt, &c, n)) { free(h); return NTN_SDK_EARG; }
    h->lic = l; *out = h;
    return 0;
}
int ntn_sdk_feed_position(ntn_sdk_t *h, double t, double lat, double lon, double alt, double vn, double ve, double vd) {
    return h && !ntn_rt_feed_pos(&h->rt, t, lat, lon, alt, vn, ve, vd) ? 0 : NTN_SDK_EARG;
}
int ntn_sdk_feed_cell(ntn_sdk_t *h, double t, int32_t cell, double rsrp, double sinr) {
    return h && !ntn_rt_feed_cell(&h->rt, t, cell, rsrp, sinr) ? 0 : NTN_SDK_EARG;
}
int ntn_sdk_set_orbit(ntn_sdk_t *h, int32_t cell, double alt, double inc, double raan, double phase) {
    if (!h) return NTN_SDK_EARG;
    if (!(h->lic.features & NTN_FEAT_DOPPLER)) return NTN_SDK_EFEATURE;
    return ntn_rt_set_orbit(&h->rt, cell, alt, inc, raan, phase) ? NTN_SDK_EARG : 0;
}
int ntn_sdk_step(ntn_sdk_t *h, double t, double t_unix, ntn_sdk_out_t *o) {
    if (!h || !o) return NTN_SDK_EARG;
    if ((int64_t)time(NULL) > h->lic.expires) return NTN_LIC_EXPIRED;   /* long-running processes expire too */
    if (!(h->lic.features & NTN_FEAT_HANDOVER)) return NTN_SDK_EFEATURE;
    ntn_rt_out_t r;
    ntn_rt_step(&h->rt, t, t_unix, &r);
    memset(o, 0, sizeof *o);
    o->state = r.state; o->serving = r.serving; o->handover = r.handover; o->target = r.target; o->mode = r.mode;
    o->source = r.source; o->online_cells = r.online_cells; o->doppler_valid = r.doppler_valid;
    o->serving_sinr_db = r.serving_sinr_db; o->doppler_hz = r.doppler_hz; o->ta_s = r.ta_s;
    return 0;
}
void ntn_sdk_close(ntn_sdk_t *h) { free(h); }

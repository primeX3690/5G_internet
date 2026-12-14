/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential. */
#include "mavlink_min.h"
#include <string.h>

#define COMP_ONBOARD 191

static int crc_extra(uint32_t id) {
    switch (id) {
    case MAVMIN_HEARTBEAT: return 50;
    case MAVMIN_GPS_RAW_INT: return 24;
    case MAVMIN_GLOBAL_POSITION_INT: return 104;
    case MAVMIN_STATUSTEXT: return 83;
    default: return -1;
    }
}
static uint16_t crc_acc(uint16_t crc, uint8_t b) {
    uint8_t t = (uint8_t)(b ^ (uint8_t)(crc & 0xff));
    t ^= (uint8_t)(t << 4);
    return (uint16_t)((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4));
}
static uint16_t crc_buf(const uint8_t *p, size_t n, int extra) {
    uint16_t c = 0xffff;
    for (size_t i = 0; i < n; i++) c = crc_acc(c, p[i]);
    return crc_acc(c, (uint8_t)extra);
}

int mavmin_parse(mavmin_parser_t *p, uint8_t byte, mavmin_msg_t *out) {
    if (p->n == 0 && byte != 0xFD && byte != 0xFE) return 0;
    p->buf[p->n++] = byte;
    if (p->n < 3) return 0;
    int v2 = p->buf[0] == 0xFD;
    size_t len = p->buf[1], hdr = v2 ? 10 : 6;
    size_t total = hdr + len + 2 + (v2 && (p->buf[2] & 1) ? 13 : 0);   /* signature block */
    if (p->n < total) return 0;
    p->n = 0;
    uint32_t id = v2 ? (uint32_t)p->buf[7] | ((uint32_t)p->buf[8] << 8) | ((uint32_t)p->buf[9] << 16) : p->buf[5];
    int extra = crc_extra(id);
    if (extra < 0) return 0;
    uint16_t want = (uint16_t)(p->buf[hdr + len] | (p->buf[hdr + len + 1] << 8));
    if (crc_buf(p->buf + 1, hdr - 1 + len, extra) != want) { p->bad_crc++; return 0; }
    memset(out, 0, sizeof *out);                                       /* v2 trims trailing zero bytes */
    out->msgid = id; out->len = (uint8_t)len;
    out->sysid = p->buf[v2 ? 5 : 3]; out->compid = p->buf[v2 ? 6 : 4];
    memcpy(out->payload, p->buf + hdr, len);
    return 1;
}

static size_t pack(uint8_t *f, uint8_t seq, uint8_t sysid, uint32_t id, const uint8_t *pl, size_t n) {
    while (n > 1 && pl[n - 1] == 0) n--;
    f[0] = 0xFD; f[1] = (uint8_t)n; f[2] = 0; f[3] = 0; f[4] = seq; f[5] = sysid; f[6] = COMP_ONBOARD;
    f[7] = (uint8_t)id; f[8] = (uint8_t)(id >> 8); f[9] = (uint8_t)(id >> 16);
    memcpy(f + 10, pl, n);
    uint16_t c = crc_buf(f + 1, 9 + n, crc_extra(id));
    f[10 + n] = (uint8_t)c; f[11 + n] = (uint8_t)(c >> 8);
    return n + 12;
}
size_t mavmin_heartbeat(uint8_t *f, uint8_t seq, uint8_t sysid) {
    uint8_t pl[9] = {0, 0, 0, 0, 18 /* ONBOARD_CONTROLLER */, 8 /* AUTOPILOT_INVALID */, 0, 4 /* ACTIVE */, 3};
    return pack(f, seq, sysid, MAVMIN_HEARTBEAT, pl, sizeof pl);
}
size_t mavmin_statustext(uint8_t *f, uint8_t seq, uint8_t sysid, uint8_t severity, const char *text) {
    uint8_t pl[51] = {0};
    pl[0] = severity;
    for (size_t i = 0; i < 50 && text[i]; i++) pl[1 + i] = (uint8_t)text[i];
    return pack(f, seq, sysid, MAVMIN_STATUSTEXT, pl, sizeof pl);
}

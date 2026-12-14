/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
 *
 * ntn_hitl - edge daemon for Raspberry Pi / Jetson.
 *   Pixhawk (UART, or udp:PORT for SITL) --MAVLink--> position/velocity
 *   5G modem / SDR (UDP datagrams)       ----------> {"cell":0,"rsrp_dbm":-95.0,"sinr_db":11.5}
 *   -> 50 Hz ntn_core loop -> CSV + JSONL logs, STATUSTEXT back to the autopilot
 * Several objects may be packed in one datagram (one per line). The daemon never commands the vehicle.
 * With --modem-key FILE each datagram must be  payload "\nmac=" 64-hex  where mac = keyed BLAKE2b-256(payload)
 * and payload starts with a line "ts=<unix seconds>" that is fresh (2 s) and strictly increasing (no replays).
 */
#define _GNU_SOURCE
#include "rt_loop.h"
#include "mavlink_min.h"
#include "third_party/monocypher/monocypher.h"
#ifdef NTN_LICENSED
#include "license.h"
#endif
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;
static void on_signal(int s) { (void)s; g_stop = 1; }

typedef struct {
    ntn_rt_t rt;
    int fc_fd, fc_is_udp, modem_fd;
    struct sockaddr_in fc_peer; int has_peer;
    mavmin_parser_t parser;
    FILE *csv, *jsonl;
    uint8_t seq, sysid, fix_type; int have_fix_type, last_state;
    double t0, duration, t_hb, t_flush, t_json;
    int64_t expires;                                      /* licensed build only; 0 = none */
    unsigned long modem_ok, modem_bad, modem_auth_fail, pos_msgs, handovers;
    uint8_t key[64]; size_t key_len; double last_ts;
} app_t;

static double wall(void) {
    struct timespec ts; clock_gettime(CLOCK_REALTIME, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}

static int open_udp(const char *bind_ip, int port) {
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    struct sockaddr_in a = {0};
    a.sin_family = AF_INET; a.sin_port = htons((uint16_t)port);
    if (fd < 0 || inet_pton(AF_INET, bind_ip, &a.sin_addr) != 1 || bind(fd, (struct sockaddr *)&a, sizeof a)) {
        perror("udp"); exit(2);
    }
    return fd;
}

static int open_uart(const char *dev, int baud) {
    speed_t sp = baud == 57600 ? B57600 : baud == 115200 ? B115200 : baud == 460800 ? B460800 : baud == 921600 ? B921600 : 0;
    if (!sp) { fprintf(stderr, "unsupported baud %d\n", baud); exit(2); }
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    struct termios t;
    if (fd < 0 || tcgetattr(fd, &t)) { perror(dev); exit(2); }
    cfmakeraw(&t); cfsetispeed(&t, sp); cfsetospeed(&t, sp);
    t.c_cflag |= CLOCAL | CREAD; t.c_cflag &= ~CRTSCTS;
    if (tcsetattr(fd, TCSANOW, &t)) { perror("tcsetattr"); exit(2); }
    tcflush(fd, TCIOFLUSH);
    return fd;
}

static void fc_write(app_t *a, const uint8_t *f, size_t n) {
    ssize_t r = 0;
    if (!a->fc_is_udp) r = write(a->fc_fd, f, n);
    else if (a->has_peer) r = sendto(a->fc_fd, f, n, 0, (struct sockaddr *)&a->fc_peer, sizeof a->fc_peer);
    (void)r;                                              /* status is best effort */
}
static void say(app_t *a, int severity, const char *msg) {
    uint8_t f[80];
    fc_write(a, f, mavmin_statustext(f, a->seq++, a->sysid, (uint8_t)severity, msg));
}

static int32_t le32(const uint8_t *p) {
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}
static int16_t le16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

static void on_mavlink(app_t *a, const mavmin_msg_t *m, double t) {
    if (m->msgid == MAVMIN_HEARTBEAT && m->compid == 1) a->sysid = m->sysid;
    else if (m->msgid == MAVMIN_GPS_RAW_INT) { a->fix_type = m->payload[28]; a->have_fix_type = 1; }
    else if (m->msgid == MAVMIN_GLOBAL_POSITION_INT) {
        const uint8_t *p = m->payload;
        if (a->have_fix_type && a->fix_type < 3) return;
        if (le32(p + 4) == 0 && le32(p + 8) == 0) return;
        if (!ntn_rt_feed_pos(&a->rt, t, le32(p + 4) / 1e7, le32(p + 8) / 1e7, le32(p + 12) / 1e3,
                             le16(p + 20) / 100.0, le16(p + 22) / 100.0, le16(p + 24) / 100.0)) a->pos_msgs++;
    }
}

static int json_num(const char *s, const char *end, const char *key, double *out) {
    const char *k = strstr(s, key);
    if (!k || k >= end) return 0;
    k += strlen(key);
    while (*k == ' ' || *k == ':') k++;
    char *e; *out = strtod(k, &e);
    return e != k && isfinite(*out);
}

static void on_modem(app_t *a, char *buf, double t) {
    for (char *s = strchr(buf, '{'); s; s = strchr(s + 1, '{')) {
        char *end = strchr(s, '}');
        double cell, rsrp, sinr;
        if (end && json_num(s, end, "\"cell\"", &cell) && json_num(s, end, "\"rsrp_dbm\"", &rsrp)
            && json_num(s, end, "\"sinr_db\"", &sinr) && cell >= 0 && cell < NTN_MAX_DRONES
            && !ntn_rt_feed_cell(&a->rt, t, (int32_t)cell, rsrp, sinr)) a->modem_ok++;
        else a->modem_bad++;
    }
}

static int authentic(app_t *a, char *buf, size_t n) {
    uint8_t want[32], diff = 0; char hex[65];
    if (n < 70) return 0;
    char *m = buf + n - 69;                               /* "\nmac=" + 64 hex */
    if (memcmp(m, "\nmac=", 5) || strncmp(buf, "ts=", 3)) return 0;
    crypto_blake2b_keyed(want, 32, a->key, a->key_len, (const uint8_t *)buf, (size_t)(m - buf));
    for (int i = 0; i < 32; i++) snprintf(hex + 2 * i, 3, "%02x", want[i]);
    for (int i = 0; i < 64; i++) diff |= (uint8_t)(hex[i] ^ m[5 + i]);   /* constant time */
    double ts = strtod(buf + 3, NULL);
    if (diff || !(fabs(wall() - ts) <= 2.0) || ts <= a->last_ts) return 0;
    a->last_ts = ts; *m = 0;
    return 1;
}

static void drain(app_t *a, double t) {
    uint8_t buf[2048]; mavmin_msg_t m;
    for (int i = 0; i < 64; i++) {                       /* bounded: a flood cannot break the deadline */
        ssize_t n;
        if (a->fc_is_udp) {
            socklen_t sl = sizeof a->fc_peer;
            n = recvfrom(a->fc_fd, buf, sizeof buf, 0, (struct sockaddr *)&a->fc_peer, &sl);
            if (n > 0) a->has_peer = 1;
        } else n = read(a->fc_fd, buf, sizeof buf);
        if (n <= 0) break;
        for (ssize_t j = 0; j < n; j++) if (mavmin_parse(&a->parser, buf[j], &m)) on_mavlink(a, &m, t);
    }
    for (int i = 0; i < 64; i++) {
        ssize_t n = recv(a->modem_fd, buf, sizeof buf - 1, 0);
        if (n <= 0) break;
        buf[n] = 0;
        if (a->key_len && !authentic(a, (char *)buf, (size_t)n)) { a->modem_auth_fail++; continue; }
        on_modem(a, (char *)buf, t);
    }
}

static const char *STATE[] = {"WAIT", "OK", "PREDICT", "LOST"};
static const char *SRC[] = {"none", "attach", "policy", "a3", "fallback"};

static int tick(void *ctx, double t, double period) {
    app_t *a = ctx; ntn_rt_out_t o; (void)period;
    drain(a, t);
    double w = wall();
    if (a->expires && w > (double)a->expires) { fprintf(stderr, "license: expired\n"); return 1; }
    ntn_rt_step(&a->rt, t, w, &o);
    if (a->csv) fprintf(a->csv, "%.3f,%s,%d,%.2f,%d,%d,%d,%s,%.7f,%.7f,%.1f,%.3f,%.3f,%d,%.1f,%.6f\n", w, STATE[o.state],
                        o.serving, o.serving_sinr_db, o.handover, o.target, o.mode, SRC[o.source], o.lat_deg, o.lon_deg,
                        o.alt_m, o.pos_age_s, o.serving_age_s, o.doppler_valid, o.doppler_hz, o.ta_s);
    int event = o.handover || o.source == NTN_SRC_ATTACH || o.state != a->last_state;
    if (a->jsonl && (event || t - a->t_json >= 1.0)) {
        a->t_json = t;
        fprintf(a->jsonl, "{\"t\":%.3f,\"state\":\"%s\",\"serving\":%d,\"sinr_db\":%.2f,\"handover\":%s,\"target\":%d,"
                "\"source\":\"%s\",\"online_cells\":%d,\"doppler_hz\":%s", w, STATE[o.state], o.serving, o.serving_sinr_db,
                o.handover ? "true" : "false", o.target, SRC[o.source], o.online_cells, o.doppler_valid ? "" : "null}\n");
        if (o.doppler_valid) fprintf(a->jsonl, "%.1f}\n", o.doppler_hz);
    }
    if (o.handover) {
        char msg[64]; a->handovers++;
        snprintf(msg, sizeof msg, "NTN HO %d->%d %s", a->rt.prev, o.serving, SRC[o.source]);
        say(a, 6, msg);
    }
    if (o.state != a->last_state) {
        char msg[64]; snprintf(msg, sizeof msg, "NTN link %s", STATE[o.state]);
        say(a, o.state == NTN_RT_LOST ? 4 : 6, msg);
        a->last_state = o.state;
    }
    if (t - a->t_hb >= 1.0) { uint8_t f[32]; a->t_hb = t; fc_write(a, f, mavmin_heartbeat(f, a->seq++, a->sysid)); }
    if (t - a->t_flush >= 1.0) { a->t_flush = t; if (a->csv) fflush(a->csv); if (a->jsonl) fflush(a->jsonl); }
    return g_stop || (a->duration > 0 && t - a->t0 >= a->duration);
}

static void stalled(void *ctx, double s) { (void)ctx; fprintf(stderr, "WATCHDOG: loop stalled for %.0f ms\n", s * 1e3); }

static void usage(void) {
    puts("ntn_hitl --fc /dev/ttyACM0|udp:PORT [--baud 921600] [--modem-port 5600] [--modem-bind 127.0.0.1]\n"
         "         [--cells 2] [--log-dir logs] [--duration s] [--fc-hz 2e9] [--no-policy] [--fixed]\n"
         "         [--orbit CELL,alt_m,inc,raan,phase]... [--license file] [--modem-key file]");
}

int main(int argc, char **argv) {
    static app_t a;
    const char *keyfile = NULL, *fc = NULL, *bind_ip = "127.0.0.1", *dir = "logs", *orbit[NTN_MAX_DRONES], *lic = NULL;
    int baud = 921600, port = 5600, cells = 2, n_orbit = 0;
    ntn_rt_cfg_t cfg; ntn_rt_default_cfg(&cfg);
    for (int i = 1; i < argc; i++) {
        const char *k = argv[i];
        if (!strcmp(k, "--no-policy")) { cfg.use_policy = 0; continue; }
        if (!strcmp(k, "--fixed")) { cfg.use_fixed = 1; continue; }
        if (i + 1 >= argc) { usage(); return 2; }
        const char *v = argv[++i];
        if (!strcmp(k, "--fc")) fc = v;
        else if (!strcmp(k, "--baud")) baud = atoi(v);
        else if (!strcmp(k, "--modem-port")) port = atoi(v);
        else if (!strcmp(k, "--modem-bind")) bind_ip = v;
        else if (!strcmp(k, "--cells")) cells = atoi(v);
        else if (!strcmp(k, "--log-dir")) dir = v;
        else if (!strcmp(k, "--duration")) a.duration = atof(v);
        else if (!strcmp(k, "--fc-hz")) cfg.fc_hz = atof(v);
        else if (!strcmp(k, "--license")) lic = v;
        else if (!strcmp(k, "--modem-key")) keyfile = v;
        else if (!strcmp(k, "--orbit") && n_orbit < NTN_MAX_DRONES) orbit[n_orbit++] = v;
        else { usage(); return 2; }
    }
    (void)lic;
#ifdef NTN_LICENSED
    ntn_license_t info;
    int rc = ntn_license_check(lic, "ntn_license.state", &info);
    if (rc) { fprintf(stderr, "license: %s\n", ntn_license_strerror(rc)); return 3; }
    fprintf(stderr, "licensed to %s\n", info.customer);
    a.expires = info.expires;
#endif
    if (keyfile) {                                        /* 16..64 raw bytes, e.g. head -c 32 /dev/urandom > modem.key */
        FILE *k = fopen(keyfile, "rb");
        a.key_len = k ? fread(a.key, 1, sizeof a.key, k) : 0;
        if (k) fclose(k);
        if (a.key_len < 16) { fprintf(stderr, "modem key missing or shorter than 16 bytes\n"); return 2; }
    } else if (strcmp(bind_ip, "127.0.0.1")) fprintf(stderr, "warning: modem port is exposed without --modem-key\n");
    if (!fc || ntn_rt_init(&a.rt, &cfg, cells)) { usage(); return 2; }
    for (int i = 0; i < n_orbit; i++) {
        int c; double alt, inc, raan, ph;
        if (sscanf(orbit[i], "%d,%lf,%lf,%lf,%lf", &c, &alt, &inc, &raan, &ph) != 5
            || ntn_rt_set_orbit(&a.rt, c, alt, inc, raan, ph)) { fprintf(stderr, "bad --orbit %s\n", orbit[i]); return 2; }
    }
    if (!strncmp(fc, "udp:", 4)) { a.fc_is_udp = 1; a.fc_fd = open_udp("0.0.0.0", atoi(fc + 4)); }
    else a.fc_fd = open_uart(fc, baud);
    a.modem_fd = open_udp(bind_ip, port);
    a.sysid = 1;
    char path[1024], stamp[32];
    time_t now = time(NULL);
    strftime(stamp, sizeof stamp, "%Y%m%dT%H%M%SZ", gmtime(&now));
    mkdir(dir, 0755);
    snprintf(path, sizeof path, "%s/ntn_%s.csv", dir, stamp); a.csv = fopen(path, "w");
    snprintf(path, sizeof path, "%s/ntn_%s.jsonl", dir, stamp); a.jsonl = fopen(path, "w");
    if (!a.csv || !a.jsonl) { perror("log"); return 2; }
    fputs("t_unix,state,serving,sinr_db,handover,target,mode,source,lat,lon,alt_m,pos_age_s,serving_age_s,doppler_valid,doppler_hz,ta_s\n", a.csv);
    signal(SIGINT, on_signal); signal(SIGTERM, on_signal);
    a.t0 = ntn_rt_now();
    fprintf(stderr, "ntn_hitl: %d cells, fc=%s, modem udp %s:%d, logs in %s\n", cells, fc, bind_ip, port, dir);
    ntn_rt_stats_t st;
    if (ntn_rt_run(0.020, 0.100, tick, stalled, &a, &st)) { fprintf(stderr, "cannot start loop\n"); return 1; }
    fclose(a.csv); fclose(a.jsonl);
    fprintf(stderr, "cycles=%llu overruns=%llu stalls=%llu late_mean=%.3fms late_max=%.3fms step_max=%.3fms sched_fifo=%d "
            "pos=%lu modem_ok=%lu modem_bad=%lu modem_auth_fail=%lu bad_crc=%u handovers=%lu\n", (unsigned long long)st.cycles,
            (unsigned long long)st.overruns, (unsigned long long)st.stalls, st.sum_late_ms / (double)(st.cycles ? st.cycles : 1),
            st.max_late_ms, st.max_step_ms, st.realtime, a.pos_msgs, a.modem_ok, a.modem_bad, a.modem_auth_fail, a.parser.bad_crc, a.handovers);
    return 0;
}

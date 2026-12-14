/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
 * Hardware ID = SHA-512("PRIME1" | CPU | board serial / machine id | one physical MAC), first 32 bytes.
 * A licence matches if it names the ID built from ANY physical MAC, so adding a NIC does not break it. */
#ifndef _WIN32
#define _DEFAULT_SOURCE
#endif
#include "license.h"
#include "third_party/monocypher/monocypher.h"
#include "third_party/monocypher/monocypher-ed25519.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifdef NTN_PUBKEY_FILE
#include NTN_PUBKEY_FILE
#else
#include "license_pubkey.h"
#endif
#ifdef _WIN32
#include <winsock2.h>
#include <windows.h>
#include <iphlpapi.h>
#else
#include <dirent.h>
#include <unistd.h>
#endif
#if defined(__x86_64__) || defined(__i386__)
#include <cpuid.h>
#endif

#define MAX_MACS 16
#define CLOCK_SLACK 86400

static void add_cpu(char *s, size_t cap) {
#if defined(__x86_64__) || defined(__i386__)
    unsigned a, b, c, d; char tmp[64];
    if (__get_cpuid(1, &a, &b, &c, &d)) { snprintf(tmp, sizeof tmp, "cpu:%08x%08x|", a, d); strncat(s, tmp, cap - strlen(s) - 1); }
    for (unsigned leaf = 0x80000002u; leaf <= 0x80000004u; leaf++) {
        unsigned r[4] = {0, 0, 0, 0}; char name[17] = {0};
        if (__get_cpuid(leaf, &r[0], &r[1], &r[2], &r[3])) { memcpy(name, r, 16); strncat(s, name, cap - strlen(s) - 1); }
    }
#else
    (void)s; (void)cap;
#endif
}

#ifndef _WIN32
static int read_line(const char *path, char *out, size_t cap) {
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    size_t n = fread(out, 1, cap - 1, f);
    fclose(f);
    out[n] = 0; out[strcspn(out, "\r\n")] = 0;
    return out[0] != 0;
}
static int board_id(char *out, size_t cap) {
    char v[128]; int found = 0;
    const char *paths[] = {"/sys/firmware/devicetree/base/serial-number", "/etc/machine-id"};   /* Pi/Jetson SoC serial */
    out[0] = 0;
    for (int i = 0; i < 2; i++)
        if (read_line(paths[i], v, sizeof v)) { strncat(out, v, cap - strlen(out) - 2); strcat(out, "|"); found = 1; }
    return found;
}
static int cmp_mac(const void *a, const void *b) { return strcmp((const char *)a, (const char *)b); }
static int macs(char m[MAX_MACS][18]) {
    int n = 0; DIR *d = opendir("/sys/class/net"); struct dirent *e;
    if (!d) return 0;
    while ((e = readdir(d)) && n < MAX_MACS) {
        char p[512], v[64];
        if (e->d_name[0] == '.' || !strcmp(e->d_name, "lo")) continue;
        snprintf(p, sizeof p, "/sys/class/net/%s/device", e->d_name);
        if (access(p, F_OK)) continue;                                   /* skip virtual interfaces */
        snprintf(p, sizeof p, "/sys/class/net/%s/address", e->d_name);
        if (read_line(p, v, sizeof v) && strlen(v) == 17 && strcmp(v, "00:00:00:00:00:00")) { memcpy(m[n], v, 18); n++; }
    }
    closedir(d);
    qsort(m, (size_t)n, 18, cmp_mac);
    return n;
}
#else
static int board_id(char *out, size_t cap) {
    HKEY k; DWORD n = (DWORD)cap - 2, type = 0;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "SOFTWARE\\Microsoft\\Cryptography", 0, KEY_READ | KEY_WOW64_64KEY, &k)) return 0;
    LONG rc = RegQueryValueExA(k, "MachineGuid", NULL, &type, (LPBYTE)out, &n);
    RegCloseKey(k);
    if (rc || type != REG_SZ) return 0;
    out[n < cap - 2 ? n : cap - 2] = 0; strcat(out, "|");
    return 1;
}
static int cmp_mac(const void *a, const void *b) { return strcmp((const char *)a, (const char *)b); }
static int macs(char m[MAX_MACS][18]) {
    ULONG size = 0; int n = 0;
    GetAdaptersAddresses(AF_UNSPEC, 0, NULL, NULL, &size);
    IP_ADAPTER_ADDRESSES *all = malloc(size ? size : 1), *a;
    if (!all || GetAdaptersAddresses(AF_UNSPEC, 0, NULL, all, &size)) { free(all); return 0; }
    for (a = all; a && n < MAX_MACS; a = a->Next) {
        if ((a->IfType != IF_TYPE_ETHERNET_CSMACD && a->IfType != IF_TYPE_IEEE80211) || a->PhysicalAddressLength != 6) continue;
        const BYTE *p = a->PhysicalAddress;
        if (p[0] & 2) continue;                                          /* locally administered: virtual */
        snprintf(m[n++], 18, "%02x:%02x:%02x:%02x:%02x:%02x", p[0], p[1], p[2], p[3], p[4], p[5]);
    }
    free(all);
    qsort(m, (size_t)n, 18, cmp_mac);
    return n;
}
#endif

static void hex(const uint8_t *in, size_t n, char *out) { for (size_t i = 0; i < n; i++) snprintf(out + 2 * i, 3, "%02x", in[i]); }

static int hwid_for(const char *mac, char out[65]) {
    char s[640] = "PRIME1|", board[300]; uint8_t h[64];
    if (!board_id(board, sizeof board)) return NTN_LIC_NO_HWID;
    add_cpu(s, sizeof s); strncat(s, "|", sizeof s - strlen(s) - 1);
    strncat(s, board, sizeof s - strlen(s) - 1); strncat(s, mac, sizeof s - strlen(s) - 1);
    crypto_sha512(h, (const uint8_t *)s, strlen(s));
    hex(h, 32, out);
    return NTN_LIC_OK;
}

int ntn_hwid(char out[65]) {
    char m[MAX_MACS][18]; int n = macs(m);
    return hwid_for(n ? m[0] : "nomac", out);
}

static int hw_matches(const char *want) {
    char m[MAX_MACS][18], id[65]; int n = macs(m);
    if (!strcmp(want, "*")) return 1;                                     /* only the vendor can sign this */
    for (int i = 0; i < n; i++) if (!hwid_for(m[i], id) && !strcmp(id, want)) return 1;
    return !n && !hwid_for("nomac", id) && !strcmp(id, want);
}

static int field(const char *text, const char *end, const char *key, char *out, size_t cap) {
    size_t kl = strlen(key);
    for (const char *p = text; p && p < end; p = strchr(p, '\n'), p = p ? p + 1 : NULL) {
        if (strncmp(p, key, kl) || p[kl] != '=') continue;
        size_t n = strcspn(p + kl + 1, "\r\n");
        if (!n || n >= cap) return 0;
        memcpy(out, p + kl + 1, n); out[n] = 0;
        return 1;
    }
    return 0;
}

int ntn_license_verify_text(const char *text, int64_t now, ntn_license_t *out) {
    static const uint8_t zero[32] = {0};
    if (!crypto_verify32(NTN_LICENSE_PUBKEY, zero)) return NTN_LIC_NO_KEY;
    if (strncmp(text, "PRIME-LIC-1\n", 12)) return NTN_LIC_FORMAT;
    const char *sl = strstr(text, "\nsig=");
    if (!sl) return NTN_LIC_FORMAT;
    sl++;
    uint8_t sig[64];
    for (int i = 0; i < 64; i++) {
        unsigned v;
        if (strspn(sl + 4 + 2 * i, "0123456789abcdef") < 2 || sscanf(sl + 4 + 2 * i, "%2x", &v) != 1) return NTN_LIC_FORMAT;
        sig[i] = (uint8_t)v;
    }
    if (crypto_ed25519_check(sig, NTN_LICENSE_PUBKEY, (const uint8_t *)text, (size_t)(sl - text))) return NTN_LIC_SIGNATURE;
    char hw[80], iss[32], exp[32], feat[96];
    ntn_license_t l; memset(&l, 0, sizeof l);
    if (!field(text, sl, "customer", l.customer, sizeof l.customer) || !field(text, sl, "hwid", hw, sizeof hw)
        || !field(text, sl, "issued", iss, sizeof iss) || !field(text, sl, "expires", exp, sizeof exp)
        || !field(text, sl, "features", feat, sizeof feat)) return NTN_LIC_FORMAT;
    l.issued = strtoll(iss, NULL, 10); l.expires = strtoll(exp, NULL, 10);
    if (strstr(feat, "handover")) l.features |= NTN_FEAT_HANDOVER;
    if (strstr(feat, "doppler")) l.features |= NTN_FEAT_DOPPLER;
    if (!hw_matches(hw)) return NTN_LIC_HARDWARE;
    if (now > l.expires) return NTN_LIC_EXPIRED;
    if (now < l.issued - CLOCK_SLACK) return NTN_LIC_CLOCK;
    if (out) *out = l;
    return NTN_LIC_OK;
}

/* state file: "<latest time seen> <keyed hash>"; editing it is detected, deleting it resets the memory. */
static void stamp(int64_t t, const char *id, char out[65]) {
    uint8_t h[32]; char msg[32];
    int n = snprintf(msg, sizeof msg, "%lld", (long long)t);
    crypto_blake2b_keyed(h, 32, (const uint8_t *)id, 64, (const uint8_t *)msg, (size_t)n);
    hex(h, 32, out);
}

int ntn_license_check(const char *path, const char *state_path, ntn_license_t *out) {
    char text[4096];
    if (!path) path = getenv("NTN_LICENSE");
    if (!path) path = "ntn.lic";
    FILE *f = fopen(path, "rb");
    if (!f) return NTN_LIC_NOT_FOUND;
    size_t n = fread(text, 1, sizeof text - 1, f);
    fclose(f); text[n] = 0;
    int64_t now = (int64_t)time(NULL);
    int rc = ntn_license_verify_text(text, now, out);
    if (rc || !state_path) return rc;
    char id[65] = {0}, mac[65], want[65]; long long seen = 0;
    if (ntn_hwid(id)) return NTN_LIC_NO_HWID;
    f = fopen(state_path, "rb");
    if (f) {
        int got = fscanf(f, "%lld %64s", &seen, mac);
        fclose(f);
        stamp(seen, id, want);
        if (got != 2 || strcmp(mac, want) || now < seen - CLOCK_SLACK) return NTN_LIC_CLOCK;
    }
    if (now > seen) {
        f = fopen(state_path, "wb");
        if (f) { stamp(now, id, want); fprintf(f, "%lld %s\n", (long long)now, want); fclose(f); }
    }
    return NTN_LIC_OK;
}

const char *ntn_license_strerror(int c) {
    static const char *s[] = {"ok", "licence file not found", "bad licence format", "bad signature",
        "licence is for different hardware", "licence expired", "system clock rolled back or state file edited",
        "library built without a vendor public key", "cannot determine hardware id"};
    return (c <= 0 && c >= -8) ? s[-c] : "unknown error";
}

/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
 * Offline licence check: Ed25519-signed text file bound to a hardware ID, with expiry and clock-rollback detection. */
#ifndef NTN_LICENSE_H
#define NTN_LICENSE_H
#include <stdint.h>

enum { NTN_LIC_OK = 0, NTN_LIC_NOT_FOUND = -1, NTN_LIC_FORMAT = -2, NTN_LIC_SIGNATURE = -3, NTN_LIC_HARDWARE = -4,
       NTN_LIC_EXPIRED = -5, NTN_LIC_CLOCK = -6, NTN_LIC_NO_KEY = -7, NTN_LIC_NO_HWID = -8 };
#define NTN_FEAT_HANDOVER 1u
#define NTN_FEAT_DOPPLER  2u

typedef struct { char customer[64]; int64_t issued, expires; uint32_t features; } ntn_license_t;

/* path NULL => $NTN_LICENSE or "ntn.lic". state_path NULL => no rollback memory. */
int         ntn_license_check(const char *path, const char *state_path, ntn_license_t *out);
int         ntn_license_verify_text(const char *text, int64_t now, ntn_license_t *out);  /* signature, hardware, dates */
int         ntn_hwid(char out[65]);                                                    /* primary ID of this machine */
const char *ntn_license_strerror(int code);
#endif

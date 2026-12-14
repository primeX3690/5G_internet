/* PRIME NTN SDK - public C API. Copyright (c) 2026 Raghavendra Pratap Singh. Licensed software; see your agreement.
 * This header is the only file a customer needs next to libntn_sdk.so / ntn_sdk.dll.
 * A handle is not thread-safe: use one per thread or lock around calls. Times are seconds, monotonic for feeds. */
#ifndef NTN_SDK_H
#define NTN_SDK_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#if defined(_WIN32)
#  ifdef NTN_SDK_BUILD
#    define NTN_API __declspec(dllexport)
#  else
#    define NTN_API __declspec(dllimport)
#  endif
#else
#  define NTN_API __attribute__((visibility("default")))
#endif

#define NTN_SDK_ABI 1
#define NTN_SDK_EARG (-100)
#define NTN_SDK_EFEATURE (-101)
typedef struct ntn_sdk ntn_sdk_t;
typedef struct {
    int32_t state;          /* 0 wait, 1 ok, 2 predicting, 3 lost */
    int32_t serving, handover, target, mode, source, online_cells, doppler_valid;
    double  serving_sinr_db, doppler_hz, ta_s;
} ntn_sdk_out_t;

NTN_API int32_t     ntn_sdk_abi(void);
NTN_API int         ntn_sdk_hwid(char out[65]);
NTN_API const char *ntn_sdk_strerror(int code);
NTN_API int         ntn_sdk_open(const char *license_path, const char *state_path, int32_t n_cells, double fc_hz,
                                 ntn_sdk_t **handle);
NTN_API int         ntn_sdk_feed_position(ntn_sdk_t *h, double t, double lat_deg, double lon_deg, double alt_m,
                                          double v_north, double v_east, double v_down);
NTN_API int         ntn_sdk_feed_cell(ntn_sdk_t *h, double t, int32_t cell, double rsrp_dbm, double sinr_db);
NTN_API int         ntn_sdk_set_orbit(ntn_sdk_t *h, int32_t cell, double alt_m, double inc_deg, double raan_deg,
                                      double phase_deg);
NTN_API int         ntn_sdk_step(ntn_sdk_t *h, double t, double t_unix, ntn_sdk_out_t *out);
NTN_API void        ntn_sdk_close(ntn_sdk_t *h);
#ifdef __cplusplus
}
#endif
#endif

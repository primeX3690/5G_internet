/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
 * DSP kernel of scripts/rf_channel_emulator.py: cubic fractional delay + phase-continuous frequency shift + gain.
 * work[] = history followed by the current input block (complex float, interleaved), top = last valid index.
 * delay (samples), freq (rad/sample) and gain are linearly ramped across the block. Returns the final phase. */
#include <math.h>
#include <stdint.h>

double ntn_chan_block(const float *work, int64_t top, int64_t hist, int32_t n, double d0, double d1,
                      double w0, double w1, double phase, float g0, float g1, float *out)
{
    double dd = (d1 - d0) / n, dw = (w1 - w0) / n;
    float dg = (g1 - g0) / (float)n;
    double first = phase + w0;
    double pr = cos(first), pi = sin(first);            /* oscillator, rebuilt every block so error cannot grow */
    double sr = cos(w0 + dw), si = sin(w0 + dw);        /* per-sample rotation */
    double ar = cos(dw), ai = sin(dw);                  /* rotation of the rotation (linear frequency ramp) */
    for (int32_t i = 0; i < n; i++) {
        double pos = (double)(hist + i) - (d0 + dd * i);
        int64_t k = (int64_t)pos;                       /* pos > 1 is guaranteed by the caller */
        float u = (float)(pos - (double)k);
        int64_t k1 = k + 1 > top ? top : k + 1, k2 = k + 2 > top ? top : k + 2;
        float c0 = -u * (u - 1) * (u - 2) / 6, c1 = (u + 1) * (u - 1) * (u - 2) / 2;
        float c2 = -(u + 1) * u * (u - 2) / 2, c3 = (u + 1) * u * (u - 1) / 6;
        float yr = c0 * work[2 * (k - 1)] + c1 * work[2 * k] + c2 * work[2 * k1] + c3 * work[2 * k2];
        float yi = c0 * work[2 * (k - 1) + 1] + c1 * work[2 * k + 1] + c2 * work[2 * k1 + 1] + c3 * work[2 * k2 + 1];
        float g = g0 + dg * (float)i;
        out[2 * i] = g * (float)(yr * pr - yi * pi);
        out[2 * i + 1] = g * (float)(yr * pi + yi * pr);
        double t = pr * sr - pi * si; pi = pr * si + pi * sr; pr = t;
        t = sr * ar - si * ai; si = sr * ai + si * ar; sr = t;
    }
    double end = phase + w0 * n + dw * ((double)n * (n - 1) / 2.0);
    return fmod(end, 6.283185307179586476925);
}

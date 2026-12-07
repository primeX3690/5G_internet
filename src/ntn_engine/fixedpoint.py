# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Bit-exact Python reference of the integer-only (Q12, int16 weights, int32 accumulators) inference used in C and Rust.

Format: weights/activations/biases Q12 (value = int/4096). Layer: acc = sum((w*a) >> 4) [Q20]; out = ((acc + 128) >> 8) + b [Q12].
tanh / sigmoid: 257-entry LUT with linear interpolation, saturating outside [-4,4] / [-8,8]. Logits compared as ints.
"""
from __future__ import annotations
import numpy as np

Q = 4096
TANH_N, SIG_N = 257, 257


def tanh_lut():
    x = np.linspace(-4.0, 4.0, TANH_N)
    return np.rint(np.tanh(x) * Q).astype(np.int16)


def sig_lut():
    x = np.linspace(-8.0, 8.0, SIG_N)
    return np.rint(1.0 / (1.0 + np.exp(-x)) * Q).astype(np.int16)


TANH, SIG = tanh_lut(), sig_lut()


def quant(x) -> np.ndarray:
    return np.clip(np.floor(np.asarray(x, dtype=np.float64) * Q + 0.5), -32768, 32767).astype(np.int16)


def quant_f32(x) -> np.ndarray:
    """Quantise from float32 arithmetic exactly like the C/Rust code (floorf(x*4096+0.5f))."""
    x = np.asarray(x, dtype=np.float32)
    return np.clip(np.floor(x * np.float32(4096.0) + np.float32(0.5)), -32768, 32767).astype(np.int16)


def lut_eval(table, x_q12: int, lim_q12: int) -> int:
    """Interpolating LUT over [-lim, lim] (Q12) with 256 intervals."""
    if x_q12 >= lim_q12:
        return int(table[-1])
    if x_q12 <= -lim_q12:
        return int(table[0])
    pos = x_q12 + lim_q12                       # 0 .. 2*lim
    step_shift = int(np.log2(2 * lim_q12 // 256))    # 2*lim/256 = 128 (lim=4) or 256 (lim=8) -> shift 7 / 8
    idx, frac = pos >> step_shift, pos & ((1 << step_shift) - 1)
    a, b = int(table[idx]), int(table[idx + 1])
    return a + (((b - a) * frac) >> step_shift)


def tanh_fx(x: int) -> int:
    return lut_eval(TANH, x, 4 * Q)


def sig_fx(x: int) -> int:
    return lut_eval(SIG, x, 8 * Q)


def dense(a, W, b, act):
    """a: list[int] Q12, W: (in,out) int16, b: (out,) int16. act: 'tanh' | None."""
    out = []
    for j in range(W.shape[1]):
        acc = 0
        for i in range(W.shape[0]):
            acc += (int(W[i, j]) * int(a[i])) >> 4
        z = ((acc + 128) >> 8) + int(b[j])
        z = max(-32768, min(32767, z))
        out.append(tanh_fx(z) if act == "tanh" else z)
    return out


class FxModel:
    def __init__(self, npz_policy, npz_risk):
        z, r = np.load(npz_policy), np.load(npz_risk)
        q = lambda k: quant(z[k])
        self.sc = [(q("sc_W0"), q("sc_b0")), (q("sc_W1"), q("sc_b1")), (q("sc_W2"), q("sc_b2"))]
        self.hd = [(q("hd_W0"), q("hd_b0")), (q("hd_W1"), q("hd_b1"))]
        self.risk = [(quant(r["W1"]), quant(r["b1"])), (quant(r["W2"]), quant(r["b2"]))]
        self.mu, self.sd = r["mu"].astype(np.float32), r["sd"].astype(np.float32)

    def set_logits(self, rows, pool):
        """rows (N,15) float32, pool (25,) float32 -> list of N+1 int logits (Q12)."""
        rq = quant_f32(rows); pq = quant_f32(pool)
        out = []
        for d in range(rq.shape[0]):
            h = dense(list(rq[d]), *self.sc[0], "tanh"); h = dense(h, *self.sc[1], "tanh")
            out.append(dense(h, *self.sc[2], None)[0])
        hin = list(pq[:10]) + list(pq[20:25])
        h = dense(hin, *self.hd[0], "tanh"); out.append(dense(h, *self.hd[1], None)[0])
        return out

    def set_act(self, rows, pool) -> int:
        lg = self.set_logits(rows, pool)
        return int(np.argmax(lg))                   # first max wins (same tie rule as C/Rust)

    def risk_q12(self, feats) -> int:
        x = (np.asarray(feats, dtype=np.float32) - self.mu) / self.sd
        h = dense(list(quant_f32(x)), *self.risk[0], "tanh")
        return sig_fx(dense(h, *self.risk[1], None)[0])

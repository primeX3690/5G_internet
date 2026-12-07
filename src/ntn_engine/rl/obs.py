# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Permutation-invariant (set) observation for a variable number of drones. Keep in sync with c_core/ntn_core.c.

rows[d] (ROW=15):  [sinr_raw_n, sinr_filt_n, soc, health, online, is_serving, is_prev, drain_n, tte, hslope]   (10 own features)
                   + [serving sinr_filt_n, serving soc, serving health]  (3 context)  + [wind/15, since_ho/20]  (2 globals)
pool (25):         [mean(own10), max(own10), ctx3, glob2]   -> value-function input; hard-HO head uses [mean(own10), ctx3, glob2]
"""
import numpy as np

OWN, ROW, POOL = 10, 15, 25
SINR_LO, SINR_HI = -30.0, 40.0


def n_actions(n: int) -> int:
    return n + 1   # 0..n-1: prepared (conditional) HO to drone i (== serving: stay); n: hard HO to best filtered-SINR drone


def _norm(s):
    return (np.clip(s, SINR_LO, SINR_HI) - SINR_LO) / (SINR_HI - SINR_LO)


def build_obs(sinr_raw, feats, online, serving, ctx):
    """Returns (rows[N,ROW], pool[POOL]) float32. ctx: dict(sf, prev, since)."""
    n = len(sinr_raw)
    sf = ctx["sf"] if ctx and ctx.get("sf") is not None else sinr_raw
    prev, since = (ctx["prev"], ctx["since"]) if ctx else (-1, 1e9)
    own = np.zeros((n, OWN), dtype=np.float32)
    for d in range(n):
        on = 1.0 if online[d] else 0.0; f = feats[d]
        own[d] = [_norm(sinr_raw[d]) * on, _norm(sf[d]) * on, f[0] * on, f[2] * on, on, 1.0 if d == serving else 0.0,
                  1.0 if (d == prev and since < 10.0) else 0.0, min(f[1] / 0.2, 2.0) * on, f[5] * on, float(np.clip(f[3], -1, 1)) * on]
    ctx3 = np.zeros(3, dtype=np.float32)
    if 0 <= serving < n:
        ctx3[:] = [own[serving, 1], own[serving, 2], own[serving, 3]]
    glob = np.array([float(np.mean(feats[:, 4])) / 15.0, min(since, 20.0) / 20.0], dtype=np.float32)
    rows = np.concatenate([own, np.tile(ctx3, (n, 1)), np.tile(glob, (n, 1))], axis=1)
    pool = np.concatenate([own.mean(0), own.max(0), ctx3, glob]).astype(np.float32)
    return rows, pool


def hard_in(pool: np.ndarray) -> np.ndarray:
    pool = np.atleast_2d(pool)
    return np.concatenate([pool[:, :OWN], pool[:, 2 * OWN:]], axis=1)

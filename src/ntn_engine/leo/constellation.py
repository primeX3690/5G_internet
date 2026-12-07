# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""LEO constellation (Walker-delta) with satellite-handover policies and Doppler/TA continuity metrics.

Policies (single UE, S-band 2 GHz, 15 kHz SCS reference):
  max_elev       greedy: switch when a satellite is `hyst_deg` higher than the serving one (many handovers)
  longest_visible  switch only when forced (serving drops below the mask); pick the candidate with the longest remaining visibility
  balanced       like longest_visible, but among candidates within 10% of the best visibility pick the smallest TA discontinuity
Metrics: handovers/hour, mean serving elevation, connected fraction, max |Doppler| and Doppler rate, TA/Doppler step at handover,
and the cell K_offset needed for the mask elevation (Rel-17, 15 kHz slots).
"""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from ..constants import C, MU, RE, OMEGA_E
from ..geometry import _rx, _rz, lla_to_ecef
from ..rel17 import cell_k_offset

FC_HZ = 2.0e9


class WalkerConstellation:
    """Walker-delta T/P/F at altitude/inclination; vectorised ECEF position+velocity for all satellites."""

    def __init__(self, T=720, P=24, F=1, alt_m=600e3, inc_deg=53.0):
        assert T % P == 0
        self.T, self.P, self.S = T, P, T // P
        self.a = RE + alt_m; self.n = float(np.sqrt(MU / self.a**3)); self.alt = alt_m
        plane = np.repeat(np.arange(P), self.S); slot = np.tile(np.arange(self.S), P)
        self.phase = np.radians(360.0 * slot / self.S + 360.0 * F * plane / T)
        qs = [_rz(np.radians(360.0 * p / P)) @ _rx(np.radians(inc_deg)) for p in range(P)]
        self.q = np.array(qs)[plane]                       # (T,3,3)

    def pos_vel(self, t: float):
        u = self.phase + self.n * t
        ro = np.stack([self.a * np.cos(u), self.a * np.sin(u), np.zeros_like(u)], 1)
        vo = np.stack([-self.a * self.n * np.sin(u), self.a * self.n * np.cos(u), np.zeros_like(u)], 1)
        re, ve = np.einsum("tij,tj->ti", self.q, ro), np.einsum("tij,tj->ti", self.q, vo)
        c, s = np.cos(-OMEGA_E * t), np.sin(-OMEGA_E * t)
        rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        r, v = re @ rot.T, ve @ rot.T
        v = v - np.stack([-OMEGA_E * r[:, 1], OMEGA_E * r[:, 0], np.zeros(len(r))], 1)
        return r, v


def geometry(ue, r, v):
    d = r - ue; rng = np.linalg.norm(d, axis=1); up = ue / np.linalg.norm(ue)
    el = np.degrees(np.arcsin((d @ up) / rng))
    rr = np.einsum("ti,ti->t", d / rng[:, None], v)
    return el, rng, -FC_HZ * rr / C


def remaining_visibility(con, ue, t, idx, mask, horizon=900.0, step=10.0):
    """Seconds until each candidate satellite drops below the mask (capped at horizon)."""
    rem = np.full(len(idx), horizon); alive = np.ones(len(idx), bool)
    for k in np.arange(step, horizon + step, step):
        r, _ = con.pos_vel(t + k); el, _, _ = geometry(ue, r[idx], np.zeros((len(idx), 3)))
        newly = alive & (el < mask); rem[newly] = k - step / 2; alive &= ~newly
        if not alive.any():
            break
    return rem


@dataclass
class LeoResult:
    policy: str
    handovers_per_hour: float
    mean_el_deg: float
    connected_frac: float
    max_doppler_khz: float
    max_doppler_rate_hz_s: float
    mean_ta_step_us: float
    max_ta_step_us: float
    mean_dopp_step_khz: float
    k_offset_slots: int
    mean_interval_s: float


def run(con: WalkerConstellation, policy: str, lat=13.0, lon=77.6, minutes=60, dt=5.0, mask=25.0, hyst=5.0, t0=0.0) -> LeoResult:
    ue = lla_to_ecef(lat, lon, 0.0); serving = -1; hos, els, ta_steps, d_steps = [], [], [], []
    connected = 0; steps = int(minutes * 60 / dt); max_d = 0.0; prev_dopp = None; max_rate = 0.0; last_t = None; intervals = []
    for k in range(steps):
        t = t0 + k * dt
        r, v = con.pos_vel(t); el, rng, dopp = geometry(ue, r, v)
        vis = np.nonzero(el >= mask)[0]
        forced = serving < 0 or el[serving] < mask
        new = serving
        if len(vis):
            if policy == "max_elev":
                best = vis[np.argmax(el[vis])]
                if forced or el[best] > el[serving] + hyst:
                    new = int(best)
            elif forced:
                rem = remaining_visibility(con, ue, t, vis, mask)
                if policy == "longest_visible":
                    new = int(vis[np.argmax(rem)])
                else:  # balanced: smallest TA step among near-best visibility
                    ok = vis[rem >= 0.9 * rem.max()]
                    ref = rng[serving] if serving >= 0 and el[serving] >= mask - 5 else None
                    new = int(ok[np.argmin(np.abs(rng[ok] - ref))]) if ref is not None else int(ok[np.argmax(el[ok])])
        elif forced:
            new = -1
        if new != serving:
            if serving >= 0 and new >= 0:
                ta_steps.append(abs(2 * (rng[new] - rng[serving]) / C) * 1e6); d_steps.append(abs(dopp[new] - dopp[serving]) / 1e3)
            if last_t is not None and new >= 0:
                intervals.append(t - last_t)
            if new >= 0:
                hos.append(t); last_t = t
            serving = new
        if serving >= 0:
            connected += 1; els.append(el[serving]); max_d = max(max_d, abs(dopp[serving]))
            if prev_dopp is not None:
                max_rate = max(max_rate, abs(dopp[serving] - prev_dopp) / dt)
            prev_dopp = dopp[serving]
        else:
            prev_dopp = None
    n_ho = max(len(hos) - 1, 0)       # first attach is not a handover
    return LeoResult(policy, n_ho * 3600.0 / (minutes * 60), float(np.mean(els)) if els else float("nan"), connected / steps,
                     max_d / 1e3, max_rate, float(np.mean(ta_steps)) if ta_steps else 0.0, float(np.max(ta_steps)) if ta_steps else 0.0,
                     float(np.mean(d_steps)) if d_steps else 0.0, cell_k_offset(con.alt, mask),
                     float(np.mean(intervals)) if intervals else float("nan"))

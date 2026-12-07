# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Rel-17 NTN timing audit helpers: SIB19 TA-Info / ephemeris quantisation, UE-side TA computation and validity analysis.

Sourced (3GPP TS 38.331 NTN-Config / TA-Info, retrieved Dec 2026 via itecspec.com and 3GPP CR drafts):
  ta-Common            0..66485757         granularity 4.072e-3 us
  ta-CommonDrift       -257303..257303     granularity 0.2e-3 us/s
  ta-CommonDriftVariant 0..28949           granularity 0.2e-4 us/s^2
  cellSpecificKoffset  1..1023 (slots of 15 kHz SCS);   kmac 1..512
  T_TA = (N_TA + N_TA,offset + N_TA,adj^common + N_TA,adj^UE) * Tc,   Tc = 1/(480e3*4096) ~ 0.509 ns
  N_TA,adj^UE   : computed by the UE from GNSS position + satellite ephemeris (service link)
  N_TA,adj^common: from ta-Common/Drift/Variant at epoch time (feeder link / reference-point delay)
Recalled, NOT verified in this session (flagged TODO(verify) vs TS 38.331 EphemerisInfo / TS 38.213 4.2):
  ephemeris state vector granularity: position 1.3 m (+-33554432 steps), velocity 0.06 m/s (+-131072 steps)
  the 1/2 factor on the drift-variation term (second-order Taylor); we use 0.5*variant*dt^2.
"""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from .constants import C, MU, OMEGA_E

TC = 1.0 / (480e3 * 4096)                    # 0.5086 ns
TA_COMMON_STEP = 4.072e-9                    # s
DRIFT_STEP = 0.2e-3 * 1e-6                   # s/s   (0.2e-3 us/s)
VAR_STEP = 0.2e-4 * 1e-6                     # s/s^2 (0.2e-4 us/s^2)
RANGES = dict(common=(0, 66485757), drift=(-257303, 257303), var=(0, 28949))
POS_STEP, VEL_STEP = 1.3, 0.06               # TODO(verify)
POS_RANGE, VEL_RANGE = (-33554432, 33554431), (-131072, 131071)
HALF_ON_VARIANT = True                       # TODO(verify)


@dataclass(frozen=True)
class TaInfo:
    ta_common: int
    ta_common_drift: int
    ta_common_drift_variant: int


def _q(x, step, lo, hi):
    n = int(np.rint(x / step))
    if not lo <= n <= hi:
        raise ValueError(f"value {x} out of SIB19 range [{lo * step}, {hi * step}]")
    return n


def encode_ta_info(common_s: float, drift_s_per_s: float = 0.0, variant_s_per_s2: float = 0.0) -> TaInfo:
    return TaInfo(_q(common_s, TA_COMMON_STEP, *RANGES["common"]), _q(drift_s_per_s, DRIFT_STEP, *RANGES["drift"]),
                  _q(variant_s_per_s2, VAR_STEP, *RANGES["var"]))


def ta_common_at(info: TaInfo, t_s: float, t_epoch_s: float) -> float:
    dt = t_s - t_epoch_s
    k = 0.5 if HALF_ON_VARIANT else 1.0
    return info.ta_common * TA_COMMON_STEP + info.ta_common_drift * DRIFT_STEP * dt + k * info.ta_common_drift_variant * VAR_STEP * dt * dt


def fit_ta_info(times_s, common_ta_s, t_epoch_s: float) -> TaInfo:
    """Least-squares quadratic fit of the true common-TA trajectory over the validity window -> quantised SIB19 fields.
    (Variant is unsigned in the spec: concave-up trajectories only; otherwise it is clipped to 0.)"""
    dt = np.asarray(times_s) - t_epoch_s
    k = 0.5 if HALF_ON_VARIANT else 1.0
    A = np.stack([np.ones_like(dt), dt, k * dt**2], axis=1)
    c0, c1, c2 = np.linalg.lstsq(A, np.asarray(common_ta_s), rcond=None)[0]
    return encode_ta_info(max(c0, 0.0), c1, max(c2, 0.0))


def quantize_ephemeris(pos_m, vel_mps):
    """Round a state vector to the (recalled) SIB19 granularity; returns the values the UE would actually use."""
    p = np.clip(np.rint(np.asarray(pos_m) / POS_STEP), *POS_RANGE) * POS_STEP
    v = np.clip(np.rint(np.asarray(vel_mps) / VEL_STEP), *VEL_RANGE) * VEL_STEP
    return p, v


def propagate_linear(pos, vel, dt):
    return np.asarray(pos) + np.asarray(vel) * dt


def propagate_two_body(pos, vel, dt, step=1.0):
    """Inverse-square two-body RK4 propagation (what a better UE implementation would do between ephemeris updates).
    State is ECEF (Coriolis and centrifugal terms included)."""
    r, v = np.asarray(pos, float).copy(), np.asarray(vel, float).copy()
    w = np.array([0.0, 0.0, OMEGA_E])      # rotating (ECEF) frame: gravity + Coriolis + centrifugal
    f = lambda r_, v_: (v_, -MU * r_ / np.linalg.norm(r_) ** 3 - 2 * np.cross(w, v_) - np.cross(w, np.cross(w, r_)))
    n = max(1, int(np.ceil(abs(dt) / step))); h = dt / n
    for _ in range(n):
        k1 = f(r, v); k2 = f(r + 0.5 * h * k1[0], v + 0.5 * h * k1[1])
        k3 = f(r + 0.5 * h * k2[0], v + 0.5 * h * k2[1]); k4 = f(r + h * k3[0], v + h * k3[1])
        r = r + h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]); v = v + h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
    return r


def ue_specific_ta_s(ue_pos, sat_pos) -> float:
    return 2.0 * float(np.linalg.norm(np.asarray(sat_pos) - np.asarray(ue_pos))) / C


def ta_error_vs_age(sat, ue_pos, t_epoch_s, ages_s, gnss_err_m=0.0, propagator="linear", quantize=True):
    """UE-specific TA error (seconds) as the ephemeris ages: guides ntn-UlSyncValidityDuration."""
    p0, v0 = sat.pos_vel(t_epoch_s)
    if quantize:
        p0, v0 = quantize_ephemeris(p0, v0)
    ue_est = np.asarray(ue_pos) + np.array([gnss_err_m, 0.0, 0.0])
    out = []
    for a in ages_s:
        est = propagate_linear(p0, v0, a) if propagator == "linear" else propagate_two_body(p0, v0, a)
        true = sat.pos_vel(t_epoch_s + a)[0]
        out.append(ue_specific_ta_s(ue_est, est) - ue_specific_ta_s(ue_pos, true))
    return np.array(out)


def max_validity_s(sat, ue_pos, t_epoch_s, max_ta_err_s, propagator="linear", horizon_s=120.0):
    ages = np.arange(0.5, horizon_s, 0.5)
    err = np.abs(ta_error_vs_age(sat, ue_pos, t_epoch_s, ages, propagator=propagator))
    bad = np.nonzero(err > max_ta_err_s)[0]
    return float(horizon_s if len(bad) == 0 else ages[bad[0]])


def slant_range_m(alt_m: float, elev_deg: float, re=6_371_000.0) -> float:
    e = np.radians(elev_deg)
    return float(np.sqrt((re + alt_m) ** 2 - (re * np.cos(e)) ** 2) - re * np.sin(e))


def cell_k_offset(alt_m: float, min_elev_deg: float) -> int:
    """Smallest cell-specific K_offset (15 kHz slots) covering the service-link RTT at the minimum elevation."""
    return int(np.ceil(2 * slant_range_m(alt_m, min_elev_deg) / C / 1e-3 - 1e-12))


def k_mac_slots(rtt_ref_to_gnb_s: float) -> int:
    """Kmac (1..512 slots @15 kHz): RTT between UL time-sync reference point and the gNB (0 => not configured).
    TODO(verify) semantics against TS 38.213 for regenerative vs transparent payloads."""
    return 0 if rtt_ref_to_gnb_s <= 0 else int(np.ceil(rtt_ref_to_gnb_s / 1e-3 - 1e-12))

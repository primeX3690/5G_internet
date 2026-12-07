# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Doppler / delay / timing-advance engine for NTN (Rel-17 style pre-compensation).

NOTE: Timing relations follow the *structure* of 3GPP Rel-17 (UE-specific TA + common TA,
K_offset). Exact formulas must be verified against TS 38.211/38.213/38.331 before
claiming conformance.
"""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from .constants import C


def range_rate(ue_pos, ue_vel, p_pos, p_vel) -> tuple[float, float]:
    d = np.asarray(p_pos) - np.asarray(ue_pos)
    r = float(np.linalg.norm(d))
    return float((d / r) @ (np.asarray(p_vel) - np.asarray(ue_vel))), r


def doppler_hz(fc_hz: float, rr_mps: float) -> float:
    """Positive when platform approaches (range-rate < 0)."""
    return -fc_hz * rr_mps / C


@dataclass(frozen=True)
class CompensationResult:
    doppler_ue_hz: float        # raw Doppler seen at the UE
    doppler_ref_hz: float       # Doppler at the cell reference point (pre-compensated by gNB, implementation-specific)
    residual_doppler_hz: float  # what the UE still has to track after DL pre-compensation
    delay_ue_s: float           # one-way service-link delay to the UE
    delay_ref_s: float
    ta_ue_specific_s: float     # N_TA,adj^UE: 2 * d_ue / c (UE computes from GNSS + ephemeris)
    ta_common_s: float          # N_TA,adj^common: 2 * (satellite <-> UL time-sync reference point) / c, broadcast in SIB19
    ta_drift_s_per_s: float     # common TA drift rate (ta-CommonDrift)
    differential_delay_s: float # one-way delay difference UE vs cell reference point


def compute_compensation(fc_hz, ue_pos, p_pos, p_vel, ref_pos, feeder_delay_s=0.0,
                         p_next=None, dt=1.0, gw_pos=None) -> CompensationResult:
    """Rel-17 structure (audited): UE-specific TA = service link (UE<->satellite); common TA = satellite <-> UL time-sync
    reference point (feeder link for a transparent payload). The beam/cell reference point is NOT part of the TA; it only
    sets the differential delay and the DL Doppler pre-compensation point.
    If gw_pos (UL time-sync reference point, ECEF) is given the feeder delay and its drift come from geometry."""
    zero = np.zeros(3)
    rr_u, d_u = range_rate(ue_pos, zero, p_pos, p_vel)
    rr_r, d_r = range_rate(ref_pos, zero, p_pos, p_vel)
    drift = 0.0
    if gw_pos is not None:
        d_f = float(np.linalg.norm(np.asarray(p_pos) - np.asarray(gw_pos)))
        feeder_delay_s = d_f / C
        if p_next is not None:
            drift = 2.0 * (float(np.linalg.norm(np.asarray(p_next[0]) - np.asarray(gw_pos))) - d_f) / C / dt
    du, dr = doppler_hz(fc_hz, rr_u), doppler_hz(fc_hz, rr_r)
    return CompensationResult(du, dr, du - dr, d_u / C, d_r / C, 2 * d_u / C, 2 * feeder_delay_s, drift, (d_u - d_r) / C)


def k_offset_slots(max_ue_specific_ta_s: float) -> int:
    """Cell-specific K_offset in slots of **15 kHz SCS (= 1 ms)**, independent of the cell SCS (TS 38.331 cellSpecificKoffset).
    Bound: cover the largest UE-specific (service-link) RTT in the cell. Cross-check: LEO 600 km @10 deg -> 13 ms
    (published test configurations use values around 14 slots for LEO - recalled, unverified)."""
    return int(np.ceil(max_ue_specific_ta_s / 1e-3 - 1e-12))


def residual_within_tolerance(residual_hz: float, scs_hz: float, frac=0.1) -> bool:
    """Receiver can usually tolerate a CFO of ~10% of subcarrier spacing without ICI penalty."""
    return abs(residual_hz) <= frac * scs_hz


class DopplerTracker:
    """Alpha-beta filter on measured residual CFO: tracks bias + drift (oscillator, ephemeris error)."""

    def __init__(self, alpha=0.4, beta=0.05):
        self.alpha, self.beta = alpha, beta
        self.f = 0.0
        self.fdot = 0.0
        self._t = None

    def update(self, t: float, measured_hz: float) -> float:
        if self._t is None:
            self.f, self._t = measured_hz, t
            return self.f
        dt = t - self._t
        pred = self.f + self.fdot * dt
        r = measured_hz - pred
        self.f = pred + self.alpha * r
        self.fdot += self.beta * r / max(dt, 1e-9)
        self._t = t
        return self.f

    def predict(self, t: float) -> float:
        return self.f + self.fdot * (t - (self._t if self._t is not None else t))

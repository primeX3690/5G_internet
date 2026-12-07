# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Orbit / platform geometry in ECEF. Spherical Earth (documented simplification)."""
from __future__ import annotations
import numpy as np
from .constants import MU, RE, OMEGA_E


def _rz(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rx(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def lla_to_ecef(lat_deg: float, lon_deg: float, alt_m: float = 0.0) -> np.ndarray:
    lat, lon, r = np.radians(lat_deg), np.radians(lon_deg), RE + alt_m
    return np.array([r * np.cos(lat) * np.cos(lon), r * np.cos(lat) * np.sin(lon), r * np.sin(lat)])


def ecef_to_lla(p: np.ndarray) -> tuple[float, float, float]:
    r = float(np.linalg.norm(p))
    return float(np.degrees(np.arcsin(p[2] / r))), float(np.degrees(np.arctan2(p[1], p[0]))), r - RE


def enu_matrix(lat_deg: float, lon_deg: float) -> np.ndarray:
    la, lo = np.radians(lat_deg), np.radians(lon_deg)
    e = [-np.sin(lo), np.cos(lo), 0.0]
    n = [-np.sin(la) * np.cos(lo), -np.sin(la) * np.sin(lo), np.cos(la)]
    u = [np.cos(la) * np.cos(lo), np.cos(la) * np.sin(lo), np.sin(la)]
    return np.array([e, n, u])


def look_angles(ue_ecef: np.ndarray, p_ecef: np.ndarray) -> tuple[float, float, float]:
    """Return (slant_range_m, elevation_deg, azimuth_deg) of platform seen from UE."""
    lat, lon, _ = ecef_to_lla(ue_ecef)
    d = enu_matrix(lat, lon) @ (p_ecef - ue_ecef)
    rng = float(np.linalg.norm(d))
    return rng, float(np.degrees(np.arcsin(d[2] / rng))), float(np.degrees(np.arctan2(d[0], d[1])) % 360)


class LEOSatellite:
    """Circular-orbit LEO satellite; position/velocity in the Earth-fixed (ECEF) frame."""

    def __init__(self, altitude_m=600e3, inclination_deg=53.0, raan_deg=0.0, phase_deg=0.0):
        self.a = RE + altitude_m
        self.n = float(np.sqrt(MU / self.a**3))
        self.phase = np.radians(phase_deg)
        self.q = _rz(np.radians(raan_deg)) @ _rx(np.radians(inclination_deg))
        self.period_s = 2 * np.pi / self.n

    def pos_vel(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        u = self.phase + self.n * t
        r_orb = self.a * np.array([np.cos(u), np.sin(u), 0.0])
        v_orb = self.a * self.n * np.array([-np.sin(u), np.cos(u), 0.0])
        r_eci, v_eci = self.q @ r_orb, self.q @ v_orb
        rot = _rz(-OMEGA_E * t)
        r = rot @ r_eci
        v = rot @ v_eci - np.cross([0.0, 0.0, OMEGA_E], r)
        return r, v


def pass_windows(sat: LEOSatellite, ue: np.ndarray, t0: float, t1: float, dt=1.0, min_el=10.0):
    """Return list of (t_start, t_end) intervals where elevation >= min_el."""
    out, start = [], None
    for t in np.arange(t0, t1, dt):
        el = look_angles(ue, sat.pos_vel(float(t))[0])[1]
        if el >= min_el and start is None:
            start = float(t)
        if el < min_el and start is not None:
            out.append((start, float(t))); start = None
    if start is not None:
        out.append((start, float(t1)))
    return out

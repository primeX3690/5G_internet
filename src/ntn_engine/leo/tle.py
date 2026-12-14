# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Real satellites from a TLE file (SGP4), same pos_vel(t_unix) interface as WalkerConstellation.
TEME -> ECEF uses GMST only (no polar motion / UT1-UTC): tens of metres, fine for coverage and Doppler."""
from __future__ import annotations

import numpy as np

from ..constants import OMEGA_E


class TLEConstellation:
    def __init__(self, path: str):
        from sgp4.api import Satrec, SatrecArray          # pip install sgp4
        lines = [l.rstrip() for l in open(path) if l.strip()]
        sats = [Satrec.twoline2rv(a, b) for a, b in zip(lines, lines[1:]) if a.startswith("1 ") and b.startswith("2 ")]
        if not sats:
            raise ValueError(f"no TLE line pairs in {path}")
        self._arr, self.T = SatrecArray(sats), len(sats)

    def pos_vel(self, t_unix: float):
        jd = 2440587.5 + t_unix / 86400.0
        day = np.floor(jd - 0.5) + 0.5
        err, r, v = self._arr.sgp4(np.array([day]), np.array([jd - day]))
        r, v = r[:, 0, :] * 1e3, v[:, 0, :] * 1e3
        c = (jd - 2451545.0) / 36525.0
        gmst = np.radians(((67310.54841 + (876600 * 3600 + 8640184.812866) * c + 0.093104 * c * c
                            - 6.2e-6 * c ** 3) % 86400.0) / 240.0)
        rot = np.array([[np.cos(gmst), np.sin(gmst), 0], [-np.sin(gmst), np.cos(gmst), 0], [0, 0, 1.0]])
        r, v = r @ rot.T, v @ rot.T
        v = v - np.cross([0.0, 0.0, OMEGA_E], r)
        bad = err[:, 0] != 0                              # decayed / invalid: park below the horizon
        r[bad], v[bad] = [1.0, 0.0, 0.0], 0.0
        return r, v

# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""3GPP TR 38.811 (Rel-15, v15.4.0) NTN large-scale channel for aerial base stations -> ground UE.

Implemented from the spec text (clause 6.6):
  * LOS probability: Table 6.6.1-1 (nearest reference elevation, 10..90 deg step 10)
  * Shadow fading + clutter loss, S-band: Tables 6.6.2-1 (dense urban), 6.6.2-2 (urban), 6.6.2-3 (suburban/rural)
  * PL_b = FSPL + SF + CL   (CL = 0 dB in LOS, eq. 6.6-4);  FSPL per eq. 6.6-2
  * Gas attenuation (6.6.4) and rain (6.6.5): simplified closed forms (ITU-R P.676/P.838 order of magnitude), see below
Scope caveats (honest):
  * TR 38.811 was derived for satellites/HAPS; elevations below 10 deg use the 10-deg row (spec: nearest reference angle).
    For 100-1500 m aerial nodes TR 36.777 is the closer reference; not implemented here.
  * Gas and rain use simplified formulas instead of the full P.676 / P.838 tables (both are negligible at 3.5 GHz).
  * Scintillation (6.6.6) omitted: ionospheric/tropospheric scintillation is irrelevant for sub-km aerial links at 3.5 GHz.
Source of tables: https://itecspec.com/3gpp/38.811/s/6.6.1 and /6.6.2 (3GPP TR 38.811 text mirror), retrieved 2026-12.
"""
from __future__ import annotations
import numpy as np
from ..link import fspl_db
from ..constants import C

ELEV_REF = np.arange(10, 100, 10)  # 10..90 deg

# Table 6.6.1-1 LOS probability (%), columns: dense urban | urban | suburban & rural
_P_LOS = {
    "dense_urban": [28.2, 33.1, 39.8, 46.8, 53.7, 61.2, 73.8, 82.0, 98.1],
    "urban":       [24.6, 38.6, 49.3, 61.3, 72.6, 80.5, 91.9, 96.8, 99.2],
    "suburban":    [78.2, 86.9, 91.9, 92.9, 93.5, 94.0, 94.9, 95.2, 99.8],
}
# Tables 6.6.2-x, S-band: (sigma_SF LOS dB, sigma_SF NLOS dB, clutter loss NLOS dB)
_SF = {
    "dense_urban": dict(
        s_los=[3.5, 3.4, 2.9, 3.0, 3.1, 2.7, 2.5, 2.3, 1.2],
        s_nlos=[15.5, 13.9, 12.4, 11.7, 10.6, 10.5, 10.1, 9.2, 9.2],
        cl=[34.3, 30.9, 29.0, 27.7, 26.8, 26.2, 25.8, 25.5, 25.5]),
    "urban": dict(
        s_los=[4.0] * 9, s_nlos=[6.0] * 9,
        cl=[34.3, 30.9, 29.0, 27.7, 26.8, 26.2, 25.8, 25.5, 25.5]),
    "suburban": dict(
        s_los=[1.79, 1.14, 1.14, 0.92, 1.42, 1.56, 0.85, 0.72, 0.72],
        s_nlos=[8.93, 9.08, 8.78, 10.25, 10.56, 10.74, 10.17, 11.52, 11.52],
        cl=[19.52, 18.17, 18.42, 18.28, 18.63, 17.68, 16.50, 16.30, 16.30]),
}
ENVS = tuple(_P_LOS)  # "rural" is an alias of "suburban" per Table 6.6.1-1 / 6.6.2-3


def _env(env: str) -> str:
    return "suburban" if env == "rural" else env


def _idx(elev_deg) -> np.ndarray:
    """Nearest reference elevation (10..90 deg, step 10) -> table index 0..8 (spec 6.6.1 / 6.6.2)."""
    return np.clip(np.rint(np.asarray(elev_deg) / 10.0).astype(int), 1, 9) - 1


def p_los(elev_deg, env: str = "suburban") -> np.ndarray:
    return np.asarray(_P_LOS[_env(env)])[_idx(elev_deg)] / 100.0


def sf_sigma_db(elev_deg, los, env="suburban") -> np.ndarray:
    t = _SF[_env(env)]; i = _idx(elev_deg)
    return np.where(los, np.asarray(t["s_los"])[i], np.asarray(t["s_nlos"])[i])


def clutter_loss_db(elev_deg, los, env="suburban") -> np.ndarray:
    return np.where(los, 0.0, np.asarray(_SF[_env(env)]["cl"])[_idx(elev_deg)])   # CL = 0 dB in LOS (spec)


def rain_atten_db(dist_m, fc_hz: float, rain_mmph: float, max_path_km: float = 10.0):
    """Simplified: gamma = k*R^alpha dB/km, k,alpha ~ ITU-R P.838 H-pol near 4 GHz (approximation)."""
    if rain_mmph <= 0:
        return np.zeros_like(np.asarray(dist_m, dtype=float))
    f = fc_hz / 1e9
    return 1.07e-4 * (f / 4.0) ** 3 * rain_mmph**1.6 * np.minimum(np.asarray(dist_m) / 1e3, max_path_km)


def gas_atten_db(dist_m, fc_hz: float):
    """~0.007 dB/km at 3.5 GHz scaled ~f^2 (order of magnitude of ITU-R P.676 below 10 GHz)."""
    return 0.007 * (np.asarray(dist_m) / 1e3) * (fc_hz / 3.5e9) ** 2


def norm_cdf(u):
    return 0.5 * (1.0 + np.tanh(0.7978845608 * (u + 0.044715 * u**3)))


def pathloss_db(dist_m, elev_deg, los_u, shadow_n, fc_hz, env="suburban", rain_mmph=0.0):
    """PL = FSPL + SF + CL (+ gas + rain). los_u / shadow_n are latent N(0,1) fields (slowly varying, AR(1))."""
    los = norm_cdf(los_u) <= p_los(elev_deg, env)
    sf = sf_sigma_db(elev_deg, los, env) * shadow_n
    pl = fspl_db(dist_m, fc_hz) + clutter_loss_db(elev_deg, los, env) + sf
    return pl + gas_atten_db(dist_m, fc_hz) + rain_atten_db(dist_m, fc_hz, rain_mmph), los


def doppler_hz(fc_hz, ue_xyz, drone_xyz, drone_vel):
    """Doppler for a static ground UE and a moving aerial BS. Positive = approaching."""
    d = drone_xyz - ue_xyz
    r = np.linalg.norm(d, axis=-1)
    rr = np.einsum("...i,...i->...", d / r[..., None], drone_vel)
    return -fc_hz * rr / C

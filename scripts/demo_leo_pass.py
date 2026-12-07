# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Print Doppler / delay / TA across one LEO pass (2 GHz S-band, 600 km)."""
import numpy as np
from ntn_engine.geometry import LEOSatellite, lla_to_ecef, ecef_to_lla, look_angles
from ntn_engine.doppler import compute_compensation, residual_within_tolerance

sat = LEOSatellite(600e3, 53.0)
ref = lla_to_ecef(*ecef_to_lla(sat.pos_vel(0.0)[0])[:2], 0.0)
lat, lon, _ = ecef_to_lla(ref)
ue = lla_to_ecef(lat, lon + 40e3 / 111e3, 0.0)           # UE 40 km from beam centre
print(f"{'t[s]':>6}{'el[deg]':>9}{'dopp_raw[kHz]':>15}{'residual[kHz]':>15}{'delay[ms]':>11}{'diff_delay[us]':>16}{'ok@15kHz':>10}")
for t in range(-300, 301, 50):
    p, v = sat.pos_vel(float(t))
    el = look_angles(ref, p)[1]
    if el < 10:
        continue
    c = compute_compensation(2e9, ue, p, v, ref)
    print(f"{t:>6}{el:>9.1f}{c.doppler_ue_hz/1e3:>15.2f}{c.residual_doppler_hz/1e3:>15.2f}"
          f"{c.delay_ue_s*1e3:>11.3f}{c.differential_delay_s*1e6:>16.1f}{str(residual_within_tolerance(c.residual_doppler_hz, 15e3)):>10}")

# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""python scripts/eval_leo.py  -> compares satellite-handover policies at several latitudes (Walker 53deg, 600 km)."""
import sys
from ntn_engine.leo.constellation import WalkerConstellation, run

T, P = (int(sys.argv[1]), int(sys.argv[2])) if len(sys.argv) > 2 else (720, 24)
con = WalkerConstellation(T, P, 1, 600e3, 53.0)
print(f"Walker-delta {T}/{P}/1, 600 km, 53 deg, mask 25 deg, S-band 2 GHz, 60 min, dt 5 s")
print(f"{'lat':>4} {'policy':<16}{'HO/h':>6}{'int[s]':>8}{'conn%':>7}{'el':>6}{'|fd|kHz':>8}{'dTA us':>8}{'maxTA':>7}{'dfd kHz':>8}{'Koff':>5}")
for lat in (0.0, 13.0, 45.0):
    for pol in ("max_elev", "longest_visible", "balanced"):
        r = run(con, pol, lat=lat, lon=77.6)
        print(f"{lat:>4.0f} {pol:<16}{r.handovers_per_hour:>6.1f}{r.mean_interval_s:>8.0f}{r.connected_frac*100:>7.1f}{r.mean_el_deg:>6.1f}"
              f"{r.max_doppler_khz:>8.1f}{r.mean_ta_step_us:>8.0f}{r.max_ta_step_us:>7.0f}{r.mean_dopp_step_khz:>8.1f}{r.k_offset_slots:>5d}")

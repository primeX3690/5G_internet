# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Generate a synthetic 10-drone telemetry dataset (CSV + JSONL + events) from the fleet digital twin.
NOT PX4 SITL output: physics-inspired generator with the same column schema a PX4 ulog->CSV export would map to."""
import csv, json, sys
import numpy as np
from ntn_engine.sim.fleet import Fleet, Scenario

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 42
sc = Scenario(n_drones=10, n_ues=1, horizon_s=900.0, fault_prob=0.7, alt_min_m=100.0, alt_max_m=1500.0)
f = Fleet(sc, seed)
rows, sortie, last_off = [], [0] * sc.n_drones, [None] * sc.n_drones
ids = [id(d) for d in f.drones]
for step in range(int(sc.horizon_s / sc.dt)):
    f.step()
    for k, d in enumerate(f.drones):
        if id(d) != ids[k]:
            ids[k] = id(d); sortie[k] += 1
    if step % 2:                                            # 1 Hz logging
        continue
    for k, d in enumerate(f.drones):
        tso = (f.t - d.off_time) if d.off_time is not None else 0.0
        if d.online or tso <= 8.0:
            r = d.record(f.t, f.wind, k, tso); r["sortie"] = sortie[k]; rows.append(r)
cols = list(rows[0].keys())
with open("data/telemetry_10drones.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=cols); w.writeheader(); w.writerows(rows)
with open("data/telemetry_10drones.jsonl", "w") as fh:
    for r in rows:
        fh.write(json.dumps(r) + "\n")
ev = [dict(t=round(t, 1), drone_id=k, type=reason) for t, k, reason in f.events]
json.dump(dict(seed=seed, dt_log_s=1.0, columns=cols, events=ev, scenario=sc.__dict__), open("data/telemetry_events.json", "w"), indent=1)
v = np.array([r["batt_v"] for r in rows]); wd = np.array([r["wind_mps"] for r in rows])
print(f"rows={len(rows)} drones=10 | wind max {wd.max():.1f} m/s | batt V {v.min():.2f}..{v.max():.2f} | "
      f"alt {min(r['alt_agl_m'] for r in rows):.0f}..{max(r['alt_agl_m'] for r in rows):.0f} m")
from collections import Counter
print("events:", dict(Counter(e["type"] for e in ev)))

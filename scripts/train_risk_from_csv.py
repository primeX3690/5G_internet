# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Train the failure-risk model from a telemetry CSV + events JSON (same schema works for converted real logs)."""
import csv, json, sys
import numpy as np
from ntn_engine.handover.risk_model import RiskModel, auc, HORIZON_S
from ntn_engine.sim.fleet import SOC_CUTOFF

csv_path = sys.argv[1] if len(sys.argv) > 1 else "data/telemetry_10drones.csv"
ev_path = sys.argv[2] if len(sys.argv) > 2 else "data/telemetry_events.json"
rows = list(csv.DictReader(open(csv_path)))
events = json.load(open(ev_path))["events"]
off = {}
for e in events:
    off.setdefault(e["drone_id"], []).append(e["t"])
by = {}
for r in rows:
    if r["status"] in ("OK", "DEGRADED"):
        by.setdefault((int(r["drone_id"]), int(r["sortie"])), []).append(r)
X, y = [], []
for (k, _), seq in by.items():
    t = np.array([float(r["t"]) for r in seq]); soc = np.array([float(r["soc"]) for r in seq])
    h = np.array([float(r["vib_health"]) for r in seq]); w = np.array([float(r["wind_mps"]) for r in seq])
    for i in range(20, len(seq)):                              # 20 s window at 1 Hz
        s = slice(i - 20, i + 1); span = t[i] - t[i - 20]
        drain = float(np.clip((soc[i - 20] - soc[i]) / span * 60, 0, 1))
        slope = float((h[i - 3:i + 1].mean() - h[i - 20:i - 16].mean()) / span * 10)
        tte = float(np.clip((soc[i - 3:i + 1].mean() - SOC_CUTOFF) / max(drain / 60, 1e-6), 0, 600) / 600)
        X.append([soc[i - 3:i + 1].mean(), drain, h[i - 3:i + 1].mean(), slope, w[s].mean(), tte])
        nxt = [e for e in off.get(k, []) if e >= t[i]]
        y.append(1.0 if nxt and min(nxt) - t[i] <= HORIZON_S else 0.0)
X, y = np.array(X), np.array(y)
idx = np.random.default_rng(0).permutation(len(y)); cut = int(0.75 * len(y))
m = RiskModel().fit(X[idx[:cut]], y[idx[:cut]], epochs=300)
print(f"windows={len(y)} pos={y.mean():.2%} | holdout AUC={auc(y[idx[cut:]], m.predict(X[idx[cut:]])):.3f} "
      "(random split inside one dataset = optimistic; use separate flights for real validation)")
m.save("models/risk_from_csv.npz")

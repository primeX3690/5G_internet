# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""python scripts/px4_ulog_to_schema.py flight.ulg [--drone-id 0] [--out data/px4_flight]  -> <out>.csv, <out>_events.json, coverage report
Needs: pip install pyulog.  Then:  python scripts/train_risk_from_csv.py <out>.csv <out>_events.json"""
import argparse, json
from ntn_engine.px4 import ulog_to_rows, write_outputs

ap = argparse.ArgumentParser(); ap.add_argument("ulg"); ap.add_argument("--drone-id", type=int, default=0); ap.add_argument("--out", default="data/px4_flight")
a = ap.parse_args()
rows, report, events, info = ulog_to_rows(a.ulg, a.drone_id)
write_outputs(rows, events, a.out + ".csv", a.out + "_events.json", a.ulg)
print(f"{len(rows)} rows, {info['duration_s']:.1f} s, topics: {len(info['topics'])}")
print("field coverage (fraction of rows with real data):", json.dumps(report))
missing = [k for k, v in report.items() if v == 0.0]
print("MISSING in this log (left blank, not invented):", missing or "none")
if not info["flight_detected"]:
    print("WARNING: no flight detected (no motion and/or motors idle) - this looks like a bench/ground log. "
          "Do NOT use it for training; it only validates parsing.")
print("info:", {k: v for k, v in info.items() if k != "topics"})

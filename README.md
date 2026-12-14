# PRIME 5G-NTN Engine (v0.3)

Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. **Proprietary - keep this repository private until the company is incorporated and an NDA is in place.**

External **NTN intelligence layer** for open-source 5G RANs (OpenAirInterface / srsRAN): AI handover for aerial base stations (tethered / free-flying
drones, n78, 30 kHz SCS) plus Doppler/timing compensation that extends to LEO. It does **not** modify RAN source; it talks to the gNB over gRPC / O-RAN E2.

| Module | What it does | Status |
|---|---|---|
| `geometry`, `doppler`, `rel17` | LEO orbit, Doppler, delay, Rel-17 TA structure (UE-specific + feeder common TA), K_offset (15 kHz slots), SIB19 quantisers, ephemeris propagation | working; audit in docs/REL17_AUDIT.md |
| `channel` | **TR 38.811 Rel-15 tables 6.6.1-1 / 6.6.2-1..3** (LOS prob, shadowing, clutter), gas + rain simplified | working, spec-checked; TR 36.777 not implemented |
| `sim` | Drone-fleet twin: wind + gusts, 6S battery, crash/jam faults, UE state machine, L3 filtering, KPIs | working |
| `handover` | Risk model (MLP), A3 / A3+anti-ping-pong / rule / AI-risk(+pp) policies | working |
| `rl` | Gym-style env, NumPy PPO with a **permutation-invariant policy (any fleet size 2..64)**, DAgger warm start | working, sim-trained |
| `leo` | Walker constellation, 3 satellite-handover policies, Doppler/TA continuity metrics | working, link budget not modelled |
| `rpc` + `proto/` | gRPC (unary + streaming), typed SDK, **TLS / mTLS / bearer tokens (scopes, expiry, rate limit)**, dev cert tool | working, tested |
| `c_core/`, `rust/` | C99 and Rust cores: float + **integer-only Q12** inference, golden-vector verified (bit-exact fixed point) | working on x86; embedded targets untested |
| `px4` | PX4 ULog -> telemetry schema converter with coverage report and bench-log detection | working; validated on real public logs |
| `data/` | 10-drone synthetic telemetry + one real PX4 hover log | synthetic generator, real log is tiny |
| `ip/`, `LICENSE` | Owner-of-record notices, IP register, IP assignment template | template - lawyer review needed |
| `deck/` | Pitch deck (.pptx) + generator | working |

## Quick start (CPU only)
```bash
pip install -e ".[api,dev]"
pytest -q                                              # 55 tests (C/Rust golden tests need gcc / rustc)
python -m ntn_engine.sim.evaluate --drones 5           # compare handover policies (docs/results_v2.txt)
python scripts/eval_leo.py                             # LEO satellite-handover policies (docs/results_leo.txt)
python scripts/demo_leo_pass.py                        # Doppler/delay across a LEO pass
python -m ntn_engine.rpc.certs --out certs/            # DEV certs; then generate_token() + tokens.json (docs/SECURITY.md)
python -m ntn_engine.rpc.server --cert certs/server.pem --key certs/server.key --client-ca certs/ca.pem --tokens tokens.json
make -C c_core && c_core/ntn_golden_test tests/golden/ntn_golden.txt     # C core vs Python reference
cd rust && rustc --edition 2021 -O --crate-type lib --crate-name ntn_core src/lib.rs -o target/libntn_core.rlib   # see tests/test_native.py
PYTHONPATH=src python scripts/px4_ulog_to_schema.py flight.ulg --out data/my_flight     # real PX4 logs
```
Retrain: `scripts/gen_telemetry.py`, `train_risk_from_csv.py`, `train_set_policy.py` (DAgger) then `ppo_finetune_set.py 6 30000`;
export with `PYTHONPATH=src python scripts/export_weights.py` and regenerate golden vectors with `scripts/gen_golden.py`.

## Headline results (simulation only; docs/RESULTS.md)
Risk-aware AI + anti-ping-pong vs reactive A3 (5 drones, 60 UEs): **-29% link failures, -81% ping-pongs, -33% handovers, -32% interruption outage**,
at ~+0.6 points total coverage outage. Set-PPO: -21% link failures, best total outage, but no ping-pong reduction. Hand-tuned rule: fewest failures, but 2.7x outage.
Drone Doppler is ~200 Hz (not a bottleneck at n78/30 kHz); Doppler/TA compensation matters for LEO. Rain is negligible at 3.5 GHz.

## v0.4: SITL -> HITL -> SDK
MAVLink bridge, OCUDU/srsRAN hook, ZeroMQ RF channel emulator, 50 Hz loop + watchdog, Pi/Jetson daemon, licensed SDK.
Start with **docs/HITL_GUIDE.md** (it also lists what has NOT been tested on real hardware).

Docs: `docs/ARCHITECTURE.md`, `RESULTS.md`, `CHANNEL_MODEL.md`, `REL17_AUDIT.md`, `LEO.md`, `EMBEDDED.md`, `SECURITY.md`, `LICENSING.md`, `REMAINING.md`; `ip/`.

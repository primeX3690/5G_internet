# Architecture

```
 UE ---- NR radio ---- [ gNB: OAI / srsRAN (UNMODIFIED) ] ---- core
                              |  O-RAN E2 (KPM in, RC out)  /  SIB19-style NTN parameters
                              v
   +---------------------- PRIME NTN Engine (separate process / embedded core) ----------------------+
   |  rpc.server (gRPC: TLS/mTLS + token auth) --> service.py                                        |
   |     |- GetCompensation -> doppler.py + rel17.py + geometry.py                                   |
   |     '- DecideHandover / StreamHandover -> policies: AIRisk(+anti-pp) | SetPPO (any fleet size)   |
   |  c_core/ (C99) and rust/: same Doppler/TA + float and integer-only (Q12) networks                |
   |  adapters.ran_adapter: E2 stub (needs live gNB/RIC)                                              |
   |  sim/ + channel/ + rl/: digital twin (TR 38.811 channel, drones, UE state machine), training     |
   |  leo/: constellation handover studies;  px4.py: real-log ingestion                               |
   +--------------------------------------------------------------------------------------------------+
```
## Why E2/xApp-style
Handover control from outside the RAN binary is exactly the O-RAN near-RT RIC xApp model (FlexRIC for OAI, E2 agent for srsRAN). Verify the E2SM-KPM/RC coverage of the release you pin.

## Decision stack
telemetry (SoC, drain/min, health, health slope, wind, time-to-empty) -> risk MLP; L3-filtered SINR + dwell + previous-drone context -> anti-ping-pong;
set policy: shared per-drone score network + pooled hard-HO head + pooled value head (no fixed fleet size).
Actions: prepared (conditional, make-before-break, ~20 ms interruption) HO to drone i, stay, or hard HO to the best filtered-SINR drone.

## Observation contract
`rl/obs.py` is the single definition (15-dim rows, 25-dim pool); `c_core/ntn_core.c` and `rust/src/lib.rs` re-implement it and are checked against Python by golden vectors.

## Known simplifications
Spherical Earth; no real PHY/MAC; battery/fault models synthetic; reuse-1 interference; one-ring layout of drones; TR 38.811 (not 36.777) channel; the E2 adapter is a stub.

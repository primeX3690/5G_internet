# Rel-17 NTN timing audit (v0.3)

Sources: 3GPP TS 38.331 NTN-Config / TA-Info (via itecspec.com and 3GPP CR drafts), TS 38.211/38.213 timing structure,
retrieved Dec 2026. Items marked [unverified] were recalled, not confirmed in this session.

## Findings that changed the code
1. **K_offset unit** - cellSpecificKoffset is in slots of **15 kHz SCS (1 ms)**, independent of the cell SCS. The old code scaled it by the cell SCS (a 30 kHz cell got 2x too many slots). Fixed in Python, C and Rust.
2. **Common TA content** - N_TA,adj^common covers satellite <-> UL time-sync reference point (feeder link for a transparent payload), NOT the service link to the beam centre. The old code mixed the beam-centre service delay into it. `compute_compensation` now returns `ta_common = 2*feeder` (geometry-derived with `gw_pos`) and keeps the beam centre only for differential delay and DL Doppler pre-compensation.
3. **SIB19 field ranges** (`rel17.py`): ta-Common 0..66485757 x 4.072 ns (~8 Tc, max 0.27 s); ta-CommonDrift +-257303 x 0.2 ns/s (+-51.5 us/s); ta-CommonDriftVariant 0..28949 x 0.02 ns/s^2 (unsigned: concave trajectories cannot be represented). Measured worst feeder-RTT drift for a 600 km LEO is 44 us/s - inside the range with 15% margin.

## Measured guidance (600 km LEO, 15 kHz CP = 4.7 us, budget = half CP = 2.3 us)
| Update window for quadratic common-TA fit | max fit error |
|---|---|
| 5 s | <= 4 ns |
| 10 s | <= 34 ns |
| 20 s | <= 0.3 us |
| 60 s | up to 8 us (exceeds budget) |

| Ephemeris age | UE-specific TA error, linear extrapolation | two-body propagation (with Coriolis) |
|---|---|---|
| 5 s | 0.63 us | 0.003 us |
| 10 s | 2.5 us | 0.003 us |
| 20 s | 9.8 us | 0.003 us |
| 60 s | 74 us | 0.002 us |
=> a UE that only extrapolates linearly needs validity <= ~10 s; with proper propagation validity is limited by other effects, not TA.
Cell K_offset for a 600 km LEO: 13 slots at a 10 deg mask (RTT 12.9 ms), 9 slots at 25 deg.

## Not done / [unverified]
- ephemeris state-vector granularity (1.3 m, 0.06 m/s) and the 1/2 factor on the drift-variation term [unverified]
- K_mac semantics for regenerative payloads; full SIB19 ASN.1 encoding; validity-timer (T430) and epoch-time handling;
  neighbour-cell ephemeris for NTN handover; UE-side UL Doppler pre-compensation details. Needs the full TS 38.331/38.213 text.

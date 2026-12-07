# Channel model (src/ntn_engine/channel/ntn_channel.py)

TR 38.811-*style* air-to-ground link: FSPL + gas + rain + LOS/NLOS excess loss + correlated shadowing,
elevation-dependent LOS probability, per-link Doppler from platform velocity (+ vibration jitter).

**Spec-exact parts (TR 38.811 Rel-15 v15.4.0, S-band):** LOS probability Table 6.6.1-1; shadow-fading sigma and clutter loss
Tables 6.6.2-1/2/3 (suburban == rural); PL = FSPL + SF + CL with CL = 0 dB in LOS; nearest-reference-elevation lookup (below 10 deg uses
the 10-deg row). Unit-tested against the table values in `tests/test_channel_spec.py`.
**Simplified parts:** gas (6.6.4) and rain (6.6.5) use closed-form approximations; scintillation (6.6.6) omitted.
**Scope caveat:** TR 38.811 was derived for satellites/HAPS. For 100-1500 m aerial nodes TR 36.777 is the closer reference (not implemented).
Table source: itecspec.com mirror of 3GPP TR 38.811 (retrieved Dec 2026); check against the official 3GPP document before publishing.

## Findings for the chosen platform (n78, 30 kHz SCS, drone 100-1500 m AGL)
- **Doppler is not the bottleneck for drones.** Simulated max |Doppler| is about 200 Hz (drone ~18 m/s, 3.5 GHz) versus a
  ~3 kHz tolerance (10% of 30 kHz SCS). Even 15 m/s wind gusts add only ~175 Hz. Doppler/TA compensation matters for LEO, not drones.
- **Rain is negligible at 3.5 GHz** (~0.2 dB at 50 mm/h over 5 km with the simplified law). It only matters from ~10 GHz.
- What does hurt drones: LOS/NLOS switching (excess loss ~21 dB), co-channel interference at reuse-1, and node loss.
  About a third of handovers in the sim are ping-pongs for every policy - the biggest open improvement area.

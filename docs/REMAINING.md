# Status and remaining work (v0.3)

## Done (everything below was implemented and tested in the sandbox)
Anti-ping-pong handover; exact TR 38.811 tables (spec-checked); variable-fleet-size policy; Rust port + fixed-point (bit-exact) inference;
gRPC TLS/mTLS + token auth; PX4 ULog converter validated on real public logs; LEO constellation handover; Rel-17 timing audit (2 bugs fixed);
10-drone synthetic dataset; IP files; pitch deck.

## Tried, not adopted
- PPO fine-tune with 3x ping-pong penalty: ping-pong per episode fell only 2.1 -> 1.0-1.6 vs 0.3 for A3+anti-ping-pong. The rule-based anti-ping-pong stack remains the recommended policy.

## Claude can still do (needs spec text or more compute/time)
1. Learn anti-ping-pong in the RL policy (reward redesign, longer training, multi-UE training, larger network)
2. Remaining Rel-17 items: full SIB19 ASN.1 encode/decode, validity timers, neighbour-cell ephemeris, K_mac semantics (needs TS 38.331/38.213 text)
3. TR 36.777 aerial channel; full ITU-R P.676/P.838 tables for gas/rain
4. LEO: link budget, beam handover inside a satellite, feeder-link switching, inter-satellite links
5. Revocation lists / token rotation / request signing for the gRPC service; Kubernetes packaging

## Needs your data or decisions
6. Real drone flight logs WITH gusts, battery sag to cutoff and faults (public PX4 samples tried: bench or 31 s hover only)
7. Real SINR/RSRP traces from an SDR lab to calibrate the channel; real handover logs
8. Company registration, then sign ip/IP_ASSIGNMENT_TEMPLATE.md (lawyer review first); NDA before sharing source or weights

## Cannot be done in this sandbox
9. Running OAI/srsRAN + SDR hardware; real E2 binding (FlexRIC / srsRAN E2 agent)
10. PX4 SITL + Gazebo (not installed); real flights
11. LEON/ARM/RISC-V hardware or QEMU runs; radiation testing; no_std/embedded Rust build (cargo and targets unavailable)
12. Patent filing and legal licence opinion; confirming [unverified] spec items against the full 3GPP documents

## v0.4 (see HITL_GUIDE.md)
Claude can still do: OCUDU metrics -> read_kpm and E2SM-RC handover; TR 38.811 NTN-TDL fading profiles; retrain the policy on satellite cells.
Needs your data: modem model and its metric output; exact OCUDU commit; flight and SDR logs.
Cannot be done here: PX4 SITL/QGC, OCUDU + UE attach, SDRs, Pixhawk UART, Pi/Jetson hardware, Windows DLL execution.

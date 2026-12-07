# IP register (owner of record: Raghavendra Pratap Singh, pre-incorporation)

Keep this file current. It becomes Schedule 1 of the IP Assignment Agreement when the company is incorporated.

| # | Work | Location | First created | Type |
|---|------|----------|---------------|------|
| 1 | NTN geometry / Doppler / timing engine | src/ntn_engine/{geometry,doppler}.py, c_core/ | 2026 | software (copyright), know-how |
| 2 | Failure-risk predictor + training pipeline | src/ntn_engine/handover/risk_model.py | 2026 | software, model weights |
| 3 | PPO handover policy (env, trainer, weights) | src/ntn_engine/rl/, models/ppo_v0.npz | 2026 | software, model weights |
| 4 | Fleet digital twin + telemetry generator + dataset | src/ntn_engine/sim/, data/ | 2026 | software, data |
| 5 | gRPC schema + SDK | proto/, src/ntn_engine/rpc/ | 2026 | software, interface spec |
| 6 | C99 embedded core | c_core/ | 2026 | software |
| 7 | Rust port + fixed-point inference + golden vectors | rust/, src/ntn_engine/fixedpoint.py | 2026 | software |
| 8 | Rel-17 timing module + audit | src/ntn_engine/rel17.py, docs/REL17_AUDIT.md | 2026 | software, analysis |
| 9 | LEO constellation handover | src/ntn_engine/leo/ | 2026 | software |
| 10 | gRPC security layer, cert tooling | src/ntn_engine/rpc/security.py, certs.py | 2026 | software |
| 11 | PX4 ULog converter | src/ntn_engine/px4.py | 2026 | software |
| 12 | Documentation, pitch material | docs/, deck/ | 2026 | literary works |

Practices until incorporation: keep the repository PRIVATE; no public gists/Docker images; do not paste proprietary code
into third-party services you do not control; keep dated commits (git history is evidence of authorship); do not
accept outside contributions without a signed contributor assignment.

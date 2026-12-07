# Results (simulation only; synthetic faults; TR 38.811 suburban channel at n78) - full tables in results_v2.txt, results_leo.txt

60 UEs, 8 unseen seeds (5 drones). RLF = radio-link failures per 600 s run.
| policy | RLF | ping-pongs | handovers | interruption outage | total outage |
|---|---|---|---|---|---|
| reactive A3 | 73.9 | 299 | 860 | 1.60% | 2.70% |
| A3 + anti-ping-pong | 73.2 | 58 | 566 | 1.19% | 3.14% |
| risk-aware AI | 52.6 | 291 | 861 | 1.49% | 2.76% |
| **risk-aware AI + anti-ping-pong** | **52.1 (-29%)** | **58 (-81%)** | **578 (-33%)** | **1.09% (-32%)** | 3.28% |
| set-PPO (variable fleet size) | 58.5 (-21%) | 282 | 867 | 1.53% | **2.42%** |
| hand-tuned rule | 29.2 | 262 | 823 | 1.31% | 7.16% (coverage-hurting) |
Anti-ping-pong = L3 filtering (alpha 0.3) + 4 s dwell + 3 dB penalty for returning to the previous drone. It trades ~0.5 pp total outage (staying on a slightly weaker cell longer) for far fewer handovers.
**Honest caveats:** set-PPO did NOT learn the anti-ping-pong behaviour (it is an imitation of its teacher + fine-tune; ping-pong ratio unchanged). Single-UE env results: PPO ~ A3+pp (parity), better RLF at N=7/10, worse ping-pong.
It does generalise to fleet sizes it never trained on (N=7, 10). At 8 drones the ranking is similar (see results_v2.txt). Hand-tuned rule wins on RLF but wrecks coverage.

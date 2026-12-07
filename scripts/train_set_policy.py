# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Stage 1: DAgger warm start -> models/setppo_dagger.npz ;  eval vs baselines on unseen fleet sizes."""
import sys, numpy as np
from ntn_engine.rl.env import HandoverEnv
from ntn_engine.rl.ppo import SetPPOAgent
from ntn_engine.rl.bc import dagger
from ntn_engine.rl.evalenv import run_env_policy, ppo_decider, policy_decider
from ntn_engine.handover.policies import A3Baseline, A3AntiPP
from ntn_engine.handover.risk_model import RiskModel


def evaluate(agent, Ns=(3, 5, 8), seeds=range(6000, 6008)):
    out = {}
    for N in Ns:
        e = HandoverEnv(n_drones=N)
        out[N] = {"a3": run_env_policy(e, policy_decider(A3Baseline), seeds),
                  "a3+pp": run_env_policy(e, policy_decider(A3AntiPP), seeds),
                  "set-ppo": run_env_policy(e, ppo_decider(agent), seeds)}
    return out


def show(res):
    print(f"{'N':>2} {'policy':<8}{'return':>9}{'RLF':>7}{'pp':>7}{'HO':>7}")
    for N, d in res.items():
        for k, v in d.items():
            print(f"{N:>2} {k:<8}{v[0]:>9.1f}{v[1]:>7.2f}{v[2]:>7.2f}{v[3]:>7.1f}")


if __name__ == "__main__":
    risk = RiskModel.load("models/risk_v0.npz")
    ag = dagger(SetPPOAgent(seed=0), risk)
    ag.save("models/setppo_dagger.npz")
    show(evaluate(ag))

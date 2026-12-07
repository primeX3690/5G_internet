# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""CLI: python -m ntn_engine.sim.evaluate [--drones 5] [--seeds 8] -> compares handover policies on unseen seeds (60 UEs)."""
from __future__ import annotations
import argparse, os
from dataclasses import replace
from ..handover.policies import A3Baseline, A3AntiPP, RuleBattery, AIRisk
from ..handover.ppo_policy import PPOPolicy
from ..handover.risk_model import RiskModel, train_default
from ..rl.ppo import SetPPOAgent
from .fleet import Scenario
from .runner import aggregate


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=8); ap.add_argument("--drones", type=int, default=5)
    ap.add_argument("--model", default="models/risk_v0.npz"); ap.add_argument("--ppo", default="models/setppo_v1.npz")
    ap.add_argument("--retrain", action="store_true")
    a = ap.parse_args()
    if a.retrain or not os.path.exists(a.model):
        os.makedirs(os.path.dirname(a.model) or ".", exist_ok=True); risk, _ = train_default(a.model)
    else:
        risk = RiskModel.load(a.model)
    sc = replace(Scenario(), n_drones=a.drones)
    seeds = range(9000, 9000 + a.seeds)                      # unseen by training
    facs = {"a3 (reactive)": A3Baseline, "a3+pp": A3AntiPP, "rule (SoC/health)": RuleBattery,
            "ai-risk": lambda n: AIRisk(n, risk), "ai-risk+pp": lambda n: AIRisk(n, risk, anti_pp=True)}
    if os.path.exists(a.ppo):
        ppo = SetPPOAgent.load(a.ppo); facs["set-ppo"] = lambda n: PPOPolicy(n, ppo)
    print(f"\n{a.drones} drones, 60 UEs, n78 (TR 38.811 suburban), {a.seeds} unseen seeds, 600 s")
    print(f"{'policy':<20}{'outage%':>9}{'fail-out%':>10}{'RLF':>7}{'HO':>8}{'pingpong':>10}{'pp/HO':>7}{'HO/UE/min':>11}{'losses':>8}")
    for name, fac in facs.items():
        m, _ = aggregate(fac, sc, seeds)
        print(f"{name:<20}{m[0]:>9.2f}{m[1]:>10.2f}{m[2]:>7.1f}{m[3]:>8.1f}{m[4]:>10.1f}{m[4] / max(m[3], 1):>7.2f}{m[5]:>11.2f}{m[6]:>8.1f}")


if __name__ == "__main__":
    main()

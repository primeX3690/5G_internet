# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Stage 2: PPO fine-tune (variable fleet size). Keeps best checkpoint by held-out mean return over N in {3,5,8}.
usage: python scripts/ppo_finetune_set.py <chunks> <steps_per_chunk>   (resumable via models/setppo_cur.npz)"""
import os, sys, numpy as np
from ntn_engine.rl.env import HandoverEnv
from ntn_engine.rl.ppo import SetPPOAgent, train
from ntn_engine.rl.evalenv import run_env_policy, ppo_decider

chunks, steps = int(sys.argv[1]), int(sys.argv[2])
cur = "models/setppo_cur.npz" if os.path.exists("models/setppo_cur.npz") else "models/setppo_dagger.npz"
ag = SetPPOAgent.load(cur); ag.opt.lr = 1e-4; ag.c_ent = 0.02
VAL = range(7000, 7008); Ns = (3, 5, 8)
score = lambda: float(np.mean([run_env_policy(HandoverEnv(n_drones=N), ppo_decider(ag), VAL)[0] for N in Ns]))
best = float(open("models/setppo_best.txt").read()) if os.path.exists("models/setppo_best.txt") else score()
if not os.path.exists("models/setppo_best.npz"):
    ag.save("models/setppo_best.npz"); open("models/setppo_best.txt", "w").write(str(best))
print("start best", round(best, 2), flush=True)
seed_off = int(os.path.getsize(cur)) % 1000
for c in range(chunks):
    train(lambda N: HandoverEnv(n_drones=N), ag, (3, 4, 5, 6, 8), steps, log=lambda s: None)
    sc = score(); ag.save("models/setppo_cur.npz")
    print(f"chunk {c}: val return {sc:.2f}", flush=True)
    if sc > best:
        best = sc; ag.save("models/setppo_best.npz"); open("models/setppo_best.txt", "w").write(str(best))
print("best", round(best, 2))

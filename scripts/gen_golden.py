# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Golden vectors from the Python reference -> tests/golden/ntn_golden.txt (consumed by C and Rust tests)."""
import numpy as np, os
from ntn_engine.geometry import LEOSatellite, lla_to_ecef
from ntn_engine.doppler import compute_compensation, k_offset_slots
from ntn_engine.handover.risk_model import RiskModel
from ntn_engine.rl.ppo import SetPPOAgent, softmax
from ntn_engine.rl.env import HandoverEnv, action_to_decision
from ntn_engine.rl.obs import build_obs
from ntn_engine.fixedpoint import FxModel

f9 = lambda x: f"{float(x):.9g}"; f17 = lambda x: f"{float(x):.17g}"
L = []
MM = {'cho': 1, 'hard': 2}
for alt, inc, raan, ph, t in [(600e3, 53.0, 0.0, 0.0, 0.0), (600e3, 53.0, 20.0, 15.0, 123.4), (550e3, 97.6, 40.0, 100.0, 2500.0), (1200e3, 87.9, 10.0, 5.0, 800.0)]:
    p, v = LEOSatellite(alt, inc, raan, ph).pos_vel(t)
    L.append("ORBIT " + " ".join(f17(x) for x in (alt, inc, raan, ph, t)) + " | " + " ".join(f17(x) for x in list(p) + list(v)))
sat = LEOSatellite(600e3, 53.0, 20.0, 15.0); ref = lla_to_ecef(10.0, 30.0)
for ue_ll, t, fe in [((10.3, 30.2), 0.0, 1e-3), ((10.1, 29.9), 123.4, 0.0), ((9.5, 30.5), 800.0, 2.5e-3)]:
    ue = lla_to_ecef(*ue_ll); p, v = sat.pos_vel(t); c = compute_compensation(2e9, ue, p, v, ref, feeder_delay_s=fe)
    L.append("COMP " + " ".join(f17(x) for x in [2e9, *ue, *p, *v, *ref, fe]) + " | " + " ".join(f17(x) for x in
             [c.doppler_ue_hz, c.doppler_ref_hz, c.residual_doppler_hz, c.delay_ue_s, c.delay_ref_s, c.ta_ue_specific_s, c.ta_common_s, c.differential_delay_s]))
for ta in (4.0027e-3, 12.9e-3, 13.0e-3, 0.0004):
    L.append(f"KOFF {f17(ta)} | {k_offset_slots(ta)}")
risk = RiskModel.load("models/risk_v0.npz"); fx = FxModel("models/setppo_v1.npz", "models/risk_v0.npz"); ag = SetPPOAgent.load("models/setppo_v1.npz")
rng = np.random.default_rng(0)
for _ in range(40):
    f = np.array([rng.uniform(.1, 1), rng.uniform(0, .1), rng.uniform(.3, 1), rng.normal(0, .1), rng.uniform(0, 15), rng.uniform(0, 1)], dtype=np.float32)
    L.append("RISK " + " ".join(f9(x) for x in f) + f" | {f9(risk.predict(f.astype(np.float64))[0])} {fx.risk_q12(f)}")
ncase = 0
for N in (3, 5, 7, 10, 16):
    env = HandoverEnv(n_drones=N); env.reset(seed=500 + N)
    for step in range(400):
        a = int(rng.integers(env.n_actions))
        _, _, done, _ = env.step(a)
        if done: env.reset(seed=int(rng.integers(1e6)))
        if step % 16 != 5 or env.link.serving < 0: continue
        s, ctx = env.link.serving, env.ctx
        rows, pool = build_obs(env.S, env.feats, env.on, s, ctx)
        lgf = ag.logits(rows[None].astype(np.float64), pool[None].astype(np.float64))[0]
        top2 = np.sort(lgf)[-2:]
        if top2[1] - top2[0] < 1e-3:
            continue
        af = int(np.argmax(lgf)); lg = fx.set_logits(rows, pool); afx = int(np.argmax(lg))
        df = action_to_decision(af, s, ctx["sf"], env.on); dx = action_to_decision(afx, s, ctx["sf"], env.on)
        prev = ctx["prev"]; since = min(ctx["since"], 1e6)
        dr = " ".join(f"{f9(env.S[i])} {f9(ctx['sf'][i])} " + " ".join(f9(x) for x in env.feats[i]) + f" {int(env.on[i])}" for i in range(N))
        L.append(f"SET {N} {s} {prev} {f9(since)} | {dr} | " + " ".join(f9(x) for x in rows.ravel()) + " | " + " ".join(f9(x) for x in pool) +
                 f" | {af} {afx} | " + " ".join(str(x) for x in lg) + f" | {df.target if df else -1} {MM[df.mode] if df else 0} {dx.target if dx else -1} {MM[dx.mode] if dx else 0}")
        ncase += 1
os.makedirs("tests/golden", exist_ok=True)
open("tests/golden/ntn_golden.txt", "w").write("\n".join(L) + "\n")
print("golden lines:", len(L), "set cases:", ncase)

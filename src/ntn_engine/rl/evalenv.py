# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
import numpy as np
from .env import HandoverEnv
from ..handover.policies import A3Baseline, A3AntiPP, MIN_SINR_DB


def run_env_policy(env: HandoverEnv, decide, seeds):
    """decide(env, obs) -> action int. Returns mean return, rlf, pingpong, handovers per episode."""
    rets, rlf, pp, ho = [], 0, 0, 0
    for s in seeds:
        obs = env.reset(seed=s); R, done = 0.0, False
        while not done:
            obs, r, done, info = env.step(decide(env, obs)); R += r
            rlf += info["rlf"]; pp += info["pp"]; ho += info["ho"]
        rets.append(R)
    n = len(list(seeds)) if not hasattr(seeds, "__len__") else len(seeds)
    return float(np.mean(rets)), rlf / n, pp / n, ho / n


def ppo_decider(agent):
    return lambda e, obs: agent.act(obs, greedy=True)[0]


def policy_decider(pol_cls):
    """Wrap a handover Policy as an env action (target -> prepared HO for 'cho', 'hard' -> action N)."""
    cache = {}
    def f(e, obs):
        if e.link.serving < 0:
            return 0
        key = id(e.f)
        if key not in cache:
            cache.clear(); cache[key] = pol_cls(1)
        pol = cache[key]; pol.observe(e.f.t, e.feats, e.on)
        d = pol.decide(0, e.link.serving, e.S, e.sc.dt, e.ctx)
        if d is None:
            return e.link.serving
        return d.target if d.mode == "cho" else e.n
    return f

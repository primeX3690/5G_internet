# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Behaviour cloning + DAgger warm start (teacher = stateless risk-aware, anti-ping-pong heuristic)."""
from __future__ import annotations
import numpy as np
from .env import HandoverEnv
from .ppo import SetPPOAgent, softmax, Adam
from ..handover.policies import DWELL_S, PREV_PENALTY_DB
from ..handover.risk_model import RiskModel


def teacher_action(risk_model: RiskModel, env, alpha=10.0, hyst=6.0, hi=0.25) -> int:
    s = env.link.serving
    if s < 0:
        return 0
    risk = risk_model.predict(env.feats); ctx = env.ctx
    risky = risk[s] > hi
    if ctx["since"] < DWELL_S and not risky and env.S[s] > -6.0:
        return s
    eff = np.where(env.on, ctx["sf"] - alpha * risk, -1e9)
    if ctx["prev"] >= 0 and ctx["since"] < 10.0 and ctx["prev"] != s:
        eff[ctx["prev"]] -= PREV_PENALTY_DB
    c = int(np.argmax(eff))
    if c != s and eff[c] > eff[s] + hyst and ctx["sf"][c] > -6.0:
        return c if risky else env.n
    return s


def _returns(rw, gamma=0.99):
    g, ret = 0.0, np.zeros(len(rw))
    for t in reversed(range(len(rw))):
        g = rw[t] + gamma * g; ret[t] = g
    return ret


def rollout(env, risk, agent, beta, seed):
    obs = env.reset(seed=seed); done = False; rows, pool, ac, rw = [], [], [], []
    while not done:
        ta = teacher_action(risk, env)
        a = ta if (agent is None or env.link.serving < 0 or agent.rng.random() < beta) else agent.act(obs, greedy=True)[0]
        rows.append(obs[0]); pool.append(obs[1]); ac.append(ta)
        obs, r, done, _ = env.step(a); rw.append(r)
    return rows, pool, ac, _returns(rw)


def pretrain(agent: SetPPOAgent, data: dict, epochs=25, mb=256, lr=1e-3):
    """data: N -> dict(rows, pool, act, ret). Alternates minibatches across fleet sizes."""
    opt = Adam(agent.score.params() + agent.hard.params() + agent.vf.params(), lr=lr)
    for e in range(epochs):
        loss, cnt = 0.0, 0
        batches = []
        for N, d in data.items():
            idx = agent.rng.permutation(len(d["act"]))
            batches += [(N, idx[s:s + mb]) for s in range(0, len(idx), mb)]
        for k in agent.rng.permutation(len(batches)):
            N, j = batches[k]; d = data[N]
            lg = agent.logits(d["rows"][j], d["pool"][j], cache=True); p = softmax(lg)
            oh = np.zeros_like(p); oh[np.arange(len(j)), d["act"][j]] = 1.0
            dl = (p - oh) / len(j)
            g = agent.score.backward(dl[:, :N].reshape(-1, 1)) + agent.hard.backward(dl[:, N:])
            v = agent.value_b(d["pool"][j], cache=True)
            g += agent.vf.backward((((v - d["ret"][j]) / (d["ret"].std() + 1e-6)) / len(j))[:, None])
            opt.step(g, max_norm=5.0)
            loss += -np.log(p[np.arange(len(j)), d["act"][j]] + 1e-12).sum(); cnt += len(j)
        if e % 10 == 0 or e == epochs - 1:
            print(f"bc epoch {e:2d} CE {loss / cnt:.3f}", flush=True)


def dagger(agent: SetPPOAgent, risk, Ns=(3, 4, 5, 6, 8), iters=3, eps0=16, eps_it=8, beta0=0.5, seed0=300, epochs=20):
    envs = {N: HandoverEnv(n_drones=N) for N in Ns}; data = {}

    def add(N, rows, pool, ac, ret):
        d = data.setdefault(N, dict(rows=[], pool=[], act=[], ret=[]))
        d["rows"] += rows; d["pool"] += pool; d["act"] += ac; d["ret"] += list(ret)

    def arr():
        return {N: dict(rows=np.array(d["rows"], dtype=np.float64), pool=np.array(d["pool"], dtype=np.float64),
                        act=np.array(d["act"]), ret=np.array(d["ret"])) for N, d in data.items()}
    for N in Ns:
        for k in range(eps0):
            add(N, *rollout(envs[N], risk, None, 1.0, seed0 + 100 * N + k))
    pretrain(agent, arr(), epochs=epochs)
    for it in range(1, iters + 1):
        beta = beta0 * 0.5 ** (it - 1)
        for N in Ns:
            for k in range(eps_it):
                add(N, *rollout(envs[N], risk, agent, beta, seed0 + 5000 * it + 100 * N + k))
        print(f"dagger iter {it}: samples {sum(len(d['act']) for d in data.values())}", flush=True)
        pretrain(agent, arr(), epochs=epochs)
    return agent

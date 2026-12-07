# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""PPO (clip) + GAE with a permutation-invariant actor-critic for a VARIABLE number of drones. Pure NumPy (CPU)."""
from __future__ import annotations
import time
import numpy as np
from .obs import ROW, POOL, hard_in


class MLP:
    def __init__(self, sizes, rng, out_gain=1.0):
        self.W, self.b = [], []
        for i in range(len(sizes) - 1):
            g = out_gain if i == len(sizes) - 2 else np.sqrt(2.0)
            self.W.append(rng.normal(size=(sizes[i], sizes[i + 1])) / np.sqrt(sizes[i]) * g); self.b.append(np.zeros(sizes[i + 1]))

    def params(self):
        return self.W + self.b

    def forward(self, x, cache=False):
        h = x; acts = [x]
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            z = h @ W + b
            h = np.tanh(z) if i < len(self.W) - 1 else z
            acts.append(h)
        if cache:
            self.acts = acts
        return h

    def backward(self, dz):
        gW, gb = [None] * len(self.W), [None] * len(self.W)
        for i in reversed(range(len(self.W))):
            gW[i], gb[i] = self.acts[i].T @ dz, dz.sum(0)
            if i > 0:
                dz = (dz @ self.W[i].T) * (1 - self.acts[i] ** 2)
        return gW + gb


class Adam:
    def __init__(self, params, lr=3e-4):
        self.p, self.lr, self.t = params, lr, 0
        self.m = [np.zeros_like(x) for x in params]; self.v = [np.zeros_like(x) for x in params]

    def step(self, grads, max_norm=0.5):
        gn = np.sqrt(sum((g**2).sum() for g in grads))
        if gn > max_norm:
            grads = [g * max_norm / gn for g in grads]
        self.t += 1
        for i, g in enumerate(grads):
            self.m[i] = 0.9 * self.m[i] + 0.1 * g; self.v[i] = 0.999 * self.v[i] + 0.001 * g * g
            self.p[i] -= self.lr * (self.m[i] / (1 - 0.9**self.t)) / (np.sqrt(self.v[i] / (1 - 0.999**self.t)) + 1e-8)


def softmax(z):
    z = z - z.max(-1, keepdims=True); e = np.exp(z)
    return e / e.sum(-1, keepdims=True)


class SetPPOAgent:
    """score MLP (shared across drones) -> N logits; hard-HO head on pooled features; value MLP on pooled features."""
    H1, H2 = 64, 32

    def __init__(self, hidden=64, seed=0, lr=3e-4):
        r = np.random.default_rng(seed); self.rng = r; self.hidden = hidden
        self.score = MLP([ROW, hidden, hidden, 1], r, out_gain=0.01)
        self.hard = MLP([ROW, self.H2, 1], r, out_gain=0.01)
        self.vf = MLP([POOL, hidden, hidden, 1], r, out_gain=1.0)
        self.opt = Adam(self.score.params() + self.hard.params() + self.vf.params(), lr)
        self.c_ent = 0.01

    def logits(self, rows, pool, cache=False):
        B, N, _ = rows.shape
        sc = self.score.forward(rows.reshape(B * N, ROW), cache).reshape(B, N)
        return np.concatenate([sc, self.hard.forward(hard_in(pool), cache)], axis=1)

    def value_b(self, pool, cache=False):
        return self.vf.forward(pool, cache)[:, 0]

    def act(self, obs, greedy=False):
        rows, pool = obs
        p = softmax(self.logits(rows[None].astype(np.float64), pool[None].astype(np.float64))[0])
        a = int(np.argmax(p)) if greedy else int(self.rng.choice(len(p), p=p))
        return a, float(np.log(p[a] + 1e-12)), float(self.value_b(pool[None].astype(np.float64))[0])

    def value(self, obs):
        return float(self.value_b(obs[1][None].astype(np.float64))[0])

    def update(self, B, epochs=6, mb=256, clip=0.2, c_v=0.5):
        n = len(B["act"]); N = B["rows"].shape[1]; stats = (0.0, 0.0)
        for _ in range(epochs):
            idx = self.rng.permutation(n)
            for s in range(0, n, mb):
                j = idx[s:s + mb]; a = B["act"][j]; adv = B["adv"][j]; adv = (adv - adv.mean()) / (adv.std() + 1e-8)
                lg = self.logits(B["rows"][j], B["pool"][j], cache=True); p = softmax(lg)
                ratio = np.exp(np.log(p[np.arange(len(j)), a] + 1e-12) - B["logp"][j])
                active = ((adv >= 0) & (ratio < 1 + clip)) | ((adv < 0) & (ratio > 1 - clip))
                oh = np.zeros_like(p); oh[np.arange(len(j)), a] = 1.0
                dl = (-(ratio * adv * active)[:, None] * (oh - p)) / len(j)
                lp_all = np.log(p + 1e-12); H = -(p * lp_all).sum(1, keepdims=True)
                dl += self.c_ent * p * (lp_all + H) / len(j)
                g = self.score.backward(dl[:, :N].reshape(-1, 1)) + self.hard.backward(dl[:, N:])
                v = self.value_b(B["pool"][j], cache=True)
                g += self.vf.backward((c_v * (v - B["ret"][j]) / len(j))[:, None])
                self.opt.step(g)
            stats = (float(H.mean()), float(np.mean(np.abs(ratio - 1))))
        return stats

    def save(self, path):
        d = {}
        for tag, m in (("sc", self.score), ("hd", self.hard), ("vf", self.vf)):
            for i, (W, b) in enumerate(zip(m.W, m.b)):
                d[f"{tag}_W{i}"], d[f"{tag}_b{i}"] = W, b
        np.savez(path, **d)

    @classmethod
    def load(cls, path):
        z = np.load(path); a = cls(hidden=z["sc_W0"].shape[1])
        for tag, m in (("sc", a.score), ("hd", a.hard), ("vf", a.vf)):
            for i in range(len(m.W)):
                m.W[i][...] = z[f"{tag}_W{i}"]; m.b[i][...] = z[f"{tag}_b{i}"]
        return a


def gae(rew, val, done, last_val, gamma=0.99, lam=0.95):
    T = len(rew); adv = np.zeros(T); g = 0.0
    for t in reversed(range(T)):
        nv = last_val if t == T - 1 else val[t + 1]
        nonterm = 1.0 - done[t]
        g = rew[t] + gamma * nv * nonterm - val[t] + gamma * lam * nonterm * g
        adv[t] = g
    return adv, adv + val


def train(make_env, agent: SetPPOAgent, Ns, total_steps=300_000, rollout=2048, log=print, gamma=0.99, on_update=None):
    """Each update uses one fleet size sampled from Ns (so a rollout batch has a fixed N)."""
    envs, steps, t0, upd, rets = {}, 0, time.time(), 0, []
    while steps < total_steps:
        N = int(agent.rng.choice(Ns)); env = envs.setdefault(N, make_env(N)); obs = env.reset()
        R_, P_, A_, LP, R, V, D, ep_ret = [], [], [], [], [], [], [], 0.0
        for _ in range(rollout):
            a, lp, v = agent.act(obs); nobs, r, done, _ = env.step(a)
            if done:
                r += gamma * agent.value(nobs)
            R_.append(obs[0]); P_.append(obs[1]); A_.append(a); LP.append(lp); R.append(r); V.append(v); D.append(float(done))
            ep_ret += r; obs = nobs; steps += 1
            if done:
                rets.append(ep_ret); ep_ret = 0.0; obs = env.reset()
        adv, ret = gae(np.array(R), np.array(V), np.array(D), agent.value(obs), gamma)
        B = dict(rows=np.array(R_, dtype=np.float64), pool=np.array(P_, dtype=np.float64), act=np.array(A_), logp=np.array(LP), adv=adv, ret=ret)
        H, dr = agent.update(B); upd += 1
        log(f"upd {upd:3d} N={N} steps {steps:7d} ep_ret(last5) {np.mean(rets[-5:]) if rets else float('nan'):8.1f} entropy {H:.2f} |dratio| {dr:.3f}")
        if on_update:
            on_update(upd, steps)
    return agent

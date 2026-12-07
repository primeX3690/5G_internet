# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Failure-risk predictor: P(drone goes offline within horizon | telemetry). Pure NumPy MLP."""
from __future__ import annotations
import numpy as np
from ..sim.fleet import Fleet, Scenario, N_FEAT

HORIZON_S = 15.0


def _sig(z):
    return 1.0 / (1.0 + np.exp(-np.clip(z, -30, 30)))


class RiskModel:
    def __init__(self, n_in=N_FEAT, hidden=16, seed=0):
        r = np.random.default_rng(seed)
        self.W1 = r.normal(0, 0.5, (n_in, hidden)); self.b1 = np.zeros(hidden)
        self.W2 = r.normal(0, 0.5, (hidden, 1)); self.b2 = np.zeros(1)
        self.mu = np.zeros(n_in); self.sd = np.ones(n_in)

    def predict(self, X: np.ndarray) -> np.ndarray:
        X = np.atleast_2d(X)
        h = np.tanh(((X - self.mu) / self.sd) @ self.W1 + self.b1)
        return _sig(h @ self.W2 + self.b2).ravel()

    def fit(self, X, y, epochs=400, lr=0.02, pos_weight=4.0, seed=0):
        self.mu, self.sd = X.mean(0), X.std(0) + 1e-6
        Z = (X - self.mu) / self.sd
        P = [self.W1, self.b1, self.W2, self.b2]
        m = [np.zeros_like(p) for p in P]; v = [np.zeros_like(p) for p in P]
        w = np.where(y > 0.5, pos_weight, 1.0)[:, None]; y = y[:, None]
        for e in range(1, epochs + 1):
            h = np.tanh(Z @ self.W1 + self.b1)
            p = _sig(h @ self.W2 + self.b2)
            dz2 = w * (p - y) / len(Z)
            gW2 = h.T @ dz2; gb2 = dz2.sum(0)
            dh = (dz2 @ self.W2.T) * (1 - h**2)
            gW1 = Z.T @ dh; gb1 = dh.sum(0)
            for i, g in enumerate([gW1, gb1, gW2, gb2]):
                m[i] = 0.9 * m[i] + 0.1 * g; v[i] = 0.999 * v[i] + 0.001 * g * g
                P[i] -= lr * (m[i] / (1 - 0.9**e)) / (np.sqrt(v[i] / (1 - 0.999**e)) + 1e-8)
        return self

    def save(self, path):
        np.savez(path, W1=self.W1, b1=self.b1, W2=self.W2, b2=self.b2, mu=self.mu, sd=self.sd)

    @classmethod
    def load(cls, path):
        z = np.load(path); m = cls(z["W1"].shape[0], z["W1"].shape[1])
        m.W1, m.b1, m.W2, m.b2, m.mu, m.sd = (z[k] for k in ("W1", "b1", "W2", "b2", "mu", "sd"))
        return m


def auc(y, s):
    order = np.argsort(s); ranks = np.empty(len(s)); ranks[order] = np.arange(1, len(s) + 1)
    n1 = y.sum(); n0 = len(y) - n1
    return float((ranks[y > 0.5].sum() - n1 * (n1 + 1) / 2) / (n0 * n1)) if n1 and n0 else float("nan")


def collect_dataset(seeds, sc: Scenario | None = None, stride=2):
    sc = sc or Scenario()
    X, T, OFF = [], [], []
    for sd in seeds:
        f = Fleet(sc, sd)
        rows = []
        for _ in range(int(sc.horizon_s / sc.dt)):
            f.step()
            if int(round(f.t / sc.dt)) % stride == 0:
                for k, d in enumerate(f.drones):
                    if d.online:
                        rows.append((k, f.t, d.features(), id(d)))
        # label: did *that drone instance* go offline within HORIZON after the sample?
        off = {}
        for ev_t, k, _ in f.events:
            off.setdefault(k, []).append(ev_t)
        for k, t, x, _ in rows:
            nxt = [e for e in off.get(k, []) if e >= t]
            X.append(x); T.append(min(nxt) - t if nxt else 1e9)
    X = np.array(X); T = np.array(T)
    return X, (T <= HORIZON_S).astype(float)


def train_default(path=None, n_train=16, n_val=4, seed0=1000, verbose=True):
    Xt, yt = collect_dataset(range(seed0, seed0 + n_train))
    Xv, yv = collect_dataset(range(seed0 + 500, seed0 + 500 + n_val))
    m = RiskModel().fit(Xt, yt)
    if verbose:
        print(f"train rows={len(yt)} pos={yt.mean():.3%} | val AUC={auc(yv, m.predict(Xv)):.3f}")
    if path:
        m.save(path)
    return m, auc(yv, m.predict(Xv))

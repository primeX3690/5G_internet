# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Handover policies. All share one interface so they can run in sim or behind the API.

decide(u, serving, sinr_row, dt, ctx) -> Decision | None
ctx = dict(sf=L3-filtered SINR per drone, prev=previously-serving drone, since=seconds since last HO, t=time)
"""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from .risk_model import RiskModel

MIN_SINR_DB = -6.0
DWELL_S = 4.0            # anti-ping-pong: minimum time on a drone before a *signal-driven* HO
PREV_PENALTY_DB = 3.0    # anti-ping-pong: extra margin to return to the drone we just left
PREV_WINDOW_S = 10.0


@dataclass(frozen=True)
class Decision:
    target: int
    mode: str  # "hard" (break-before-make) | "cho" (conditional/make-before-break, prepared target)


class Policy:
    name = "base"

    def __init__(self, n_ues: int):
        self.cnt = np.zeros(n_ues)

    def observe(self, t, feats: np.ndarray, online: np.ndarray): ...

    def decide(self, u: int, serving: int, sinr_row: np.ndarray, dt: float, ctx: dict | None = None) -> Decision | None:
        raise NotImplementedError

    def _a3(self, u, serving, metric, sinr_row, dt, hyst, ttt, mode):
        cand = int(np.argmax(metric))
        if cand != serving and metric[cand] > metric[serving] + hyst and sinr_row[cand] > MIN_SINR_DB:
            self.cnt[u] += dt
            if self.cnt[u] >= ttt:
                self.cnt[u] = 0
                return Decision(cand, mode)
        else:
            self.cnt[u] = 0
        return None


def pp_adjust(metric, serving, ctx):
    """Anti-ping-pong shaping: penalise the drone we just left."""
    m = metric.copy()
    if ctx and ctx.get("prev", -1) >= 0 and ctx["since"] < PREV_WINDOW_S and ctx["prev"] != serving:
        m[ctx["prev"]] -= PREV_PENALTY_DB
    return m


class A3Baseline(Policy):
    """Standard reactive event-A3 (3 dB hysteresis, 1 s TTT), raw SINR. Knows nothing about drone health."""
    name = "a3"

    def decide(self, u, serving, sinr_row, dt, ctx=None):
        return self._a3(u, serving, sinr_row, sinr_row, dt, hyst=3.0, ttt=1.0, mode="hard")


class A3AntiPP(Policy):
    """A3 + full anti-ping-pong stack: L3-filtered SINR, minimum dwell time, penalty for returning to previous drone."""
    name = "a3+pp"

    def decide(self, u, serving, sinr_row, dt, ctx=None):
        sf = ctx["sf"] if ctx else sinr_row
        if ctx and ctx["since"] < DWELL_S and sinr_row[serving] > MIN_SINR_DB:
            self.cnt[u] = 0
            return None
        return self._a3(u, serving, pp_adjust(sf, serving, ctx), sinr_row, dt, hyst=3.0, ttt=1.0, mode="hard")


class RuleBattery(Policy):
    """Hand-tuned baseline: A3 + hard thresholds on SoC / health telemetry."""
    name = "rule"

    def observe(self, t, feats, online):
        self.bad = (feats[:, 0] < 0.22) | (feats[:, 2] < 0.75)

    def decide(self, u, serving, sinr_row, dt, ctx=None):
        if self.bad[serving]:
            m = np.where(self.bad, -1e9, sinr_row)
            cand = int(np.argmax(m))
            if cand != serving and sinr_row[cand] > MIN_SINR_DB:
                return Decision(cand, "cho")
        metric = np.where(self.bad, sinr_row - 30.0, sinr_row)   # never hand back to a flagged drone
        return self._a3(u, serving, metric, sinr_row, dt, hyst=3.0, ttt=1.0, mode="hard")


class AIRisk(Policy):
    """Risk-aware handover: A3 on a risk-penalised metric; proactive make-before-break when risk is high.
    anti_pp=True adds L3 filtering, dwell time and previous-drone penalty (risk-driven HOs bypass the dwell)."""
    name = "ai"

    def __init__(self, n_ues, model: RiskModel, alpha_db=10.0, risk_hi=0.25, anti_pp=False):
        super().__init__(n_ues)
        self.model, self.alpha, self.hi, self.anti_pp = model, alpha_db, risk_hi, anti_pp
        self.risk = None
        if anti_pp:
            self.name = "ai+pp"

    def observe(self, t, feats, online):
        self.risk = self.model.predict(feats)

    def decide(self, u, serving, sinr_row, dt, ctx=None):
        risky = self.risk[serving] > self.hi
        base = ctx["sf"] if (self.anti_pp and ctx) else sinr_row
        if self.anti_pp and ctx and ctx["since"] < DWELL_S and not risky and sinr_row[serving] > MIN_SINR_DB:
            self.cnt[u] = 0
            return None
        eff = base - self.alpha * self.risk
        if self.anti_pp:
            eff = pp_adjust(eff, serving, ctx)
        mode = "cho" if risky else "hard"
        return self._a3(u, serving, eff, sinr_row, dt, hyst=3.0, ttt=0.0 if mode == "cho" else 1.0, mode=mode)

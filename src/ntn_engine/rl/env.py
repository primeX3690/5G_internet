# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Gymnasium-style single-UE handover environment on the fleet digital twin (no gym dependency). Variable fleet size."""
from __future__ import annotations
from dataclasses import replace
import numpy as np
from ..sim.fleet import Fleet, Scenario
from ..sim.ue import UeLink
from ..handover.policies import Decision, MIN_SINR_DB
from .obs import build_obs, n_actions

R_OUTAGE, R_RLF, R_HO, R_PP = 1.0, 10.0, 0.3, 2.0


def action_to_decision(a: int, serving: int, sinr_row, online) -> Decision | None:
    """sinr_row should be the L3-filtered SINR (target choice must not chase noise)."""
    n = len(sinr_row)
    if a < n:
        return None if a == serving else Decision(int(a), "cho")
    m = np.where(online, sinr_row, -1e9).copy(); m[serving] = -1e9
    j = int(np.argmax(m))
    return Decision(j, "hard") if m[j] > MIN_SINR_DB else None


class HandoverEnv:
    def __init__(self, sc: Scenario | None = None, n_drones: int | None = None, episode_s: float = 300.0):
        base = sc or Scenario()
        self.sc = replace(base, n_ues=1, horizon_s=episode_s, n_drones=n_drones or base.n_drones)
        self.n = self.sc.n_drones
        self.n_actions = n_actions(self.n)
        self.max_steps = int(episode_s / self.sc.dt)
        self._seed = 0

    def _look(self):
        self.S, self.on = self.f.sinr_db()[0], self.f.online
        self.feats = self.f.telemetry()
        self.pre = self.link.pre(self.f.t, self.S, self.on)
        self.ctx = self.link.ctx(self.f.t)

    def _obs(self):
        return build_obs(self.S, self.feats, self.on, self.link.serving, self.ctx)

    def reset(self, seed: int | None = None):
        self._seed = self._seed + 1 if seed is None else seed
        self.f = Fleet(self.sc, self._seed); self.f.step()
        self.link = UeLink(int(np.argmax(self.f.sinr_db()[0]))); self.k = 0
        self._look()
        return self._obs()

    def step(self, a: int):
        o = self.pre
        rew = -R_RLF * o.rlf
        if o.connected:
            dec = action_to_decision(int(a), self.link.serving, self.ctx["sf"], self.on)
            o = self.link.apply(self.f.t, dec, self.on, o)
            o = self.link.account(self.f.t, self.S, o)
            rew -= R_HO * o.ho + R_PP * o.pingpong
        rew -= R_OUTAGE * float(o.outage)
        self.f.step(); self.k += 1
        self._look()
        return self._obs(), rew, self.k >= self.max_steps, {"rlf": o.rlf, "ho": o.ho, "pp": o.pingpong, "outage": o.outage}

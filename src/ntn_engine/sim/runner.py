# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""UE-level network simulation + KPI accounting for a given handover policy."""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from .fleet import Fleet, Scenario
from .ue import UeLink


@dataclass
class KPIs:
    outage_frac: float = 0.0
    out_fail_frac: float = 0.0   # outage from RLF re-establishment + HO interruption (what handover controls)
    rlf: int = 0
    handovers: int = 0
    ping_pong: int = 0
    ho_per_ue_min: float = 0.0
    drone_losses: int = 0

    def row(self):
        return (self.outage_frac * 100, self.out_fail_frac * 100, self.rlf, self.handovers, self.ping_pong,
                self.ho_per_ue_min, self.drone_losses)


def run_episode(policy_factory, sc: Scenario, seed: int) -> KPIs:
    f = Fleet(sc, seed); n = sc.n_ues; pol = policy_factory(n)
    f.step()
    ues = [UeLink(int(s)) for s in np.argmax(f.sinr_db(), axis=1)]
    k = KPIs(); outage = out_fail = 0.0
    for _ in range(int(sc.horizon_s / sc.dt)):
        f.step(); t = f.t
        S, on = f.sinr_db(), f.online
        pol.observe(t, f.telemetry(), on)
        for u in range(n):
            link = ues[u]
            o = link.pre(t, S[u], on)
            k.rlf += o.rlf
            if not o.connected:
                outage += sc.dt; out_fail += sc.dt; continue
            o = link.apply(t, pol.decide(u, link.serving, S[u], sc.dt, link.ctx(t)), on, o)
            o = link.account(t, S[u], o)
            k.handovers += o.ho; k.ping_pong += o.pingpong
            outage += sc.dt * o.outage; out_fail += sc.dt * o.fail_outage
    k.outage_frac = outage / (n * sc.horizon_s); k.out_fail_frac = out_fail / (n * sc.horizon_s)
    k.ho_per_ue_min = k.handovers / n / (sc.horizon_s / 60.0); k.drone_losses = len(f.events)
    return k


def aggregate(factory, sc, seeds):
    ks = [run_episode(factory, sc, s) for s in seeds]
    return np.mean([k.row() for k in ks], axis=0), np.std([k.outage_frac * 100 for k in ks])

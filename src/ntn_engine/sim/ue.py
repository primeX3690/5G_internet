# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Per-UE RRC-like state machine shared by the batch runner and the RL environment."""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from ..handover.policies import Decision, MIN_SINR_DB

PREP_S, HARD_INT_S, CHO_INT_S, REEST_S = 1.0, 0.15, 0.02, 1.5
SF_ALPHA = 0.3            # 3GPP-style L3 filter, k ~ 4 -> a = 1/2^(k/4) ~ 0.5; 0.3 is slightly heavier


@dataclass
class StepOut:
    connected: bool = True
    rlf: int = 0
    ho: int = 0
    pingpong: int = 0
    outage: bool = False
    fail_outage: bool = False


class UeLink:
    def __init__(self, serving: int = -1):
        self.serving, self.busy_until, self.reest_until = serving, 0.0, 0.0
        self.prep_tgt, self.prep_ready, self.prev, self.last_ho = -1, 0.0, -1, -1e9
        self.sf = None            # L3-filtered SINR per drone (EMA, alpha=SF_ALPHA)

    def _filter(self, S_row):
        if self.sf is None:
            self.sf = S_row.copy()
        else:
            self.sf = np.where((S_row < -100.0) | (self.sf < -100.0), S_row, (1 - SF_ALPHA) * self.sf + SF_ALPHA * S_row)

    def ctx(self, t) -> dict:
        return dict(sf=self.sf, prev=self.prev, since=t - self.last_ho, t=t)

    def pre(self, t, S_row, on) -> StepOut:
        """RLF detection + (re)attach. If not connected, outage is already accounted in the result."""
        o = StepOut()
        self._filter(S_row)
        if self.serving >= 0 and not on[self.serving]:
            o.rlf = 1; self.serving = -1; self.reest_until = t + REEST_S; self.prep_tgt = -1
        if self.serving < 0:
            if t >= self.reest_until and S_row.max() > MIN_SINR_DB:
                self.serving = int(S_row.argmax())
            o.connected, o.outage, o.fail_outage = False, True, True
        return o

    def apply(self, t, dec: Decision | None, on, o: StepOut) -> StepOut:
        if dec is not None and on[dec.target]:
            if dec.mode == "hard":
                execute, intr = True, HARD_INT_S
            else:
                if self.prep_tgt != dec.target:
                    self.prep_tgt, self.prep_ready = dec.target, t + PREP_S
                execute, intr = t >= self.prep_ready, CHO_INT_S
            if execute:
                if dec.target == self.prev and t - self.last_ho < 10.0:
                    o.pingpong = 1
                self.prev, self.serving = self.serving, dec.target
                self.busy_until, self.prep_tgt, self.last_ho, o.ho = t + intr, -1, t, 1
        elif dec is None:
            self.prep_tgt = -1
        return o

    def account(self, t, S_row, o: StepOut) -> StepOut:
        if t < self.busy_until:
            o.outage = o.fail_outage = True
        elif S_row[self.serving] < MIN_SINR_DB:
            o.outage = True
        return o

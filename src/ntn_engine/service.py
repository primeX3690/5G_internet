# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Transport-independent engine logic (used by gRPC; REST can reuse). Variable fleet size."""
from __future__ import annotations
import os
import numpy as np
from .geometry import LEOSatellite, lla_to_ecef, enu_matrix, look_angles
from .doppler import compute_compensation, k_offset_slots, residual_within_tolerance
from .handover.policies import AIRisk
from .handover.risk_model import RiskModel
from .rl.ppo import SetPPOAgent
from .rl.obs import build_obs
from .rl.env import action_to_decision

MAX_DRONES = 64


class EngineError(ValueError):
    pass


def compensate(req: dict) -> dict:
    ue = lla_to_ecef(*req["ue"]); ref = lla_to_ecef(*req["cell_ref"])
    if req["platform"] == "leo":
        sat = LEOSatellite(*req["leo"]); pos, vel = sat.pos_vel(req["t_s"]); nxt = sat.pos_vel(req["t_s"] + 1.0)
    else:
        lla, (e, n, u) = req["aerial_lla"], req["aerial_vel_enu"]
        pos = lla_to_ecef(*lla); vel = enu_matrix(lla[0], lla[1]).T @ np.array([e, n, u]); nxt = (pos + vel, vel)
    c = compute_compensation(req["fc_hz"], ue, pos, vel, ref, req["feeder_delay_s"], p_next=nxt)
    return dict(doppler_ue_hz=c.doppler_ue_hz, doppler_ref_hz=c.doppler_ref_hz, residual_doppler_hz=c.residual_doppler_hz,
                residual_ok=bool(residual_within_tolerance(c.residual_doppler_hz, req["scs_hz"])),
                delay_ue_s=c.delay_ue_s, ta_ue_specific_s=c.ta_ue_specific_s, ta_common_s=c.ta_common_s,
                ta_drift_s_per_s=c.ta_drift_s_per_s, differential_delay_s=c.differential_delay_s,
                k_offset_slots=k_offset_slots(c.ta_ue_specific_s), elevation_deg=look_angles(ue, pos)[1])


class HandoverService:
    def __init__(self, risk_path="models/risk_v0.npz", ppo_path="models/setppo_v1.npz"):
        self.risk = RiskModel.load(risk_path) if os.path.exists(risk_path) else None
        self.ppo = SetPPOAgent.load(ppo_path) if os.path.exists(ppo_path) else None
        self.n_drones = None                       # the set policy has no fixed fleet size
        self._ai: dict[int, AIRisk] = {}

    def decide(self, ue_id, serving, dt, drones, policy, prev=-1, since=1e9) -> dict:
        n = len(drones)
        if not (2 <= n <= MAX_DRONES) or not (0 <= serving < n) or [d["drone_id"] for d in drones] != list(range(n)):
            raise EngineError(f"drones must be dense (index==drone_id), 2..{MAX_DRONES}, serving in range")
        if any(len(d["features"]) != 6 for d in drones):
            raise EngineError("each drone needs 6 telemetry features")
        on = np.array([d["online"] for d in drones])
        raw = np.where(on, [d["sinr_db"] for d in drones], -200.0)
        filt = np.where(on, [d.get("sinr_filt_db", d["sinr_db"]) for d in drones], -200.0)
        feats = np.array([d["features"] for d in drones], dtype=float)
        ctx = dict(sf=filt, prev=int(prev), since=float(since))
        risk = self.risk.predict(feats) if self.risk else np.zeros(n)
        if policy == "ppo":
            if self.ppo is None:
                raise EngineError("PPO model unavailable")
            a, _, _ = self.ppo.act(build_obs(raw, feats, on, serving, ctx), greedy=True)
            d = action_to_decision(a, serving, filt, on)
            return dict(handover=d is not None, target=d.target if d else -1, mode=d.mode if d else "none",
                        risk=risk.tolist(), ppo_action=a, policy_used="ppo")
        if self.risk is None:
            raise EngineError("risk model unavailable")
        pol = self._ai.setdefault(n, AIRisk(10_000, self.risk, alpha_db=10.0, anti_pp=True))
        pol.observe(0.0, feats, on)
        d = pol.decide(ue_id % 10_000, serving, raw, dt, ctx)
        ok = d is not None and bool(on[d.target])
        return dict(handover=ok, target=d.target if ok else -1, mode=d.mode if ok else "none",
                    risk=risk.tolist(), ppo_action=-1, policy_used="ai_risk")

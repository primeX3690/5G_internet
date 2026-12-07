# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""External decision service (the "plugin / API layer"). Run: uvicorn ntn_engine.api.server:app"""
from __future__ import annotations
import os
import numpy as np
from fastapi import FastAPI, HTTPException
from .schemas import (CompensationRequest, CompensationResponse, HandoverRequest, HandoverResponse)
from ..geometry import LEOSatellite, lla_to_ecef, look_angles
from ..doppler import compute_compensation, k_offset_slots, residual_within_tolerance
from ..handover.policies import AIRisk
from ..handover.risk_model import RiskModel

MODEL_PATH = os.environ.get("NTN_RISK_MODEL", "models/risk_v0.npz")
app = FastAPI(title="PRIME NTN Engine", version="0.1.0")
_policies: dict[int, AIRisk] = {}
_model: RiskModel | None = None


def _get_model() -> RiskModel:
    global _model
    if _model is None:
        if not os.path.exists(MODEL_PATH):
            raise HTTPException(503, f"risk model not found at {MODEL_PATH}; run sim.evaluate --retrain")
        _model = RiskModel.load(MODEL_PATH)
    return _model


@app.get("/healthz")
def healthz():
    return {"ok": True}


@app.post("/v1/compensation", response_model=CompensationResponse)
def compensation(r: CompensationRequest):
    sat = LEOSatellite(r.orbit.altitude_m, r.orbit.inclination_deg, r.orbit.raan_deg, r.orbit.phase_deg)
    ue, ref = lla_to_ecef(r.ue.lat, r.ue.lon, r.ue.alt), lla_to_ecef(r.cell_ref.lat, r.cell_ref.lon, r.cell_ref.alt)
    pos, vel = sat.pos_vel(r.t_s)
    c = compute_compensation(r.fc_hz, ue, pos, vel, ref, r.feeder_delay_s, p_next=sat.pos_vel(r.t_s + 1.0))
    el = look_angles(ue, pos)[1]
    # worst-case UE-specific TA for K_offset sizing: use the UE's own value (caller sizes per cell edge)
    return CompensationResponse(
        doppler_ue_hz=c.doppler_ue_hz, doppler_ref_hz=c.doppler_ref_hz, residual_doppler_hz=c.residual_doppler_hz,
        residual_ok=residual_within_tolerance(c.residual_doppler_hz, r.scs_hz), delay_ue_s=c.delay_ue_s,
        ta_ue_specific_s=c.ta_ue_specific_s, ta_common_s=c.ta_common_s, ta_drift_s_per_s=c.ta_drift_s_per_s,
        differential_delay_s=c.differential_delay_s, k_offset_slots=k_offset_slots(c.ta_ue_specific_s),
        elevation_deg=el)


@app.post("/v1/handover/decide", response_model=HandoverResponse)
def decide(r: HandoverRequest):
    n = len(r.sinr_db)
    if len(r.telemetry) != n or not (0 <= r.serving < n):
        raise HTTPException(422, "telemetry/sinr length mismatch or serving out of range")
    feats = np.array([t.features for t in sorted(r.telemetry, key=lambda t: t.drone_id)])
    online = np.array([t.online for t in sorted(r.telemetry, key=lambda t: t.drone_id)])
    pol = _policies.setdefault(n, AIRisk(10_000, _get_model(), alpha_db=10.0))
    pol.observe(0.0, feats, online)
    sinr = np.where(online, np.array(r.sinr_db), -200.0)
    d = pol.decide(r.ue_id % 10_000, r.serving, sinr, r.dt_s)
    risk = [float(x) for x in pol.risk]
    if d is None or not online[d.target]:
        return HandoverResponse(handover=False, risk=risk)
    return HandoverResponse(handover=True, target=d.target, mode=d.mode, risk=risk)

# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
from __future__ import annotations
from pydantic import BaseModel, Field


class LLA(BaseModel):
    lat: float
    lon: float
    alt: float = 0.0


class LeoOrbit(BaseModel):
    altitude_m: float = 600e3
    inclination_deg: float = 53.0
    raan_deg: float = 0.0
    phase_deg: float = 0.0


class CompensationRequest(BaseModel):
    orbit: LeoOrbit
    t_s: float
    fc_hz: float = 2.0e9
    scs_hz: float = 15e3
    ue: LLA
    cell_ref: LLA
    feeder_delay_s: float = 0.0


class CompensationResponse(BaseModel):
    doppler_ue_hz: float
    doppler_ref_hz: float
    residual_doppler_hz: float
    residual_ok: bool
    delay_ue_s: float
    ta_ue_specific_s: float
    ta_common_s: float
    ta_drift_s_per_s: float
    differential_delay_s: float
    k_offset_slots: int
    elevation_deg: float


class DroneTelemetry(BaseModel):
    drone_id: int
    online: bool = True
    features: list[float] = Field(..., min_length=6, max_length=6,
                                  description="[soc, drain/min, health, health_slope, wind_mps, tte_norm]")


class HandoverRequest(BaseModel):
    ue_id: int
    serving: int
    sinr_db: list[float]
    telemetry: list[DroneTelemetry]
    dt_s: float = 0.5


class HandoverResponse(BaseModel):
    handover: bool
    target: int | None = None
    mode: str | None = None
    risk: list[float]

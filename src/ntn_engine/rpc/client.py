# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Typed Python SDK for the NTN Engine gRPC service.

    from ntn_engine.rpc.client import NtnClient, DroneState
    with NtnClient("127.0.0.1:50051") as c:
        d = c.decide(ue_id=1, serving=0, drones=[DroneState(0, True, 12.0, [0.8,.05,1,0,6,1]), ...], policy="ppo")
"""
from __future__ import annotations
from dataclasses import dataclass
from typing import Iterable, Iterator, Sequence
import grpc
from . import ntn_engine_pb2 as pb, ntn_engine_pb2_grpc as pbg

_POL = {"ai_risk": pb.POLICY_AI_RISK, "ppo": pb.POLICY_PPO}
_MODE = {pb.MODE_NONE: "none", pb.MODE_CONDITIONAL: "conditional", pb.MODE_HARD: "hard"}


@dataclass(frozen=True)
class DroneState:
    drone_id: int
    online: bool
    sinr_db: float
    features: Sequence[float]   # [soc, drain/min, health, health_slope, wind_mps, tte_norm]
    sinr_filt_db: float | None = None   # L3-filtered SINR (anti-ping-pong); defaults to sinr_db server-side


@dataclass(frozen=True)
class Decision:
    handover: bool
    target: int | None
    mode: str
    risk: list[float]
    ppo_action: int
    policy: str


def _req(ue_id, serving, drones, policy, dt_s, prev=None, since_ho_s=None) -> pb.HandoverRequest:
    kw = {}
    if prev is not None: kw["prev_serving"] = prev
    if since_ho_s is not None: kw["since_ho_s"] = since_ho_s
    return pb.HandoverRequest(ue_id=ue_id, serving=serving, dt_s=dt_s, policy=_POL[policy], **kw,
                              drones=[pb.DroneState(drone_id=d.drone_id, online=d.online, sinr_db=d.sinr_db, features=list(d.features),
                                                    **({"sinr_filt_db": d.sinr_filt_db} if d.sinr_filt_db is not None else {})) for d in drones])


def _dec(m: pb.HandoverDecision) -> Decision:
    return Decision(m.handover, m.target if m.handover else None, _MODE[m.mode], list(m.risk), m.ppo_action,
                    "ppo" if m.policy_used == pb.POLICY_PPO else "ai_risk")


class NtnClient:
    """Secure by default: pass ca_cert for TLS, add client_cert/client_key for mutual TLS, token for bearer auth.
    A token is never sent over a plaintext channel unless allow_insecure_token=True (tests only)."""

    def __init__(self, target: str, *, ca_cert: bytes | None = None, client_cert: bytes | None = None,
                 client_key: bytes | None = None, token: str | None = None, timeout_s: float = 2.0,
                 allow_insecure_token: bool = False, server_name: str | None = None):
        if ca_cert is not None:
            creds = grpc.ssl_channel_credentials(root_certificates=ca_cert, private_key=client_key, certificate_chain=client_cert)
            opts = [("grpc.ssl_target_name_override", server_name)] if server_name else []
            self._ch = grpc.secure_channel(target, creds, options=opts)
        else:
            if token and not allow_insecure_token:
                raise ValueError("refusing to send a token over a plaintext channel; pass ca_cert for TLS")
            self._ch = grpc.insecure_channel(target)
        self._stub, self._t = pbg.NtnEngineStub(self._ch), timeout_s
        self._md = (("authorization", f"Bearer {token}"),) if token else None

    def __enter__(self): return self
    def __exit__(self, *a): self.close()
    def close(self): self._ch.close()

    def health(self) -> pb.HealthResponse:
        return self._stub.Health(pb.HealthRequest(), timeout=self._t, metadata=self._md)

    def compensation_aerial(self, ue, cell_ref, platform_lla, vel_enu, fc_hz=3.5e9, scs_hz=30e3) -> pb.CompensationResponse:
        L = lambda x: pb.Lla(lat_deg=x[0], lon_deg=x[1], alt_m=x[2] if len(x) > 2 else 0.0)
        return self._stub.GetCompensation(pb.CompensationRequest(
            aerial=pb.AerialPlatform(position=L(platform_lla), vel_east_mps=vel_enu[0], vel_north_mps=vel_enu[1], vel_up_mps=vel_enu[2]),
            fc_hz=fc_hz, scs_hz=scs_hz, ue=L(ue), cell_ref=L(cell_ref)), timeout=self._t, metadata=self._md)

    def compensation_leo(self, ue, cell_ref, t_s, altitude_m=600e3, inclination_deg=53.0, raan_deg=0.0, phase_deg=0.0,
                         fc_hz=2.0e9, scs_hz=15e3, feeder_delay_s=0.0) -> pb.CompensationResponse:
        L = lambda x: pb.Lla(lat_deg=x[0], lon_deg=x[1], alt_m=x[2] if len(x) > 2 else 0.0)
        return self._stub.GetCompensation(pb.CompensationRequest(
            leo=pb.LeoOrbit(altitude_m=altitude_m, inclination_deg=inclination_deg, raan_deg=raan_deg, phase_deg=phase_deg),
            t_s=t_s, fc_hz=fc_hz, scs_hz=scs_hz, ue=L(ue), cell_ref=L(cell_ref), feeder_delay_s=feeder_delay_s), timeout=self._t, metadata=self._md)

    def decide(self, ue_id: int, serving: int, drones: Sequence[DroneState], policy="ppo", dt_s=0.5,
               prev_serving: int | None = None, since_ho_s: float | None = None) -> Decision:
        return _dec(self._stub.DecideHandover(_req(ue_id, serving, drones, policy, dt_s, prev_serving, since_ho_s),
                                              timeout=self._t, metadata=self._md))

    def stream(self, requests: Iterable[tuple[int, int, Sequence[DroneState]]], policy="ppo", dt_s=0.5) -> Iterator[Decision]:
        gen = (_req(u, s, d, policy, dt_s) for u, s, d in requests)
        for m in self._stub.StreamHandover(gen, metadata=self._md):
            yield _dec(m)

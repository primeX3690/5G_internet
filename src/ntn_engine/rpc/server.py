# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""gRPC server.
   lab:  python -m ntn_engine.rpc.server --port 50051 --insecure
   prod: python -m ntn_engine.rpc.server --port 50051 --cert certs/server.pem --key certs/server.key \
             [--client-ca certs/ca.pem]  (mutual TLS)  --tokens tokens.json   (SHA-256 digests, scopes, expiry, rate limit)"""
from __future__ import annotations
import argparse
from concurrent import futures
import grpc
from . import ntn_engine_pb2 as pb, ntn_engine_pb2_grpc as pbg
from .. import __version__
from ..service import HandoverService, EngineError, compensate
from .security import AuthInterceptor, TlsConfig, TokenStore

_POL = {pb.POLICY_UNSPECIFIED: "ai_risk", pb.POLICY_AI_RISK: "ai_risk", pb.POLICY_PPO: "ppo"}
_MODE = {"none": pb.MODE_NONE, "cho": pb.MODE_CONDITIONAL, "hard": pb.MODE_HARD}
_POLOUT = {"ai_risk": pb.POLICY_AI_RISK, "ppo": pb.POLICY_PPO}


class NtnEngineServicer(pbg.NtnEngineServicer):
    def __init__(self, svc: HandoverService | None = None):
        self.svc = svc or HandoverService()

    def Health(self, request, context):
        return pb.HealthResponse(ok=True, version=__version__, ppo_loaded=self.svc.ppo is not None,
                                 risk_loaded=self.svc.risk is not None, n_drones=self.svc.n_drones or 0)

    def GetCompensation(self, r, context):
        lla = lambda m: (m.lat_deg, m.lon_deg, m.alt_m)
        req = dict(ue=lla(r.ue), cell_ref=lla(r.cell_ref), t_s=r.t_s, fc_hz=r.fc_hz or 3.5e9, scs_hz=r.scs_hz or 30e3,
                   feeder_delay_s=r.feeder_delay_s)
        which = r.WhichOneof("platform")
        if which == "leo":
            req.update(platform="leo", leo=(r.leo.altitude_m, r.leo.inclination_deg, r.leo.raan_deg, r.leo.phase_deg))
        elif which == "aerial":
            a = r.aerial
            req.update(platform="aerial", aerial_lla=lla(a.position), aerial_vel_enu=(a.vel_east_mps, a.vel_north_mps, a.vel_up_mps))
        else:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, "platform (leo|aerial) required")
        return pb.CompensationResponse(**compensate(req))

    def _decide(self, r, context):
        drones = [dict(drone_id=d.drone_id, online=d.online, sinr_db=d.sinr_db, features=list(d.features)) for d in r.drones]
        for m, d in zip(r.drones, drones):
            if m.HasField("sinr_filt_db"):
                d["sinr_filt_db"] = m.sinr_filt_db
        prev = r.prev_serving if r.HasField("prev_serving") else -1
        since = r.since_ho_s if r.HasField("since_ho_s") else 1e9
        try:
            o = self.svc.decide(r.ue_id, r.serving, r.dt_s or 0.5, drones, _POL[r.policy], prev, since)
        except EngineError as e:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, str(e))
        return pb.HandoverDecision(handover=o["handover"], target=o["target"], mode=_MODE[o["mode"]], risk=o["risk"],
                                   ppo_action=o["ppo_action"], policy_used=_POLOUT[o["policy_used"]])

    def DecideHandover(self, r, context):
        return self._decide(r, context)

    def StreamHandover(self, request_iterator, context):
        for r in request_iterator:
            yield self._decide(r, context)


class RanControlServicer(pbg.NtnRanControlServicer):
    def __init__(self, broker):
        self.broker = broker

    def StreamRanCommands(self, request, context):
        import queue
        q = self.broker.subscribe()
        try:
            context.send_initial_metadata(())          # lets clients know the subscription is live
            while context.is_active():
                try:
                    m = q.get(timeout=0.2)
                except queue.Empty:
                    continue
                if request.ue_id and m.get("ue_id") != request.ue_id:
                    continue
                base = dict(ue_id=m.get("ue_id", 0), t_unix=m.get("t_unix", 0.0))
                if m["type"] == "doppler":
                    yield pb.RanCommand(cell_id=m["cell_id"], doppler=pb.DopplerPrecomp(
                        doppler_hz=m["doppler_hz"], precomp_hz=m["precomp_hz"], rate_hz_s=m["rate_hz_s"],
                        ta_ue_ms=m["ta_ue_ms"], k_offset_slots=m["k_offset"]), **base)
                elif m["type"] == "handover":
                    yield pb.RanCommand(cell_id=m["target_cell"], handover=pb.HandoverCommand(
                        target_cell_id=m["target_cell"], conditional=m["conditional"]), **base)
        finally:
            self.broker.unsubscribe(q)


def build_server(port=0, svc=None, max_workers=4, tls: TlsConfig | None = None, tokens: TokenStore | None = None,
                 allow_insecure_auth=False, host="127.0.0.1", public_methods=frozenset(), ran_broker=None):
    """tls=None => plaintext (lab only). Tokens over plaintext are refused unless allow_insecure_auth (tests only)."""
    if tokens is not None and tls is None and not allow_insecure_auth:
        raise ValueError("refusing to accept bearer tokens over a plaintext channel; configure TLS")
    interceptors = [AuthInterceptor(tokens, frozenset(public_methods))] if tokens is not None else []
    s = grpc.server(futures.ThreadPoolExecutor(max_workers=max_workers), interceptors=interceptors,
                    options=[("grpc.max_receive_message_length", 1 << 20)])
    pbg.add_NtnEngineServicer_to_server(NtnEngineServicer(svc), s)
    if ran_broker is not None:              # each open stream occupies one worker thread
        pbg.add_NtnRanControlServicer_to_server(RanControlServicer(ran_broker), s)
    p = s.add_secure_port(f"{host}:{port}", tls.server_credentials()) if tls else s.add_insecure_port(f"{host}:{port}")
    return s, p


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--port", type=int, default=50051); ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--cert"); ap.add_argument("--key"); ap.add_argument("--client-ca"); ap.add_argument("--tokens")
    ap.add_argument("--insecure", action="store_true", help="plaintext, no auth (lab only)")
    a = ap.parse_args()
    if not a.insecure and not (a.cert and a.key and a.tokens):
        ap.error("production mode needs --cert, --key and --tokens (or pass --insecure for a lab run)")
    tls = None if a.insecure else TlsConfig.from_files(a.cert, a.key, a.client_ca)
    tok = None if a.insecure else TokenStore.from_json(a.tokens)
    srv, port = build_server(a.port, tls=tls, tokens=tok, host=a.host); srv.start()
    print(f"NtnEngine gRPC on {a.host}:{port} tls={'on' if tls else 'OFF'} mtls={'on' if tls and tls.client_ca else 'off'} auth={'on' if tok else 'OFF'}", flush=True)
    srv.wait_for_termination()

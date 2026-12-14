# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Live PX4 <-> NTN engine bridge over MAVLink (pymavlink).

  PX4 SITL : python -m ntn_engine.adapters.mavlink_live --fc udpin:0.0.0.0:14540 --gcs udpout:127.0.0.1:14550
  Pixhawk  : python -m ntn_engine.adapters.mavlink_live --fc /dev/ttyACM0 --baud 921600 --gcs udpout:<qgc-ip>:14550

The bridge is telemetry-only: the single request it sends to the autopilot is MAV_CMD_SET_MESSAGE_INTERVAL.
It never arms, changes mode or commands motion.

The satellite cells are a synthetic Walker constellation. SINR is a link-budget MODEL (no modem in SITL);
in HITL with a real modem use c_core/hitl_daemon.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from dataclasses import dataclass, asdict

import numpy as np

from ..constants import C
from ..doppler import range_rate, doppler_hz, k_offset_slots
from ..geometry import lla_to_ecef, enu_matrix
from ..handover.policies import A3AntiPP, MIN_SINR_DB
from ..leo.constellation import WalkerConstellation
from ..link import fspl_db

# Link budget (TR 38.821 set-1, LEO-600 S-band, handheld; recalled values - verify before quoting)
EIRP_DBW_PER_MHZ = 34.0
UE_GT_DB_K = -31.6
BOLTZMANN_DB = -228.6
ATM_AND_POL_LOSS_DB = 3.5


@dataclass(frozen=True)
class VehicleState:
    lat_deg: float
    lon_deg: float
    alt_m: float
    v_north: float      # MAVLink NED convention
    v_east: float
    v_down: float
    t_rx: float         # local monotonic receive time

    def dead_reckon(self, age_s: float) -> "VehicleState":
        dlat = self.v_north * age_s / 6_371_000.0
        dlon = self.v_east * age_s / (6_371_000.0 * max(math.cos(math.radians(self.lat_deg)), 1e-3))
        return VehicleState(self.lat_deg + math.degrees(dlat), self.lon_deg + math.degrees(dlon),
                            self.alt_m - self.v_down * age_s, self.v_north, self.v_east, self.v_down, self.t_rx)


@dataclass
class LinkDecision:
    t_unix: float
    serving: int                 # satellite index, -1 = no coverage
    handover: bool
    target: int                  # -1 when no handover
    mode: str                    # none | hard | attach
    elevation_deg: float
    range_km: float
    doppler_hz: float            # DL Doppler at the vehicle, includes vehicle velocity
    doppler_rate_hz_s: float
    ta_ue_ms: float
    k_offset_slots: int
    sinr_model_db: float
    predicted: bool              # True when position was dead-reckoned


class LeoLinkEngine:
    def __init__(self, fc_hz=2.0e9, bw_hz=5.0e6, min_elev_deg=25.0, constellation: WalkerConstellation | None = None):
        self.fc, self.bw, self.min_el = fc_hz, bw_hz, min_elev_deg
        self.con = constellation or WalkerConstellation()
        self.policy = A3AntiPP(1)
        self.serving, self.prev, self.since = -1, -1, 1e9
        self._last_t: float | None = None
        self._last_dopp: tuple[int, float] | None = None

    def _sinr_db(self, rng_m: np.ndarray, elev: np.ndarray) -> np.ndarray:
        bw_mhz = self.bw / 1e6
        eirp = EIRP_DBW_PER_MHZ + 10 * np.log10(bw_mhz)
        snr = eirp + UE_GT_DB_K - fspl_db(rng_m, self.fc) - ATM_AND_POL_LOSS_DB - BOLTZMANN_DB - 10 * np.log10(self.bw)
        return np.where(elev >= self.min_el, snr, -200.0)

    def step(self, vs: VehicleState, t_unix: float, predicted: bool = False) -> LinkDecision:
        ue = lla_to_ecef(vs.lat_deg, vs.lon_deg, vs.alt_m)
        ue_v = enu_matrix(vs.lat_deg, vs.lon_deg).T @ np.array([vs.v_east, vs.v_north, -vs.v_down])
        pos, vel = self.con.pos_vel(t_unix)
        d = pos - ue
        rng = np.linalg.norm(d, axis=1)
        elev = np.degrees(np.arcsin((d @ (ue / np.linalg.norm(ue))) / rng))
        sinr = self._sinr_db(rng, elev)
        dt = 0.1 if self._last_t is None else max(t_unix - self._last_t, 1e-3)
        self._last_t = t_unix
        self.since += dt

        handover, target, mode = False, -1, "none"
        best = int(np.argmax(sinr))
        if self.serving < 0 or elev[self.serving] < self.min_el:
            if elev[best] >= self.min_el and sinr[best] > MIN_SINR_DB:
                mode = "attach" if self.serving < 0 else "hard"
                handover, target = self.serving >= 0, best
                self.prev, self.serving, self.since = self.serving, best, 0.0
            else:
                self.serving = -1
        else:
            dec = self.policy.decide(0, self.serving, sinr, dt, {"sf": sinr, "prev": self.prev, "since": self.since})
            if dec is not None:
                handover, target, mode = True, dec.target, dec.mode
                self.prev, self.serving, self.since = self.serving, dec.target, 0.0

        s = self.serving
        if s < 0:
            self._last_dopp = None
            return LinkDecision(t_unix, -1, False, -1, "none", float(elev.max()), 0.0, 0.0, 0.0, 0.0, 0, -200.0, predicted)
        rr, r = range_rate(ue, ue_v, pos[s], vel[s])
        fd = doppler_hz(self.fc, rr)
        rate = 0.0
        if self._last_dopp and self._last_dopp[0] == s:
            rate = (fd - self._last_dopp[1]) / dt
        self._last_dopp = (s, fd)
        ta = 2.0 * r / C
        return LinkDecision(t_unix, s, handover, target, mode, float(elev[s]), r / 1e3, fd, rate, ta * 1e3,
                            k_offset_slots(ta), float(sinr[s]), predicted)


class MavlinkBridge:
    def __init__(self, fc_url: str, gcs_url: str | None = None, baud: int = 921600, engine: LeoLinkEngine | None = None,
                 ran=None, log_path: str | None = None, stale_s: float = 0.5, lost_s: float = 3.0):
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.fc = mavutil.mavlink_connection(fc_url, baud=baud, source_system=1,
                                             source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER)
        self.gcs = mavutil.mavlink_connection(gcs_url, source_system=1,
                                              source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER) if gcs_url else None
        self.engine = engine or LeoLinkEngine()
        self.ran = ran
        self.log = open(log_path, "a", buffering=1) if log_path else None
        self.stale_s, self.lost_s = stale_s, lost_s
        self.state: VehicleState | None = None
        self.fix_type: int | None = None
        self.target = (0, 0)
        self._t_hb = self._t_req = 0.0
        self.link_status = "WAIT"

    def _out(self):
        links = [self.gcs] if self.gcs else []
        # Over serial the autopilot can forward to the GCS itself; only write back once it has been heard.
        if self.target != (0, 0):
            links.append(self.fc)
        return links

    def _send(self, fn):
        for link in self._out():
            try:
                fn(link.mav)
            except OSError:
                pass

    def poll(self, max_msgs: int = 200):
        for _ in range(max_msgs):
            m = self.fc.recv_match(blocking=False)
            if m is None:
                return
            kind = m.get_type()
            if kind == "HEARTBEAT" and m.get_srcComponent() == self.mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1:
                self.target = (m.get_srcSystem(), m.get_srcComponent())
            elif kind == "GPS_RAW_INT":
                self.fix_type = m.fix_type
            elif kind == "GLOBAL_POSITION_INT":
                if (self.fix_type is not None and self.fix_type < 3) or (m.lat == 0 and m.lon == 0):
                    continue
                self.state = VehicleState(m.lat / 1e7, m.lon / 1e7, m.alt / 1e3, m.vx / 100.0, m.vy / 100.0,
                                          m.vz / 100.0, time.monotonic())

    def request_streams(self, hz: float = 50.0):
        if self.target == (0, 0):
            return
        mv = self.mavutil.mavlink
        for msg_id, rate in ((mv.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, hz), (mv.MAVLINK_MSG_ID_GPS_RAW_INT, 5.0)):
            self.fc.mav.command_long_send(*self.target, mv.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 1e6 / rate,
                                          0, 0, 0, 0, 0)

    def report(self, d: LinkDecision):
        ms = int(time.monotonic() * 1000) & 0xFFFFFFFF
        values = {"NTN_SAT": d.serving, "NTN_ELEV": d.elevation_deg, "NTN_DOPKHZ": d.doppler_hz / 1e3,
                  "NTN_TA_MS": d.ta_ue_ms, "NTN_SINR": d.sinr_model_db}
        for name, v in values.items():
            self._send(lambda mav: mav.named_value_float_send(ms, name.encode(), float(v)))

    def text(self, msg: str, severity: int | None = None):
        sev = self.mavutil.mavlink.MAV_SEVERITY_INFO if severity is None else severity
        self._send(lambda mav: mav.statustext_send(sev, msg[:50].encode()))

    def tick(self, t_unix: float | None = None) -> LinkDecision | None:
        """One bridge cycle. Returns the decision, or None while no usable position exists."""
        mv = self.mavutil.mavlink
        now = time.monotonic()
        self.poll()
        if now - self._t_hb >= 1.0:
            self._t_hb = now
            self._send(lambda mav: mav.heartbeat_send(mv.MAV_TYPE_ONBOARD_CONTROLLER, mv.MAV_AUTOPILOT_INVALID, 0, 0,
                                                      mv.MAV_STATE_ACTIVE))
        if now - self._t_req >= 5.0 and self.target != (0, 0):
            self._t_req = now
            self.request_streams()
        if self.state is None:
            return None
        age = now - self.state.t_rx
        status = "OK" if age <= self.stale_s else ("PREDICT" if age <= self.lost_s else "LOST")
        if status != self.link_status:
            sev = mv.MAV_SEVERITY_INFO if status == "OK" else mv.MAV_SEVERITY_WARNING
            self.text(f"NTN position {status}", sev)
            self.link_status = status
        if status == "LOST":
            return None
        vs = self.state if status == "OK" else self.state.dead_reckon(age)
        d = self.engine.step(vs, time.time() if t_unix is None else t_unix, predicted=status == "PREDICT")
        self.report(d)
        if d.handover:
            self.text(f"NTN HO -> SAT {d.target} el {d.elevation_deg:.0f}")
        if self.ran is not None:
            self.ran.on_decision(d)
        if self.log:
            self.log.write(json.dumps(asdict(d)) + "\n")
        return d

    def run(self, rate_hz: float = 10.0, duration_s: float | None = None):
        period, t_next, t_end = 1.0 / rate_hz, time.monotonic(), None
        if duration_s:
            t_end = t_next + duration_s
        last_print = 0.0
        while t_end is None or time.monotonic() < t_end:
            d = self.tick()
            if d and time.monotonic() - last_print >= 1.0:
                last_print = time.monotonic()
                print(f"sat={d.serving} el={d.elevation_deg:.1f} doppler={d.doppler_hz / 1e3:+.2f}kHz "
                      f"ta={d.ta_ue_ms:.2f}ms sinr~{d.sinr_model_db:.1f}dB", flush=True)
            t_next += period
            time.sleep(max(0.0, t_next - time.monotonic()))


def main(argv=None):
    ap = argparse.ArgumentParser(description="PX4 MAVLink live bridge for PRIME NTN engine")
    ap.add_argument("--fc", default="udpin:0.0.0.0:14540", help="udpin:HOST:PORT (SITL) or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--gcs", default=None, help="e.g. udpout:127.0.0.1:14550 (QGroundControl)")
    ap.add_argument("--fc-hz", type=float, default=2.0e9)
    ap.add_argument("--min-elev", type=float, default=25.0)
    ap.add_argument("--tle", help="TLE file of real satellites (default: synthetic Walker constellation)")
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--log")
    ap.add_argument("--zmq-pub", help="publish RAN commands, e.g. tcp://*:5556")
    ap.add_argument("--ocudu-ws", help="OCUDU remote_control, e.g. ws://127.0.0.1:8001")
    ap.add_argument("--grpc-port", type=int, help="serve StreamRanCommands on 127.0.0.1 (lab, plaintext)")
    ap.add_argument("--plmn", default="00101")
    ap.add_argument("--nci", type=lambda s: int(s, 0), default=None)
    a = ap.parse_args(argv)
    con = None
    if a.tle:
        from ..leo.tle import TLEConstellation
        con = TLEConstellation(a.tle)
    engine = LeoLinkEngine(fc_hz=a.fc_hz, min_elev_deg=a.min_elev, constellation=con)
    ran = None
    if a.zmq_pub or a.ocudu_ws or a.grpc_port:
        from .ran_adapter import RanFeeder, ZmqCommandBus, OcuduRemoteControl, CommandBroker
        broker = None
        if a.grpc_port:
            from ..rpc.server import build_server
            broker = CommandBroker()
            server, _ = build_server(a.grpc_port, ran_broker=broker)
            server.start()
        if a.ocudu_ws and a.nci is None:
            ap.error("--ocudu-ws needs --nci (the NR cell identity your gNB broadcasts)")
        ran = RanFeeder(engine, bus=ZmqCommandBus(a.zmq_pub) if a.zmq_pub else None,
                        remote=OcuduRemoteControl(a.ocudu_ws) if a.ocudu_ws else None, plmn=a.plmn, nci=a.nci, broker=broker)
    MavlinkBridge(a.fc, a.gcs, a.baud, engine, ran, a.log).run(a.rate)


if __name__ == "__main__":
    main()

# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Boundary between PRIME logic and the (unmodified) open-source RAN.

Architecture rule: NO OAI / srsRAN source is imported or modified. Everything crosses a
network interface (O-RAN E2: E2SM-KPM for telemetry in, E2SM-RC for control out), so PRIME
code stays a separate work. (Licence analysis is a legal question - see docs/LICENSING.md.)
"""
from __future__ import annotations
from abc import ABC, abstractmethod
from dataclasses import dataclass
import json
import logging
import queue
import threading
import time

log = logging.getLogger("ntn.ran")


@dataclass(frozen=True)
class CellKpm:
    cell_id: int
    ue_id: int
    rsrp_dbm: float
    sinr_db: float


class RanAdapter(ABC):
    @abstractmethod
    def read_kpm(self) -> list[CellKpm]:
        """Pull measurement reports (E2SM-KPM subscription)."""

    @abstractmethod
    def trigger_handover(self, ue_id: int, target_cell: int, conditional: bool) -> None:
        """Issue handover control (E2SM-RC 'Connected mode mobility' control)."""

    @abstractmethod
    def push_ntn_params(self, cell_id: int, common_ta_s: float, ta_drift_s_per_s: float,
                        k_offset: int, ephemeris: dict) -> None:
        """Update SIB19-style NTN assistance data (ephemeris, common TA + drift, K_offset)."""


class E2Adapter(RanAdapter):
    """TODO(hardware/RAN-stack): bind to FlexRIC (OAI) or srsRAN E2 agent via an E2AP library.
    Needs a running gNB + RIC, which cannot be exercised in this repo's CI sandbox."""

    def __init__(self, ric_addr: str):
        self.ric_addr = ric_addr

    def read_kpm(self):
        raise NotImplementedError("Requires live E2 agent")

    def trigger_handover(self, ue_id, target_cell, conditional):
        raise NotImplementedError("Requires live E2 agent")

    def push_ntn_params(self, *a, **k):
        raise NotImplementedError("Requires live gNB (SIB19 / NTN config)")


# --------------------------------------------------------------------------------------------------
# Live hooks (OCUDU, the Linux Foundation continuation of srsRAN Project)
#
#   What OCUDU accepts at runtime          How it is driven here
#   SIB19 ephemeris + epoch                remote_control WebSocket, cmd "ntn_config_update"
#   manual handover                        gNB console command (template below; confirm with `help`)
#   ta_common, koffset (serving cell)      static YAML only -> ocudu_ntn_yaml()
#   Doppler pre-compensation offset        no runtime gNB command used; published over ZeroMQ / gRPC to the
#                                          IQ-path consumer (rf_channel_emulator.py --follow uses the same feed)
# --------------------------------------------------------------------------------------------------
UL_SYNC_VALIDITY_S = (5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 120, 180, 240, 900)
WS_MAX_BYTES = 16 * 1024


class RanError(RuntimeError):
    pass


def ntn_config_update_frame(plmn: str, nci: int, epoch_unix_ms: int, pos_m, vel_mps, validity_s: int = 10) -> dict:
    """Serving-cell runtime update in OCUDU's wire format (physical SI units, ECEF)."""
    if validity_s not in UL_SYNC_VALIDITY_S:
        raise ValueError(f"validity_s must be one of {UL_SYNC_VALIDITY_S}")
    ecef = {f"position_{a}": float(v) for a, v in zip("xyz", pos_m)}
    ecef.update({f"velocity_v{a}": float(v) for a, v in zip("xyz", vel_mps)})
    return {"cmd": "ntn_config_update",
            "cells": [{"plmn": plmn, "nci": int(nci), "epoch_timestamp": int(epoch_unix_ms),
                       "ntn_ul_sync_validity_duration": validity_s, "ephemeris_info": {"ecef": ecef}}]}


def ocudu_ntn_yaml(pos_m, vel_mps, k_offset: int, ta_common_us: float = 0.0) -> str:
    """Static cell_cfg.ntn section for gNB start-up."""
    keys = ("pos_x", "pos_y", "pos_z", "vel_x", "vel_y", "vel_z")
    rows = "\n".join(f"      {k}: {v:.1f}" for k, v in zip(keys, list(pos_m) + list(vel_mps)))
    return (f"cell_cfg:\n  ntn:\n    cell_specific_koffset: {int(k_offset)}\n"
            f"    ta_info:\n      ta_common: {ta_common_us:.3f}\n    ephemeris_info_ecef:\n{rows}\n")


class OcuduRemoteControl:
    def __init__(self, url: str, timeout_s: float = 2.0):
        self.url, self.timeout = url, timeout_s

    def send(self, frame: dict) -> dict:
        from websockets.sync.client import connect   # pip install websockets
        payload = json.dumps(frame)
        if len(payload.encode()) > WS_MAX_BYTES:
            raise RanError("frame exceeds the gNB 16 KB limit")
        try:
            with connect(self.url, open_timeout=self.timeout, close_timeout=self.timeout, proxy=None) as ws:
                ws.send(payload)
                reply = json.loads(ws.recv(timeout=self.timeout))
        except Exception as e:                        # network, timeout, bad JSON
            raise RanError(f"remote_control failed: {e}") from e
        if isinstance(reply, dict) and reply.get("error"):
            raise RanError(f"gNB rejected command: {str(reply['error'])[:300]}")
        return reply


class ZmqCommandBus:
    """PUB socket carrying JSON commands: {"type": "doppler"|"handover"|"ephemeris", ...}."""

    def __init__(self, bind: str = "tcp://127.0.0.1:5556"):
        import zmq
        self._sock = zmq.Context.instance().socket(zmq.PUB)
        self._sock.setsockopt(zmq.LINGER, 0)
        self._sock.bind(bind)

    def publish(self, msg: dict):
        self._sock.send_json(msg)

    def close(self):
        self._sock.close()


class OcuduAdapter(RanAdapter):
    """RanAdapter for an unmodified OCUDU / srsRAN gNB.

    kpm_source   : callable returning list[CellKpm] (from your metrics collector or xApp)
    console      : callable(str) that writes one line to the gNB console (e.g. subprocess stdin / FIFO)
    """

    def __init__(self, remote: OcuduRemoteControl | None = None, plmn: str = "00101", nci: int | None = None,
                 kpm_source=None, console=None, bus: ZmqCommandBus | None = None, cell_pci: dict | None = None,
                 ue_rnti: dict | None = None, ho_template: str = "ho {serving_pci} {rnti} {target_pci}"):
        self.remote, self.plmn, self.nci = remote, plmn, nci
        self.kpm_source, self.console, self.bus = kpm_source, console, bus
        self.cell_pci, self.ue_rnti = cell_pci or {}, ue_rnti or {}
        self.ho_template = ho_template
        self.serving_cell: dict[int, int] = {}

    def read_kpm(self) -> list[CellKpm]:
        if self.kpm_source is None:
            raise RanError("no KPM source configured")
        return list(self.kpm_source())

    def trigger_handover(self, ue_id: int, target_cell: int, conditional: bool) -> None:
        if self.bus:
            self.bus.publish({"type": "handover", "ue_id": ue_id, "target_cell": target_cell, "conditional": conditional})
        if self.console is None:
            return
        src = self.serving_cell.get(ue_id)
        if src is None or src not in self.cell_pci or target_cell not in self.cell_pci or ue_id not in self.ue_rnti:
            raise RanError("handover needs serving cell, PCI map and RNTI for this UE")
        self.console(self.ho_template.format(serving_pci=self.cell_pci[src], rnti=self.ue_rnti[ue_id],
                                             target_pci=self.cell_pci[target_cell]))
        self.serving_cell[ue_id] = target_cell

    def push_ntn_params(self, cell_id: int, common_ta_s: float, ta_drift_s_per_s: float,
                        k_offset: int, ephemeris: dict) -> None:
        """ephemeris = {"pos_m", "vel_mps", "epoch_unix_ms", "validity_s"}. Only ephemeris/epoch go live;
        TA and K_offset for the serving cell are start-up YAML parameters in OCUDU (see ocudu_ntn_yaml)."""
        if self.bus:
            self.bus.publish({"type": "ephemeris", "cell_id": cell_id, "common_ta_s": common_ta_s,
                              "ta_drift": ta_drift_s_per_s, "k_offset": k_offset, **ephemeris})
        if self.remote is None:
            return
        if self.nci is None:
            raise RanError("nci not configured")
        self.remote.send(ntn_config_update_frame(self.plmn, self.nci, ephemeris["epoch_unix_ms"], ephemeris["pos_m"],
                                                 ephemeris["vel_mps"], ephemeris.get("validity_s", 10)))


class RanFeeder:
    """Turns live LinkDecisions into RAN commands. Network I/O for the gNB runs on a worker thread so a slow
    or dead gNB can never stall the flight-side loop."""

    def __init__(self, engine, bus=None, remote=None, plmn="00101", nci=None, refresh_s: float = 5.0,
                 epoch_lead_s: float = 2.0, ue_id: int = 1, broker: "CommandBroker | None" = None):
        self.engine, self.bus, self.broker, self.ue_id = engine, bus, broker, ue_id
        self.adapter = OcuduAdapter(remote=remote, plmn=plmn, nci=nci, bus=bus)
        self.refresh_s, self.lead = refresh_s, epoch_lead_s
        self._last_eph = (None, -1e18)
        self.errors = 0
        self._q: queue.Queue = queue.Queue(maxsize=4)
        threading.Thread(target=self._worker, daemon=True).start()

    def _worker(self):
        while True:
            args = self._q.get()
            try:
                self.adapter.push_ntn_params(*args)
            except Exception as e:
                self.errors += 1
                log.warning("ephemeris push failed: %s", e)
            finally:
                self._q.task_done()

    def flush(self):
        self._q.join()

    def _emit(self, msg: dict):
        if self.bus:
            self.bus.publish(msg)
        if self.broker:
            self.broker.publish(msg)

    def on_decision(self, d):
        if d.serving < 0:
            return
        self._emit({"type": "doppler", "ue_id": self.ue_id, "cell_id": d.serving, "t_unix": d.t_unix,
                    "doppler_hz": d.doppler_hz, "precomp_hz": -d.doppler_hz, "rate_hz_s": d.doppler_rate_hz_s,
                    "ta_ue_ms": d.ta_ue_ms, "k_offset": d.k_offset_slots})
        if d.handover:
            self._emit({"type": "handover", "ue_id": self.ue_id, "target_cell": d.target, "t_unix": d.t_unix,
                        "conditional": d.mode == "cho"})
        sat, when = self._last_eph
        if sat != d.serving or d.t_unix - when >= self.refresh_s:
            self._last_eph = (d.serving, d.t_unix)
            epoch = d.t_unix + self.lead                 # OCUDU expects a future epoch for the serving cell
            pos, vel = self.engine.con.pos_vel(epoch)
            eph = {"pos_m": pos[d.serving].tolist(), "vel_mps": vel[d.serving].tolist(),
                   "epoch_unix_ms": int(epoch * 1000), "validity_s": 10}
            try:
                self._q.put_nowait((d.serving, 0.0, 0.0, d.k_offset_slots, eph))
            except queue.Full:
                self.errors += 1


class CommandBroker:
    """Fan-out for the gRPC StreamRanCommands RPC. Slow subscribers lose the oldest commands."""

    def __init__(self, depth: int = 100):
        self.depth, self._subs, self._lock = depth, set(), threading.Lock()

    def subscribe(self) -> queue.Queue:
        q = queue.Queue(self.depth)
        with self._lock:
            self._subs.add(q)
        return q

    def unsubscribe(self, q):
        with self._lock:
            self._subs.discard(q)

    def publish(self, msg: dict):
        with self._lock:
            subs = list(self._subs)
        for q in subs:
            while True:
                try:
                    q.put_nowait(msg)
                    break
                except queue.Full:
                    try:
                        q.get_nowait()
                    except queue.Empty:
                        pass

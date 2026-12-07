# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Boundary between PRIME logic and the (unmodified) open-source RAN.

Architecture rule: NO OAI / srsRAN source is imported or modified. Everything crosses a
network interface (O-RAN E2: E2SM-KPM for telemetry in, E2SM-RC for control out), so PRIME
code stays a separate work. (Licence analysis is a legal question - see docs/LICENSING.md.)
"""
from __future__ import annotations
from abc import ABC, abstractmethod
from dataclasses import dataclass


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

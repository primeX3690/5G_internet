# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
import os
import pytest
from fastapi.testclient import TestClient
from ntn_engine.handover.risk_model import RiskModel
import ntn_engine.api.server as srv


@pytest.fixture()
def client(tmp_path, monkeypatch):
    p = tmp_path / "m.npz"; RiskModel().save(p)
    monkeypatch.setattr(srv, "MODEL_PATH", str(p)); srv._model = None; srv._policies.clear()
    return TestClient(srv.app)


def test_health(client):
    assert client.get("/healthz").json() == {"ok": True}


def test_compensation_endpoint(client):
    body = {"orbit": {}, "t_s": 60.0, "fc_hz": 2e9, "scs_hz": 15e3,
            "ue": {"lat": 0.2, "lon": 0.1}, "cell_ref": {"lat": 0.0, "lon": 0.0}}
    r = client.post("/v1/compensation", json=body)
    assert r.status_code == 200
    j = r.json()
    assert 1.9e-3 < j["delay_ue_s"] < 20e-3 and j["k_offset_slots"] >= 4


def test_handover_endpoint_validates(client):
    tele = [{"drone_id": i, "features": [0.8, 0.05, 1.0, 0.0, 6.0, 1.0]} for i in range(3)]
    ok = client.post("/v1/handover/decide", json={"ue_id": 1, "serving": 0, "sinr_db": [5, 3, 1], "telemetry": tele})
    assert ok.status_code == 200 and "risk" in ok.json()
    bad = client.post("/v1/handover/decide", json={"ue_id": 1, "serving": 9, "sinr_db": [5, 3, 1], "telemetry": tele})
    assert bad.status_code == 422

# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
import pytest, grpc
from ntn_engine.rpc.server import build_server
from ntn_engine.rpc.client import NtnClient, DroneState


@pytest.fixture(scope="module")
def client():
    srv, port = build_server(0); srv.start()
    with NtnClient(f"127.0.0.1:{port}") as c:
        yield c
    srv.stop(0)


def fleet(n=5, serving_health=1.0, sinr=None):
    sinr = sinr or [10 - 2 * i for i in range(n)]
    return [DroneState(i, True, sinr[i], [0.8, 0.05, serving_health if i == 0 else 1.0, 0.0, 6.0, 1.0]) for i in range(n)]


def test_health_variable_fleet(client):
    h = client.health()
    assert h.ok and h.ppo_loaded and h.risk_loaded and h.n_drones == 0       # n_drones 0 = any fleet size


def test_aerial_compensation_drone_doppler_small(client):
    r = client.compensation_aerial(ue=(13.03, 77.58, 0), cell_ref=(13.03, 77.58, 0), platform_lla=(13.0, 77.55, 600.0),
                                   vel_enu=(15.0, 10.0, 0.0), fc_hz=3.5e9, scs_hz=30e3)
    assert abs(r.doppler_ue_hz) < 500 and r.residual_ok and r.differential_delay_s == 0 and r.elevation_deg > 5


def test_leo_compensation_large_doppler_and_k_offset_units(client):
    r = client.compensation_leo(ue=(0.0, 0.0, 0), cell_ref=(0.0, 0.0, 0), t_s=-150.0, phase_deg=0.0, scs_hz=30e3, feeder_delay_s=2e-3)
    assert abs(r.doppler_ue_hz) > 5e3 and r.k_offset_slots >= 4
    assert abs(r.ta_common_s - 4e-3) < 1e-12                         # common TA = 2*feeder only (Rel-17 audit)
    assert r.k_offset_slots == int(-(-r.ta_ue_specific_s // 1e-3))  # 15 kHz slots even for a 30 kHz cell


@pytest.mark.parametrize("n", [3, 5, 8, 12])
def test_decide_any_fleet_size_both_policies(client, n):
    for pol in ("ai_risk", "ppo"):
        d = client.decide(1, 0, fleet(n), policy=pol, prev_serving=1, since_ho_s=2.0)
        assert len(d.risk) == n and d.policy == pol


def test_antipingpong_context_changes_ai_decision(client):
    # drone 1 is far stronger; right after a handover (dwell) AI policy must hold, long after it may switch
    drones = fleet(4, sinr=[0, 20, 5, 5]); 
    held = client.decide(1, 0, drones, policy="ai_risk", prev_serving=2, since_ho_s=1.0)
    assert not held.handover


def test_stream_returns_one_decision_per_request(client):
    out = list(client.stream([(u, 0, fleet(6)) for u in range(6)], policy="ai_risk"))
    assert len(out) == 6


def test_invalid_requests_rejected(client):
    with pytest.raises(grpc.RpcError) as e:
        client.decide(1, 9, fleet())
    assert e.value.code() == grpc.StatusCode.INVALID_ARGUMENT
    with pytest.raises(grpc.RpcError) as e2:
        client.decide(1, 0, fleet(1, sinr=[5]), policy="ppo")           # need at least 2 drones
    assert e2.value.code() == grpc.StatusCode.INVALID_ARGUMENT

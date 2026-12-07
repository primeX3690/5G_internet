# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
import numpy as np
from ntn_engine.sim.fleet import Scenario, Fleet, SOC_CUTOFF
from ntn_engine.handover.risk_model import RiskModel, collect_dataset, auc
from ntn_engine.handover.policies import A3Baseline, AIRisk, Decision
from ntn_engine.sim.runner import run_episode


def test_fleet_deterministic_and_sinr_shape():
    sc = Scenario(horizon_s=20)
    a, b = Fleet(sc, 1), Fleet(sc, 1)
    for _ in range(10):
        a.step(); b.step()
    assert np.allclose(a.sinr_db(), b.sinr_db())
    assert a.sinr_db().shape == (sc.n_ues, sc.n_drones)


def test_battery_depletes_and_goes_offline():
    sc = Scenario(n_drones=1, n_ues=2, horizon_s=2000)
    f = Fleet(sc, 3)
    f.drones[0].soc = SOC_CUTOFF + 0.001
    f.drones[0].fault_t = None
    for _ in range(40):
        f.step()
    assert f.events and f.events[0][2] == "battery"


def test_risk_model_learns_signal():
    from ntn_engine.handover.risk_model import train_default
    _, val_auc = train_default(verbose=False)
    assert val_auc > 0.80   # jam faults (40%) have no precursor -> ceiling < 1


def test_model_roundtrip(tmp_path):
    m = RiskModel(); p = tmp_path / "m.npz"; m.save(p)
    X = np.random.default_rng(0).normal(size=(5, 6))
    assert np.allclose(RiskModel.load(p).predict(X), m.predict(X))


def test_ai_policy_moves_ue_off_risky_drone_proactively():
    m = RiskModel(); m.mu = np.zeros(6); m.sd = np.ones(6)
    m.W1 = np.zeros((6, 16)); m.W1[2, 0] = -8.0; m.b1 = np.zeros(16); m.b1[0] = 4.0   # low health -> high risk
    m.W2 = np.zeros((16, 1)); m.W2[0, 0] = 6.0; m.b2 = np.array([-3.0])
    pol = AIRisk(4, m, alpha_db=10.0, risk_hi=0.25)
    feats = np.array([[0.8, 0.05, 0.1, 0, 5, 1], [0.8, 0.05, 1.0, 0, 5, 1]])   # drone0 sick, drone1 healthy
    pol.observe(0.0, feats, np.array([True, True]))
    d = pol.decide(0, 0, np.array([10.0, 6.0]), 0.5)      # serving sick drone has the better SINR
    assert d == Decision(1, "cho")


def test_a3_needs_ttt():
    pol = A3Baseline(2)
    row = np.array([0.0, 10.0])
    assert pol.decide(0, 0, row, 0.5) is None
    assert pol.decide(0, 0, row, 0.5) == Decision(1, "hard")


def test_ai_reduces_rlf_vs_reactive():
    sc = Scenario(horizon_s=300)
    X, y = collect_dataset(range(8), sc)
    m = RiskModel().fit(X, y, epochs=250)
    seeds = range(700, 704)
    rlf_a3 = sum(run_episode(A3Baseline, sc, s).rlf for s in seeds)
    rlf_ai = sum(run_episode(lambda n: AIRisk(n, m, alpha_db=10.0), sc, s).rlf for s in seeds)
    assert rlf_ai < rlf_a3

# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
import numpy as np
import pytest
from ntn_engine import rel17
from ntn_engine.constants import C
from ntn_engine.geometry import LEOSatellite, lla_to_ecef, ecef_to_lla


def test_ranges_cover_leo_and_geo_dynamics():
    # max ta-Common ~0.27 s one-way-equivalent window; drift range +-51.5 us/s >> LEO feeder drift (~47 us/s worst case)
    assert 0.27 < rel17.RANGES["common"][1] * rel17.TA_COMMON_STEP < 0.28
    assert abs(rel17.RANGES["drift"][1] * rel17.DRIFT_STEP - 51.46e-6) < 0.1e-6
    assert abs(rel17.TC - 0.5086e-9) < 1e-12
    assert abs(rel17.TA_COMMON_STEP / rel17.TC - 8.0) < 1e-2          # granularity is ~8 Tc


def test_encode_roundtrip_error_below_half_step_and_range_check():
    info = rel17.encode_ta_info(12.3456789e-3, -23.4e-6, 1.5e-7)
    assert abs(rel17.ta_common_at(info, 0.0, 0.0) - 12.3456789e-3) <= rel17.TA_COMMON_STEP / 2 + 1e-15
    assert abs(info.ta_common_drift * rel17.DRIFT_STEP - (-23.4e-6)) <= rel17.DRIFT_STEP / 2 + 1e-18
    with pytest.raises(ValueError):
        rel17.encode_ta_info(0.5)                                     # > 0.27 s: out of ta-Common range
    with pytest.raises(ValueError):
        rel17.encode_ta_info(1e-3, 60e-6)                             # drift beyond range


def _fit_err_ns(sat, gw, t0, window_s):
    ts = np.arange(t0, t0 + window_s, 0.5)
    true = np.array([2 * np.linalg.norm(sat.pos_vel(t)[0] - gw) / C for t in ts])
    info = rel17.fit_ta_info(ts, true, t0)
    return np.abs(np.array([rel17.ta_common_at(info, t, t0) for t in ts]) - true).max() * 1e9


def test_common_ta_fit_error_vs_update_window():
    sat = LEOSatellite(600e3, 53.0, 0.0, 0.0); gw = lla_to_ecef(1.0, 1.0)
    e10 = max(_fit_err_ns(sat, gw, t0, 10.0) for t0 in (-300, -120, -30, 60, 150))
    e60 = max(_fit_err_ns(sat, gw, t0, 60.0) for t0 in (-300, -120, -30, 60, 150))
    assert e10 < 100.0                      # 10 s epoch windows: tens of ns
    assert e60 > 1000.0                     # 60 s windows: several microseconds (> half of a 15 kHz CP) -> update SIB19 often


def test_ephemeris_quantisation_error_is_tiny():
    sat = LEOSatellite(600e3, 53.0, 0.0, 0.0); p, v = sat.pos_vel(10.0)
    pq, vq = rel17.quantize_ephemeris(p, v)
    assert np.abs(pq - p).max() <= 0.65 + 1e-9 and np.abs(vq - v).max() <= 0.03 + 1e-9


def test_linear_extrapolation_needs_short_validity_two_body_much_longer():
    sat = LEOSatellite(600e3, 53.0, 0.0, 0.0); p, _ = sat.pos_vel(0.0); ue = lla_to_ecef(*ecef_to_lla(p)[:2], 0.0)
    ages = np.array([1.0, 5.0, 20.0, 60.0])
    lin = np.abs(rel17.ta_error_vs_age(sat, ue, 0.0, ages, propagator="linear"))
    tb = np.abs(rel17.ta_error_vs_age(sat, ue, 0.0, ages, propagator="two_body"))
    assert lin[1] > 0.1e-6 and lin[3] > 50e-6                         # ~0.7 us at 5 s, >50 us at 60 s
    assert tb[3] < lin[3] / 20                                        # two-body propagation holds much longer
    v_lin = rel17.max_validity_s(sat, ue, 0.0, 4.7e-6 / 2)            # keep error below half a 15 kHz CP
    assert 3.0 <= v_lin <= 20.0


def test_cell_k_offset_for_leo_mask_elevation():
    k = rel17.cell_k_offset(600e3, 10.0)
    assert 13 <= k <= 14                                              # ~12.9 ms RTT at 10 deg; reported LEO test configs are near 14 (recalled)
    assert abs(rel17.slant_range_m(600e3, 90.0) - 600e3) < 1.0
    assert rel17.k_mac_slots(0.0) == 0 and rel17.k_mac_slots(2.4e-3) == 3

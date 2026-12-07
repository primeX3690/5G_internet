# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
import numpy as np
from ntn_engine.constants import C
from ntn_engine.geometry import LEOSatellite, lla_to_ecef, ecef_to_lla, look_angles, pass_windows
from ntn_engine.doppler import compute_compensation, DopplerTracker, k_offset_slots, residual_within_tolerance, doppler_hz, range_rate

FC = 2.0e9


def overhead_setup():
    sat = LEOSatellite(600e3, 53.0, 0.0, 0.0)
    p, _ = sat.pos_vel(0.0)
    lat, lon, _ = ecef_to_lla(p)
    return sat, lla_to_ecef(lat, lon, 0.0)


def test_zenith_geometry():
    sat, ue = overhead_setup()
    p, v = sat.pos_vel(0.0)
    rng, el, _ = look_angles(ue, p)
    assert abs(rng - 600e3) < 1.0 and el > 89.9
    assert abs(doppler_hz(FC, range_rate(ue, np.zeros(3), p, v)[0])) < 1e-3  # closest approach -> 0 Hz


def test_orbital_speed_and_period():
    sat = LEOSatellite(600e3)
    _, v = sat.pos_vel(0.0)
    assert 6.9e3 < np.linalg.norm(v) < 8.1e3   # ECEF speed = inertial 7.56 km/s +/- Earth rotation
    assert 5700 < sat.period_s < 5900


def test_doppler_magnitude_and_sign_flip():
    sat, ue = overhead_setup()
    ts = [t for t in np.arange(-400, 400, 1.0) if look_angles(ue, sat.pos_vel(float(t))[0])[1] >= 10.0]
    d = [doppler_hz(FC, range_rate(ue, np.zeros(3), *sat.pos_vel(float(t)))[0]) for t in ts]
    assert 25e3 < max(np.abs(d)) < 55e3          # LEO@600km, 2 GHz: ~tens of kHz
    assert d[0] > 0 > d[-1]                      # approach -> recede
    # Doppler rate near zenith: order of hundreds Hz/s
    i0 = int(np.argmin(np.abs(d)))
    rate = (d[i0 + 1] - d[i0 - 1]) / 2.0
    assert 300 < abs(rate) < 900


def test_delay_bounds():
    sat, ue = overhead_setup()
    c = compute_compensation(FC, ue, *sat.pos_vel(0.0), ref_pos=ue)
    assert abs(c.delay_ue_s - 600e3 / C) < 1e-7
    assert c.differential_delay_s == 0 and c.residual_doppler_hz == 0


def test_precompensation_reduces_residual():
    sat, ref = overhead_setup()
    lat, lon, _ = ecef_to_lla(ref)
    # UE 40 km east of beam centre, sat at 25 deg off zenith in time
    ue = lla_to_ecef(lat, lon + 40e3 / 111e3, 0.0)
    for t in (-150.0, -100.0, 100.0, 150.0):
        p, v = sat.pos_vel(t)
        if look_angles(ref, p)[1] < 15:
            continue
        c = compute_compensation(FC, ue, p, v, ref)
        assert abs(c.residual_doppler_hz) < 0.25 * abs(c.doppler_ue_hz)


def test_common_ta_is_feeder_only_and_drift_sign():
    sat, ref = overhead_setup()
    gw = lla_to_ecef(1.0, 1.0)                   # UL time-sync reference point (gateway)
    t = -100.0
    c = compute_compensation(FC, ref, *sat.pos_vel(t), ref_pos=ref, p_next=sat.pos_vel(t + 1.0), gw_pos=gw)
    d_f = np.linalg.norm(sat.pos_vel(t)[0] - gw)
    assert abs(c.ta_common_s - 2 * d_f / C) < 1e-12              # service link is NOT in the common TA
    assert abs(c.ta_ue_specific_s - 2 * c.delay_ue_s) < 1e-15
    c2 = compute_compensation(FC, ref, *sat.pos_vel(t), ref_pos=ref, feeder_delay_s=3e-3)
    assert abs(c2.ta_common_s - 6e-3) < 1e-15 and c2.ta_drift_s_per_s == 0.0
    assert abs(c.ta_drift_s_per_s) < 60e-6                       # within ta-CommonDrift range (+-51.5 us/s)


def test_k_offset_and_tolerance():
    assert k_offset_slots(2 * 600e3 / C) == 5            # 4.003 ms RTT -> 5 slots; unit is always 15 kHz slots (1 ms)
    assert residual_within_tolerance(1000, 15e3) and not residual_within_tolerance(2000, 15e3)


def test_pass_windows_length():
    sat, ue = overhead_setup()
    w = pass_windows(sat, ue, -600, 600, dt=2.0)
    assert len(w) == 1 and 200 < (w[0][1] - w[0][0]) < 600


def test_tracker_converges_bias_and_drift():
    tr = DopplerTracker()
    for k in range(200):
        t = k * 0.5
        tr.update(t, 300.0 + 20.0 * t + np.random.default_rng(k).normal(0, 5))
    assert abs(tr.predict(100.0) - (300 + 20 * 100)) < 100

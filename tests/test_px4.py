# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
import os, pathlib
import numpy as np
import pytest
from ntn_engine import px4

SAMPLE = os.environ.get("PX4_SAMPLE_ULG", "/tmp/px4/sample.ulg")


def test_quaternion_to_euler_known_rotations():
    s = np.sqrt(0.5)
    r, p, y = px4.quat_to_euler_deg(np.array([[1, 0, 0, 0], [s, s, 0, 0], [s, 0, s, 0], [s, 0, 0, s]], float))
    assert np.allclose([r[0], p[0], y[0]], [0, 0, 0], atol=1e-9)
    assert abs(r[1] - 90) < 1e-6 and abs(p[2] - 90) < 1e-6 and abs(y[3] - 90) < 1e-6


def test_resample_interpolates_and_marks_outside_range_nan():
    t = np.array([1.0, 3.0]); y = np.array([10.0, 30.0]); g = np.array([0.0, 1.0, 2.0, 3.0, 4.0])
    out = px4.resample(t, y, g)
    assert np.isnan(out[0]) and out[1] == 10 and out[2] == 20 and out[3] == 30 and np.isnan(out[4])
    ang = px4.resample(np.array([0.0, 2.0]), np.array([350.0, 10.0]), np.array([1.0]), circular_deg=True)
    assert abs(ang[0] - 0.0) < 1e-6 or abs(ang[0] - 360.0) < 1e-6          # wraps through 0, not through 180


@pytest.mark.skipif(not pathlib.Path(SAMPLE).exists(), reason="real PX4 sample log not available (download pyulog test/sample.ulg)")
def test_real_px4_log_parses_and_flags_bench_log():
    rows, report, events, info = px4.ulog_to_rows(SAMPLE)
    assert len(rows) > 30 and info["duration_s"] > 30
    assert report["pitch_deg"] > 0.9 and report["roll_deg"] > 0.9                # attitude quaternion present in the real log
    assert report["batt_v"] == 0.0                                                # no battery topic: left blank, not invented
    assert info["flight_detected"] is False                                       # this sample is a bench (disarmed) log

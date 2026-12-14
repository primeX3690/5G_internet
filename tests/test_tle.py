import numpy as np
import pytest

pytest.importorskip("sgp4")
from ntn_engine.leo.tle import TLEConstellation

TLE = """ISS
1 25544U 98067A   19343.69339541  .00001764  00000-0  38792-4 0  9991
2 25544  51.6439 211.2001 0007417  17.6667  85.6398 15.50103472202482
"""


def test_tle_state_is_consistent_ecef(tmp_path):
    (tmp_path / "a.tle").write_text(TLE)
    con = TLEConstellation(str(tmp_path / "a.tle"))
    t = 1575909000.0                                            # near the TLE epoch
    r, v = con.pos_vel(t)
    assert 6.7e6 < np.linalg.norm(r[0]) < 6.85e6
    num = (con.pos_vel(t + 0.5)[0] - con.pos_vel(t - 0.5)[0])[0]
    np.testing.assert_allclose(v[0], num, atol=2.0)

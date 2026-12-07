# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
import numpy as np
from ntn_engine.constants import RE
from ntn_engine.geometry import LEOSatellite
from ntn_engine.leo.constellation import WalkerConstellation, run, geometry
from ntn_engine.geometry import lla_to_ecef


def test_walker_geometry_and_agreement_with_single_satellite_model():
    con = WalkerConstellation(720, 24, 1, 600e3, 53.0)
    r, v = con.pos_vel(321.0)
    assert r.shape == (720, 3) and np.allclose(np.linalg.norm(r, axis=1), RE + 600e3, atol=1.0)
    sat0 = LEOSatellite(600e3, 53.0, 0.0, np.degrees(con.phase[0]))        # satellite 0: plane 0, slot 0
    p, vv = sat0.pos_vel(321.0)
    assert np.allclose(r[0], p, atol=1e-3) and np.allclose(v[0], vv, atol=1e-6)
    ue = lla_to_ecef(13.0, 77.6)
    el, rng, dop = geometry(ue, r, v)
    assert 0 < (el >= 25).sum() < 60 and np.all(rng[el > 25] < 1.5e6)


def test_policy_tradeoffs_at_45deg_latitude():
    con = WalkerConstellation(720, 24, 1, 600e3, 53.0)
    me = run(con, "max_elev", lat=45.0, minutes=30, dt=5.0)
    lv = run(con, "longest_visible", lat=45.0, minutes=30, dt=5.0)
    ba = run(con, "balanced", lat=45.0, minutes=30, dt=5.0)
    assert me.connected_frac > 0.99 and lv.connected_frac > 0.99
    assert lv.handovers_per_hour < 0.6 * me.handovers_per_hour                # fewer handovers when visibility-aware
    assert lv.mean_el_deg < me.mean_el_deg                                    # ...at the cost of lower elevation
    assert ba.handovers_per_hour <= lv.handovers_per_hour + 6.0
    assert 20 < me.max_doppler_khz < 45 and 30 < lv.max_doppler_khz < 45 and lv.k_offset_slots == 9   # S-band: tens of kHz; K_offset @25 deg mask

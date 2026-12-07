# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Spot-checks of TR 38.811 Rel-15 v15.4.0 table values (Tables 6.6.1-1 and 6.6.2-1/2/3)."""
import numpy as np
from ntn_engine.channel import ntn_channel as ch


def test_los_probability_table_6_6_1_1():
    a = lambda x, y: abs(float(x) - y) < 1e-9
    assert a(ch.p_los(10, "dense_urban"), 0.282) and a(ch.p_los(90, "dense_urban"), 0.981)
    assert a(ch.p_los(30, "urban"), 0.493) and a(ch.p_los(70, "urban"), 0.919)
    assert a(ch.p_los(10, "suburban"), 0.782) and a(ch.p_los(90, "rural"), 0.998)   # rural == suburban
    assert a(ch.p_los(3.0, "urban"), 0.246)         # below 10 deg -> nearest reference (10 deg)
    assert a(ch.p_los(34.0, "urban"), 0.493)        # nearest ref angle 30


def test_shadow_fading_and_clutter_tables_6_6_2():
    los, nlos = np.array(True), np.array(False)
    assert ch.sf_sigma_db(10, los, "dense_urban") == 3.5 and ch.sf_sigma_db(10, nlos, "dense_urban") == 15.5
    assert ch.clutter_loss_db(10, nlos, "dense_urban") == 34.3 and ch.clutter_loss_db(90, nlos, "urban") == 25.5
    assert ch.sf_sigma_db(40, nlos, "suburban") == 10.25 and ch.clutter_loss_db(70, nlos, "suburban") == 16.50
    assert ch.clutter_loss_db(50, los, "suburban") == 0.0                 # CL = 0 in LOS


def test_pathloss_composition_deterministic():
    d, el = np.array([3000.0]), np.array([20.0])
    pl_los, los = ch.pathloss_db(d, el, np.array([-5.0]), np.array([0.0]), 3.5e9, "suburban")
    pl_nlos, nl = ch.pathloss_db(d, el, np.array([+5.0]), np.array([0.0]), 3.5e9, "suburban")
    assert los[0] and not nl[0]
    assert abs((pl_nlos - pl_los)[0] - 18.17) < 0.01                      # exactly the clutter loss at 20 deg (zero SF)


def test_rain_negligible_at_n78():
    assert ch.rain_atten_db(np.array([5000.0]), 3.5e9, 50.0)[0] < 0.5   # ~0.2 dB: heavy rain, 5 km

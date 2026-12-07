# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
import numpy as np
from .constants import C


def fspl_db(dist_m, fc_hz):
    return 20 * np.log10(4 * np.pi * np.maximum(dist_m, 1.0) * fc_hz / C)


def noise_dbm(bw_hz: float, nf_db: float = 7.0) -> float:
    return -174.0 + 10 * np.log10(bw_hz) + nf_db

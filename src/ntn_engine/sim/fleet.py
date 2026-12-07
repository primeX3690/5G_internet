# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Drone-gNB fleet digital twin: wind+gusts, battery (voltage model), crash/jam faults, TR38.811-style RF."""
from __future__ import annotations
from collections import deque
from dataclasses import dataclass
import numpy as np
from ..link import noise_dbm
from ..channel import ntn_channel as ch

SOC_CUTOFF = 0.08
N_FEAT = 6
V_FULL, V_EMPTY, CAP_AH = 22.2, 18.5, 16.0         # 6S pack range per spec, 16 Ah
ORIGIN_LAT, ORIGIN_LON = 13.0219, 77.5671           # local frame origin (Bangalore area) for GPS logs
M_PER_DEG = 111_320.0


@dataclass
class Scenario:
    n_drones: int = 5
    n_ues: int = 60
    area_m: float = 8_000.0
    alt_min_m: float = 300.0          # AGL range 100..1500 supported; default keeps coverage realistic
    alt_max_m: float = 1000.0
    loiter_radius_m: float = 300.0
    fc_hz: float = 3.5e9              # n78
    scs_hz: float = 30e3
    bw_hz: float = 20e6
    tx_dbm: float = 36.0
    env: str = "suburban"            # TR 38.811 Table 6.6.x environment (suburban == rural)
    rain_mmph: float = 0.0
    dt: float = 0.5
    horizon_s: float = 600.0
    respawn_s: float = 60.0
    fault_prob: float = 0.6
    precursor_prob: float = 0.8
    crash_share: float = 0.6          # of faults: crash (rest = C2/GPS jamming)
    gust_max_mps: float = 15.0


class Drone:
    def __init__(self, slot, center, sc: Scenario, rng, t_now=0.0, fresh=False):
        self.slot, self.c, self.sc, self.rng = slot, center, sc, rng
        self.alt = rng.uniform(sc.alt_min_m, sc.alt_max_m)
        self.phase = rng.uniform(0, 2 * np.pi)
        self.soc = rng.uniform(0.9, 1.0) if fresh else rng.uniform(0.15, 0.9)
        self.health, self.online, self.off_time, self.reason = 1.0, True, None, None
        self.speed = 18.0
        self.hist: deque = deque(maxlen=int(20.0 / sc.dt))
        has_fault = rng.random() < sc.fault_prob
        self.fault_t = t_now + rng.uniform(min(30.0, 0.1 * sc.horizon_s), sc.horizon_s) if has_fault else None
        self.fault_type = "crash" if rng.random() < sc.crash_share else "jam"
        self.pre = rng.uniform(15, 40) if (self.fault_type == "crash" and rng.random() < sc.precursor_prob) else 0.0
        self.pos, self.vel = np.zeros(3), np.zeros(3)
        self.drain, self.tilt, self.wind_dir, self.heading = 0.0, 0.0, rng.uniform(0, 2 * np.pi), 0.0
        self._move(0.0)

    def _move(self, dt):
        old = self.pos.copy()
        self.phase += self.speed / self.sc.loiter_radius_m * dt
        r = self.sc.loiter_radius_m
        self.pos = np.array([self.c[0] + r * np.cos(self.phase), self.c[1] + r * np.sin(self.phase), self.alt])
        self.heading = self.phase + np.pi / 2
        if dt > 0:
            self.vel = (self.pos - old) / dt + self.rng.normal(0, 0.3, 3)      # + vibration/gust jitter

    def step(self, t, wind):
        if not self.online:
            return
        self._move(self.sc.dt)
        self.drain = (1 / 1500.0) * (1 + (wind / 10.0) ** 2)
        self.soc -= self.sc.dt * self.drain
        self.tilt = min(35.0, 0.07 * wind**2)
        self.wind_dir += self.rng.normal(0, 0.02)
        h = 1.0
        if self.fault_t is not None and self.pre > 0:
            h = 1.0 - 0.7 * float(np.clip((t - (self.fault_t - self.pre)) / self.pre, 0, 1))
        self.health = h
        self.hist.append((t, self.soc + self.rng.normal(0, 0.004), h + self.rng.normal(0, 0.03), wind))
        if self.soc <= SOC_CUTOFF:
            self.online, self.off_time, self.reason = False, t, "battery"
        elif self.fault_t is not None and t >= self.fault_t:
            self.online, self.off_time, self.reason = False, t, self.fault_type

    def voltage(self) -> float:
        s = float(np.clip((self.soc - SOC_CUTOFF) / (1 - SOC_CUTOFF), 0, 1))
        sag = 0.004 * self.drain * CAP_AH * 3600.0          # I*R, R = 4 mOhm (pack+wiring)
        return (V_EMPTY + 0.5) + (V_FULL - V_EMPTY - 0.5) * s**0.6 - sag   # ~22.2 V full -> ~18.5 V at cutoff under load

    def features(self) -> np.ndarray:
        if len(self.hist) < 4:
            return np.array([1.0, 0.0, 1.0, 0.0, 0.0, 1.0])
        ts, soc, h, w = (np.array(x) for x in zip(*self.hist))
        span = max(ts[-1] - ts[0], 1e-6)
        drain_min = float(np.clip((soc[0] - soc[-1]) / span * 60.0, 0.0, 1.0))
        h_slope = float((np.mean(h[-4:]) - np.mean(h[:4])) / span * 10.0)
        tte = float(np.clip((np.mean(soc[-4:]) - SOC_CUTOFF) / max(drain_min / 60.0, 1e-6), 0, 600) / 600.0)
        return np.array([np.mean(soc[-4:]), drain_min, np.mean(h[-4:]), h_slope, float(np.mean(w)), tte])

    def record(self, t, wind, drone_id, t_since_off=0.0) -> dict:
        """One telemetry row (PX4-style fields). After a crash the logger keeps a ballistic descent."""
        alt, status, vz = self.pos[2], "OK", 0.0
        if self.online:
            status = "DEGRADED" if self.health < 0.9 else "OK"
        elif self.reason == "crash":
            alt = max(0.0, self.pos[2] - 0.5 * 9.81 * t_since_off**2); vz = -9.81 * t_since_off
            status = "CRASHED" if alt <= 0 else "CRASHING"
        elif self.reason == "jam":
            status = "JAMMED"
        else:
            status = "BATT_CUTOFF"
        lat = ORIGIN_LAT + self.pos[1] / M_PER_DEG
        lon = ORIGIN_LON + self.pos[0] / (M_PER_DEG * np.cos(np.radians(ORIGIN_LAT)))
        rel = self.wind_dir - self.heading
        jam = self.reason == "jam" and not self.online
        return dict(t=round(t, 2), drone_id=drone_id, lat=round(lat, 7), lon=round(lon, 7), alt_agl_m=round(float(alt), 2),
                    x_m=round(float(self.pos[0]), 2), y_m=round(float(self.pos[1]), 2),
                    speed_mps=round(float(np.linalg.norm(self.vel[:2])), 2), vz_mps=round(vz, 2),
                    pitch_deg=round(float(self.tilt * np.cos(rel) + self.rng.normal(0, 0.4)), 2),
                    roll_deg=round(float(self.tilt * np.sin(rel) + self.rng.normal(0, 0.4)), 2),
                    yaw_deg=round(float(np.degrees(self.heading) % 360), 1),
                    wind_mps=round(float(wind), 2), batt_v=round(self.voltage(), 3),
                    batt_a=round(float(self.drain * CAP_AH * 3600.0), 1), soc=round(float(self.soc), 4),
                    vib_health=round(float(self.health), 3), gps_fix=0 if jam else 1, c2_link=0 if jam else 1,
                    status=status)


class Fleet:
    def __init__(self, sc: Scenario, seed: int):
        self.sc, self.rng, self.t = sc, np.random.default_rng(seed), 0.0
        g = int(np.ceil(np.sqrt(sc.n_drones)))
        cells = [(i, j) for i in range(g) for j in range(g)][: sc.n_drones]
        self.centers = [np.array([(i + 0.5) * sc.area_m / g, (j + 0.5) * sc.area_m / g]) for i, j in cells]
        self.drones = [Drone(k, self.centers[k], sc, self.rng) for k in range(sc.n_drones)]
        self.respawn_at = [None] * sc.n_drones
        self.ue_pos = self.rng.uniform(0, sc.area_m, size=(sc.n_ues, 2))
        shp = (sc.n_ues, sc.n_drones)
        self.shadow_n, self.los_u = self.rng.normal(size=shp), self.rng.normal(size=shp)
        self.wind, self.gust, self.gust_left, self.gust_len, self.gust_amp = 6.0, 0.0, 0.0, 1.0, 0.0
        self.noise = noise_dbm(sc.bw_hz)
        self.events: list[tuple[float, int, str]] = []

    def step(self):
        sc, r = self.sc, self.rng
        self.t += sc.dt
        # OU mean wind + Poisson gust bursts (raised-cosine, peak capped at gust_max)
        self.base_w = float(np.clip(getattr(self, "base_w", 6.0) + 0.05 * (6.0 - getattr(self, "base_w", 6.0)) * sc.dt
                                    + 0.5 * np.sqrt(sc.dt) * r.normal(), 0, 12))
        if self.gust_left <= 0 and r.random() < 0.01:
            self.gust_len, self.gust_left, self.gust_amp = r.uniform(5, 15), 0.0, r.uniform(3, sc.gust_max_mps - 6)
            self.gust_left = self.gust_len
        g = 0.0
        if self.gust_left > 0:
            g = self.gust_amp * 0.5 * (1 - np.cos(2 * np.pi * (1 - self.gust_left / self.gust_len)))
            self.gust_left -= sc.dt
        self.wind = float(np.clip(self.base_w + g, 0, sc.gust_max_mps))
        for k, d in enumerate(self.drones):
            was = d.online
            d.step(self.t, max(0.0, self.wind + r.normal(0, 0.8)))
            if was and not d.online:
                self.events.append((self.t, k, d.reason)); self.respawn_at[k] = self.t + sc.respawn_s
            if not d.online and self.respawn_at[k] is not None and self.t >= self.respawn_at[k]:
                self.drones[k] = Drone(k, self.centers[k], sc, r, t_now=self.t, fresh=True)
                self.respawn_at[k] = None
        rho = 0.98; s = np.sqrt(1 - rho**2)
        self.shadow_n = rho * self.shadow_n + s * r.normal(size=self.shadow_n.shape)
        self.los_u = 0.995 * self.los_u + np.sqrt(1 - 0.995**2) * r.normal(size=self.los_u.shape)

    @property
    def online(self) -> np.ndarray:
        return np.array([d.online for d in self.drones])

    def telemetry(self) -> np.ndarray:
        return np.array([d.features() for d in self.drones])

    def _geometry(self):
        sc = self.sc
        dxy = np.stack([self.ue_pos - d.pos[:2] for d in self.drones], axis=1)          # [u,d,2]
        h = np.array([d.pos[2] for d in self.drones])[None, :]
        horiz = np.linalg.norm(dxy, axis=-1)
        return np.sqrt(horiz**2 + h**2), np.degrees(np.arctan2(h, np.maximum(horiz, 1.0)))

    def sinr_db(self) -> np.ndarray:
        """SINR[u, d] if UE u were served by drone d (others interfere, reuse-1)."""
        sc = self.sc
        dist, el = self._geometry()
        pl, _ = ch.pathloss_db(dist, el, self.los_u, self.shadow_n, sc.fc_hz, sc.env, sc.rain_mmph)
        P = 10 ** ((sc.tx_dbm - pl) / 10)
        P[:, ~self.online] = 0.0
        n = 10 ** (self.noise / 10)
        sinr = P / (n + P.sum(1, keepdims=True) - P)
        out = 10 * np.log10(np.maximum(sinr, 1e-12))
        out[:, ~self.online] = -200.0
        return out

    def doppler_hz(self) -> np.ndarray:
        ue3 = np.concatenate([self.ue_pos, np.zeros((len(self.ue_pos), 1))], axis=1)
        out = np.zeros((len(ue3), len(self.drones)))
        for k, d in enumerate(self.drones):
            out[:, k] = ch.doppler_hz(self.sc.fc_hz, ue3, d.pos[None, :], d.vel[None, :])
        return out

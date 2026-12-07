# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""PX4 ULog -> PRIME telemetry schema (1 Hz CSV + events JSON) with an explicit field-coverage report.

Mapping (uORB topic.field -> column); anything not present in the log is left BLANK (never invented):
  vehicle_global_position.lat/lon/alt | vehicle_local_position.ref_lat/ref_lon + x,y (fallback), -z (alt), vx,vy,vz
  vehicle_attitude.q[0..3] -> roll/pitch/yaw     battery_status.voltage_v/current_a/remaining -> batt_v/batt_a/soc
  wind_estimate.windspeed_north/east -> wind_mps  vehicle_gps_position.fix_type -> gps_fix (else local-position xy_valid)
  telemetry_status.rssi (>0) / heartbeat -> c2_link     vehicle_status.failsafe/arming_state -> status
  sensor_combined.accelerometer_m_s2 -> vib_rms_mps2 (1 s rms of |a|-mean) and vib_health = proxy 1 - min(rms/10, 1)  [heuristic]
"""
from __future__ import annotations
import csv, json, math
import numpy as np

COLS = ["t", "drone_id", "lat", "lon", "alt_agl_m", "x_m", "y_m", "speed_mps", "vz_mps", "pitch_deg", "roll_deg", "yaw_deg", "wind_mps",
        "batt_v", "batt_a", "soc", "vib_rms_mps2", "vib_health", "gps_fix", "c2_link", "status", "sortie"]


def quat_to_euler_deg(q: np.ndarray):
    q0, q1, q2, q3 = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1**2 + q2**2))
    pitch = np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1))
    yaw = np.arctan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2**2 + q3**2))
    return np.degrees(roll), np.degrees(pitch), np.degrees(yaw) % 360.0


def resample(t_src: np.ndarray, y: np.ndarray, t_grid: np.ndarray, circular_deg=False) -> np.ndarray:
    if len(t_src) < 2:
        return np.full_like(t_grid, np.nan, dtype=float)
    if circular_deg:
        r = np.radians(y); c, s = np.interp(t_grid, t_src, np.cos(r)), np.interp(t_grid, t_src, np.sin(r))
        out = np.degrees(np.arctan2(s, c)) % 360.0
    else:
        out = np.interp(t_grid, t_src, y.astype(float))
    out[(t_grid < t_src[0]) | (t_grid > t_src[-1])] = np.nan
    return out


def ulog_to_rows(path: str, drone_id: int = 0, hz: float = 1.0):
    from pyulog import ULog
    u = ULog(path)
    sec = lambda d: (d.data["timestamp"] - u.start_timestamp) / 1e6
    ds = {}
    for d in u.data_list:
        ds.setdefault(d.name, d)                       # first instance (multi_id 0)
    t_end = (u.last_timestamp - u.start_timestamp) / 1e6
    grid = np.arange(0.0, t_end, 1.0 / hz)
    def g(name, col, **k):
        if name not in ds or col not in ds[name].data:
            return np.full_like(grid, np.nan)
        ts, y = sec(ds[name]), ds[name].data[col]
        ok = (ts >= -1.0) & (ts <= t_end + 1.0)          # some logs carry garbage timestamps (e.g. 1.8e13 s) - drop them
        return resample(ts[ok], y[ok], grid, **k)
    cov = {}
    lat = lon = np.full_like(grid, np.nan)
    if "vehicle_global_position" in ds:
        lat, lon = g("vehicle_global_position", "lat"), g("vehicle_global_position", "lon")
    x, y, z = g("vehicle_local_position", "x"), g("vehicle_local_position", "y"), g("vehicle_local_position", "z")
    if np.isnan(lat).all() and "vehicle_local_position" in ds and "ref_lat" in ds["vehicle_local_position"].data:
        rl, rn = float(np.nanmedian(ds["vehicle_local_position"].data["ref_lat"])), float(np.nanmedian(ds["vehicle_local_position"].data["ref_lon"]))
        lat = rl + y / 111_320.0; lon = rn + x / (111_320.0 * math.cos(math.radians(rl)))
    vx, vy, vz = g("vehicle_local_position", "vx"), g("vehicle_local_position", "vy"), g("vehicle_local_position", "vz")
    roll = pitch = yaw = np.full_like(grid, np.nan)
    if "vehicle_attitude" in ds:
        a = ds["vehicle_attitude"].data; q = np.stack([a[f"q[{i}]"] for i in range(4)], 1); r_, p_, y_ = quat_to_euler_deg(q); ts = sec(ds["vehicle_attitude"])
        roll, pitch, yaw = resample(ts, r_, grid), resample(ts, p_, grid), resample(ts, y_, grid, circular_deg=True)
    batt_v, batt_a, soc = g("battery_status", "voltage_v"), g("battery_status", "current_a"), g("battery_status", "remaining")
    wn, we = g("wind_estimate", "windspeed_north"), g("wind_estimate", "windspeed_east")
    wind = np.hypot(wn, we)
    vib = np.full_like(grid, np.nan)
    if "sensor_combined" in ds and "accelerometer_m_s2[0]" in ds["sensor_combined"].data:
        a = ds["sensor_combined"].data; ts = sec(ds["sensor_combined"])
        mag = np.sqrt(sum(a[f"accelerometer_m_s2[{i}]"].astype(float) ** 2 for i in range(3)))
        for i, tg in enumerate(grid):
            m = (ts >= tg - 0.5) & (ts < tg + 0.5)
            if m.sum() > 5:
                vib[i] = float(np.std(mag[m]))
    c2 = np.full_like(grid, np.nan)
    if "telemetry_status" in ds and "rssi" in ds["telemetry_status"].data:
        rs = g("telemetry_status", "rssi"); c2 = (rs > 0).astype(float); c2[np.isnan(rs)] = np.nan
    gps = g("vehicle_gps_position", "fix_type")
    if np.isnan(gps).all() and "vehicle_local_position" in ds and "xy_valid" in ds["vehicle_local_position"].data:
        gps = g("vehicle_local_position", "xy_valid")
    fs, arm = g("vehicle_status", "failsafe"), g("vehicle_status", "arming_state")
    status = ["OK" if (np.isnan(f) or f == 0) else "FAILSAFE" for f in fs]
    speed = np.hypot(vx, vy)
    cols = dict(lat=lat, lon=lon, alt_agl_m=-z, x_m=x, y_m=y, speed_mps=speed, vz_mps=-vz, pitch_deg=pitch, roll_deg=roll, yaw_deg=yaw,
                wind_mps=wind, batt_v=batt_v, batt_a=batt_a, soc=soc, vib_rms_mps2=vib, vib_health=1 - np.minimum(vib / 10.0, 1.0),
                gps_fix=gps, c2_link=c2)
    rows = []
    for i, t in enumerate(grid):
        r = {"t": round(float(t), 2), "drone_id": drone_id, "status": status[i], "sortie": 0}
        for k, v in cols.items():
            r[k] = "" if np.isnan(v[i]) else round(float(v[i]), 6)
        rows.append(r)
    report = {k: round(float(np.mean([r[k] != "" for r in rows])), 3) for k in cols}
    events = [dict(t=float(grid[i]), drone_id=drone_id, type="failsafe") for i in range(1, len(grid)) if status[i] == "FAILSAFE" and status[i - 1] != "FAILSAFE"]
    sp = np.nan_to_num(speed); alt = np.nan_to_num(-z)
    moved = bool(sp.max() > 1.0 or (alt.max() - alt.min()) > 2.0)
    armed = None
    if "actuator_outputs" in ds and "output[0]" in ds["actuator_outputs"].data:
        armed = float(np.mean(np.max(np.stack([ds["actuator_outputs"].data[f"output[{i}]"] for i in range(4)], 1), 1) > 1100))
    info = dict(topics=sorted(ds), duration_s=t_end, flight_detected=moved and (armed is None or armed > 0.05), motion_detected=moved,
                motors_active_fraction=armed)
    return rows, report, events, info


def write_outputs(rows, events, csv_path, events_path, source):
    with open(csv_path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLS); w.writeheader(); w.writerows(rows)
    json.dump(dict(source=source, columns=COLS, events=events), open(events_path, "w"), indent=1)

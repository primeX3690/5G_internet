#!/usr/bin/env python3
# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Real-time LEO satellite channel on ZeroMQ cf32 IQ streams: delay, Doppler, relative path loss, AWGN.

Sits between two radios (or gNB and UE virtual radios):

   gNB TX (REP :2000) <-REQ- [DL channel] -REP :2100-> UE RX
   UE  TX (REP :2101) <-REQ- [UL channel] -REP :2001-> gNB RX

Time is derived from the SAMPLE COUNT, so results are repeatable and independent of host jitter.

Path loss is applied RELATIVE to the loss at the best point of the pass: absolute space loss (~160 dB) cannot be
represented in a digital IQ stream. Set the absolute level with SDR gain and cabled attenuators.

LAB SAFETY: connect SDRs by coax through attenuators. Do not radiate in satellite/cellular bands without a licence
(India: WPC experimental licence).
"""
from __future__ import annotations

import argparse
import ctypes
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from ntn_engine.channel.ntn_channel import pathloss_db                      # noqa: E402
from ntn_engine.constants import C                                          # noqa: E402
from ntn_engine.doppler import range_rate, doppler_hz                       # noqa: E402
from ntn_engine.geometry import LEOSatellite, lla_to_ecef, look_angles      # noqa: E402


def _load_kernel():
    """c_core/libntn_chan.so (make -C c_core chan); None -> numpy path."""
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "c_core")
    path = os.path.join(here, "ntn_chan.dll" if os.name == "nt" else "libntn_chan.so")
    if not os.path.exists(path):
        return None
    f = ctypes.CDLL(path).ntn_chan_block
    d, fl, i64 = ctypes.c_double, ctypes.c_float, ctypes.c_int64
    f.restype = d
    f.argtypes = [ctypes.c_void_p, i64, i64, ctypes.c_int32, d, d, d, d, d, fl, fl, ctypes.c_void_p]
    return f


class LeoChannel:
    """Channel state at time t for one ground terminal and one satellite pass."""

    def __init__(self, fc_hz, ue_lla=(26.76, 83.37, 80.0), alt_m=600e3, inc_deg=53.0, raan_deg=None, phase_deg=None,
                 env="suburban", min_elev_deg=10.0, delay_ms=None, feeder_ms=0.0, precomp="none",
                 ref_offset_km=10.0, seed=1):
        self.fc, self.env, self.min_el = fc_hz, env, min_elev_deg
        self.delay_fixed = None if delay_ms is None else delay_ms / 1e3
        self.feeder = feeder_ms / 1e3
        self.precomp = precomp
        self.follow = None                                # (delay_s, doppler_hz) pushed by the live bridge
        self.ue = lla_to_ecef(*ue_lla)
        self.ref = lla_to_ecef(ue_lla[0] + ref_offset_km / 111.2, ue_lla[1], 0.0)
        if raan_deg is None or phase_deg is None:
            raan_deg, phase_deg = self._find_pass(alt_m, inc_deg, ue_lla)
        self.sat = LEOSatellite(alt_m, inc_deg, raan_deg, phase_deg)
        # start the run where the satellite rises above the mask; t = 0 is closest approach for the found pass
        self.t0 = 0.0
        while self.t0 > -900 and look_angles(self.ue, self.sat.pos_vel(self.t0 - 1.0)[0])[1] >= min_elev_deg:
            self.t0 -= 1.0
        rng = [look_angles(self.ue, self.sat.pos_vel(float(t))[0]) for t in range(int(self.t0), int(-self.t0) + 1, 5)]
        best = max(rng, key=lambda x: x[1])
        self.pl_ref = self._pathloss(best[0], best[1], 0.0, 0.0)
        r = np.random.default_rng(seed)
        self._los_z, self._sh = r.standard_normal(), r.standard_normal()
        self._rng, self._t_fade = r, 0.0

    def _find_pass(self, alt_m, inc_deg, ue_lla):
        best = (-90.0, 0.0, 0.0)
        for raan in np.arange(0, 360, 5.0):
            for ph in np.arange(0, 360, 2.0):
                el = look_angles(self.ue, LEOSatellite(alt_m, inc_deg, raan, ph).pos_vel(0.0)[0])[1]
                if el > best[0]:
                    best = (el, float(raan), float(ph))
        return best[1], best[2]

    def _pathloss(self, dist_m, elev_deg, los_z, shadow):
        pl, _ = pathloss_db(dist_m, elev_deg, los_z, shadow, self.fc, self.env)
        return float(pl)

    def state(self, t_run_s: float):
        """-> (delay_s, frequency_offset_hz, gain_linear_amplitude, elevation_deg)"""
        if self.follow is not None:                       # satellite and vehicle come from mavlink_live
            delay, f = self.follow
            return (self.delay_fixed if self.delay_fixed is not None else delay + self.feeder), f, 1.0, float("nan")
        t = self.t0 + t_run_s
        p, v = self.sat.pos_vel(t)
        rr, r = range_rate(self.ue, np.zeros(3), p, v)
        _, elev, _ = look_angles(self.ue, p)
        f = doppler_hz(self.fc, rr)
        if self.precomp == "ideal":                       # gNB removes the Doppler of the cell reference point
            f -= doppler_hz(self.fc, range_rate(self.ref, np.zeros(3), p, v)[0])
        delay = self.delay_fixed if self.delay_fixed is not None else r / C + self.feeder
        steps = int(t_run_s - self._t_fade)
        for _ in range(min(max(steps, 0), 100)):          # AR(1) shadowing, 1 s step, ~10 s correlation
            a = np.exp(-0.1)
            self._sh = a * self._sh + np.sqrt(1 - a * a) * self._rng.standard_normal()
        if steps > 0:
            self._t_fade += steps
        if elev < self.min_el:
            return delay, f, 0.0, elev
        loss = self._pathloss(r, elev, self._los_z, self._sh) - self.pl_ref
        return delay, f, float(10 ** (-max(loss, 0.0) / 20)), elev


class DelayDopplerLine:
    """Streaming fractional delay (cubic Lagrange) + continuous-phase frequency shift + gain + AWGN."""

    def __init__(self, fs_hz: float, channel: LeoChannel, max_delay_s=0.06, noise_rms=0.0, update_s=0.005, seed=2,
                 use_c=True, taps=None):
        self.fs, self.ch, self.noise_rms = fs_hz, channel, noise_rms
        self.kernel = _load_kernel() if use_c else None
        self.upd = max(1, int(update_s * fs_hz))
        self.max_d = int(max_delay_s * fs_hz) + 8
        self.buf = np.zeros(self.max_d, np.complex64)     # history: the most recent max_d input samples
        self.n = 0                                        # samples produced so far
        self.phase = 0.0
        self._prev = channel.state(0.0)
        self._rng = np.random.default_rng(seed)
        self.fir = None                                   # static multipath: [(excess_delay_ns, power_db), ...]
        if taps:
            idx = [int(round(d * 1e-9 * fs_hz)) for d, _ in taps]
            h = np.zeros(max(idx) + 1, np.complex64)
            for k, (i, (_, p)) in enumerate(zip(idx, taps)):
                h[i] += 10 ** (p / 20) * (1 if k == 0 else np.exp(2j * np.pi * self._rng.random()))
            self.fir = h / np.linalg.norm(h)
            self._tail = np.zeros(len(h) - 1, np.complex64)

    def process(self, x: np.ndarray) -> np.ndarray:
        if self.fir is not None:
            z = np.concatenate([self._tail, x])
            self._tail = z[len(z) - len(self._tail):].copy()
            x = np.convolve(z, self.fir, "valid").astype(np.complex64)
        out = np.empty(len(x), np.complex64)
        # history + input are joined ONCE per call (not per sub-block): the history is tens of ms long
        work = np.ascontiguousarray(np.concatenate([self.buf, x]), np.complex64)
        for i in range(0, len(x), self.upd):
            self._block(work, self.max_d + i, out[i:i + self.upd])
        self.buf = work[-self.max_d:].copy()
        return out

    def _block(self, work, hist, out):
        """Fill `out` for the input samples work[hist : hist + len(out)]."""
        n = len(out)
        d0, f0, g0, _ = self._prev
        cur = self.ch.state((self.n + n) / self.fs)
        d1, f1, g1, _ = cur
        ramp = np.arange(n) / n
        delay = (d0 + (d1 - d0) * ramp) * self.fs
        if delay.max() > self.max_d - 4:
            raise ValueError("channel delay exceeds max_delay_s")
        if delay.min() < 0:
            raise ValueError("negative delay")
        top = hist + n - 1
        if self.kernel is not None:
            w0, w1 = 2 * np.pi * f0 / self.fs, 2 * np.pi * f1 / self.fs
            self.phase = self.kernel(work.ctypes.data, top, hist, n, d0 * self.fs, d1 * self.fs, w0, w1,
                                     self.phase, g0, g1, out.ctypes.data)
        else:
            pos = hist + np.arange(n) - delay
            k = np.floor(pos).astype(np.int64)
            u = (pos - k).astype(np.float32)
            ym1, y0 = work[k - 1], work[k]
            y1, y2 = work[np.minimum(k + 1, top)], work[np.minimum(k + 2, top)]
            y = (ym1 * (-u * (u - 1) * (u - 2) / 6) + y0 * ((u + 1) * (u - 1) * (u - 2) / 2)
                 + y1 * (-(u + 1) * u * (u - 2) / 2) + y2 * ((u + 1) * u * (u - 1) / 6))
            f = f0 + (f1 - f0) * ramp
            ph = self.phase + 2 * np.pi * np.cumsum(f) / self.fs
            self.phase = float(ph[-1] % (2 * np.pi))
            gain = (g0 + (g1 - g0) * ramp).astype(np.float32)
            out[:] = (y * np.exp(1j * ph).astype(np.complex64) * gain).astype(np.complex64)
        if self.noise_rms > 0:
            s = self.noise_rms / np.sqrt(2)
            out += (self._rng.standard_normal(n) * s + 1j * self._rng.standard_normal(n) * s).astype(np.complex64)
        self.n += n
        self._prev = cur
        return out


class ZmqLink(threading.Thread):
    """One direction. Downstream REQ -> pull from upstream REP -> impair -> reply. Same protocol as the
    srsRAN / OCUDU ZMQ radio and GNU Radio's REQ source / REP sink."""

    def __init__(self, name, upstream: str, listen: str, line: DelayDopplerLine, stop: threading.Event):
        super().__init__(daemon=True, name=name)
        self.upstream, self.listen, self.line, self.stop_evt = upstream, listen, line, stop
        self.samples = 0
        self.busy_s = 0.0
        self.error: Exception | None = None
        import zmq
        self.zmq = zmq
        ctx = zmq.Context.instance()
        self.rep = ctx.socket(zmq.REP)
        self.rep.setsockopt(zmq.LINGER, 0)
        self.rep.bind(listen)                             # bind here so errors surface in the caller
        self.endpoint = self.rep.getsockopt_string(zmq.LAST_ENDPOINT)
        self.req = ctx.socket(zmq.REQ)
        self.req.setsockopt(zmq.LINGER, 0)
        self.req.connect(upstream)

    def _wait(self, sock):
        while not self.stop_evt.is_set():
            if sock.poll(100):
                return True
        return False

    def run(self):
        try:
            while self._wait(self.rep):
                self.rep.recv()
                self.req.send(b"\x00")
                if not self._wait(self.req):
                    break
                x = np.frombuffer(self.req.recv(), np.complex64)
                t = time.perf_counter()
                y = self.line.process(x) if len(x) else x
                self.busy_s += time.perf_counter() - t
                self.samples += len(x)
                self.rep.send(y.tobytes())
        except Exception as e:                            # surfaced by main()
            self.error = e
            self.stop_evt.set()
        finally:
            self.rep.close()
            self.req.close()


def follow_listener(url, channels, stop):
    """Drive both directions from the bridge's "doppler" messages so emulator and bridge see the same satellite."""
    import zmq
    s = zmq.Context.instance().socket(zmq.SUB)
    s.setsockopt(zmq.SUBSCRIBE, b"")
    s.setsockopt(zmq.LINGER, 0)
    s.connect(url)
    while not stop.is_set():
        if s.poll(100):
            m = s.recv_json()
            if m.get("type") == "doppler":
                for ch, scale in channels:
                    ch.follow = (float(m["ta_ue_ms"]) / 2e3, float(m["doppler_hz"]) * scale)
    s.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--srate", type=float, default=5.76e6)
    ap.add_argument("--fc-dl", type=float, default=2185e6)
    ap.add_argument("--fc-ul", type=float, default=1995e6)
    ap.add_argument("--ue", type=float, nargs=3, default=[26.76, 83.37, 80.0], metavar=("LAT", "LON", "ALT"))
    ap.add_argument("--alt-km", type=float, default=600.0)
    ap.add_argument("--delay-ms", type=float, help="fixed one-way delay (e.g. 20..40); default = from geometry")
    ap.add_argument("--feeder-ms", type=float, default=0.0, help="extra one-way feeder delay added to geometry")
    ap.add_argument("--precomp", choices=["none", "ideal"], default="none")
    ap.add_argument("--follow", help="take delay/Doppler from mavlink_live --zmq-pub, e.g. tcp://127.0.0.1:5556")
    ap.add_argument("--taps", help="static multipath, delay_ns:power_db,... e.g. 0:0,200:-9,500:-15")
    ap.add_argument("--noise-rms", type=float, default=0.0)
    ap.add_argument("--env", default="suburban", choices=["suburban", "urban", "dense_urban", "rural"])
    ap.add_argument("--dl-in", default="tcp://127.0.0.1:2000")
    ap.add_argument("--dl-out", default="tcp://*:2100")
    ap.add_argument("--ul-in", default="tcp://127.0.0.1:2101")
    ap.add_argument("--ul-out", default="tcp://*:2001")
    a = ap.parse_args(argv)
    stop = threading.Event()
    kw = dict(ue_lla=tuple(a.ue), alt_m=a.alt_km * 1e3, delay_ms=a.delay_ms, feeder_ms=a.feeder_ms,
              precomp=a.precomp, env=a.env)
    dl = LeoChannel(a.fc_dl, **kw)
    ul = LeoChannel(a.fc_ul, **kw)
    taps = [tuple(map(float, t.split(":"))) for t in a.taps.split(",")] if a.taps else None
    links = [ZmqLink("dl", a.dl_in, a.dl_out, DelayDopplerLine(a.srate, dl, noise_rms=a.noise_rms, taps=taps), stop),
             ZmqLink("ul", a.ul_in, a.ul_out, DelayDopplerLine(a.srate, ul, noise_rms=a.noise_rms, seed=3, taps=taps), stop)]
    if a.follow:                                          # --fc-dl must equal the bridge's --fc-hz
        threading.Thread(target=follow_listener, args=(a.follow, [(dl, 1.0), (ul, a.fc_ul / a.fc_dl)], stop),
                         daemon=True).start()
    for l in links:
        l.start()
    print(f"channel up: {a.srate / 1e6} Msps, pass starts at elevation mask, precomp={a.precomp}", flush=True)
    try:
        while not stop.wait(2.0):
            for l, ch in zip(links, (dl, ul)):
                if l.samples:
                    t = l.samples / a.srate
                    d, f, g, el = ch.state(t)
                    rt = t / max(l.busy_s, 1e-9)
                    print(f"{l.name}: t={t:6.1f}s el={el:5.1f} delay={d * 1e3:6.2f}ms f={f / 1e3:+7.2f}kHz "
                          f"gain={20 * np.log10(max(g, 1e-6)):6.1f}dB dsp_speed={rt:.1f}x realtime", flush=True)
    except KeyboardInterrupt:
        stop.set()
    for l in links:
        l.join(2.0)
        if l.error:
            raise l.error


if __name__ == "__main__":
    main()

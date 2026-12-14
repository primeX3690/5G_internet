import importlib.util, pathlib, shutil, subprocess, threading
import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("rfemu", ROOT / "scripts" / "rf_channel_emulator.py")
emu = importlib.util.module_from_spec(spec); spec.loader.exec_module(emu)

FS = 1.0e6


class Const:
    def __init__(self, delay=0.025, f=12_345.0, g=0.5):
        self.v = (delay, f, g, 45.0)

    def state(self, t):
        return self.v


def tone(n, f=1000.0):
    return np.exp(2j * np.pi * f * np.arange(n) / FS).astype(np.complex64)


def test_delay_doppler_gain_are_sample_accurate():
    line = emu.DelayDopplerLine(FS, Const())
    y = line.process(tone(60_000))
    assert np.abs(y[:24_990]).max() < 1e-6                       # nothing before the 25 ms delay
    seg = y[26_000:60_000]
    np.testing.assert_allclose(np.abs(seg), 0.5, atol=1e-3)
    f = np.angle(np.mean(seg[1:] * np.conj(seg[:-1]))) * FS / (2 * np.pi)
    assert f == pytest.approx(1000.0 + 12_345.0, abs=0.5)


def test_block_size_does_not_change_output():
    x = tone(50_000)
    a = emu.DelayDopplerLine(FS, Const()).process(x)
    line = emu.DelayDopplerLine(FS, Const())
    b = np.concatenate([line.process(x[i:i + 1000]) for i in range(0, len(x), 1000)])
    np.testing.assert_allclose(a, b, atol=2e-3)


def test_leo_pass_is_physical():
    ch = emu.LeoChannel(2.185e9)
    d0, f0, g0, el0 = ch.state(0.0)
    mid = ch.state(-ch.t0)
    end = ch.state(-2 * ch.t0 - 1)
    assert el0 == pytest.approx(10.0, abs=1.0) and mid[3] > 60
    assert f0 > 20e3 and end[1] < -20e3                          # approaching then receding
    assert mid[0] < d0 and 1.9e-3 < mid[0] < 3e-3 and mid[2] > g0
    ideal = emu.LeoChannel(2.185e9, precomp="ideal")
    assert abs(ideal.state(0.0)[1]) < 500


def test_zmq_radio_protocol_end_to_end():
    zmq = pytest.importorskip("zmq")
    ctx = zmq.Context.instance()
    src = ctx.socket(zmq.REP); port = src.bind_to_random_port("tcp://127.0.0.1")
    stop = threading.Event()
    x = tone(40_000)

    def radio_tx():
        sent = 0
        while not stop.is_set():
            if src.poll(50):
                src.recv(); src.send(x[sent:sent + 1000].tobytes()); sent += 1000

    tx = threading.Thread(target=radio_tx, daemon=True); tx.start()
    link = emu.ZmqLink("dl", f"tcp://127.0.0.1:{port}", "tcp://127.0.0.1:*",
                       emu.DelayDopplerLine(FS, Const(delay=0.005)), stop)
    link.start()
    sink = ctx.socket(zmq.REQ); sink.connect(link.endpoint)
    got = []
    for _ in range(30):
        sink.send(b"\x00"); assert sink.poll(3000); got.append(np.frombuffer(sink.recv(), np.complex64))
    stop.set(); link.join(2); tx.join(2); sink.close(linger=0); src.close(linger=0)
    y = np.concatenate(got)
    assert len(y) == 30_000 and link.error is None
    ref = emu.DelayDopplerLine(FS, Const(delay=0.005)).process(x[:30_000])
    np.testing.assert_allclose(y, ref, atol=2e-3)


def test_c_kernel_matches_numpy(tmp_path):
    if shutil.which("gcc") is None:
        pytest.skip("no gcc")
    subprocess.run(["make", "chan"], cwd=ROOT / "c_core", check=True, capture_output=True)
    x = (np.random.default_rng(0).standard_normal(100_000) + 0j).astype(np.complex64)
    a = emu.DelayDopplerLine(FS, emu.LeoChannel(2.185e9), use_c=True)
    b = emu.DelayDopplerLine(FS, emu.LeoChannel(2.185e9), use_c=False)
    assert a.kernel is not None
    np.testing.assert_allclose(a.process(x), b.process(x), atol=2e-3)


def test_follow_mode_uses_bridge_values():
    ch = emu.LeoChannel(2.0e9)
    ch.follow = (0.004, -15_000.0)
    d, f, g, _ = ch.state(12.0)
    assert (d, f, g) == (0.004, -15_000.0, 1.0)


def test_multipath_impulse_response_is_streaming_safe():
    line = emu.DelayDopplerLine(FS, Const(delay=0.0, f=0.0, g=1.0), taps=[(0, 0), (3000, -6)])
    x = np.zeros(200, np.complex64); x[99] = 1
    y = np.concatenate([line.process(x[:100]), line.process(x[100:])])    # tap crosses the block edge
    assert abs(y[99]) == pytest.approx(0.894, abs=1e-3) and abs(y[102]) == pytest.approx(0.448, abs=1e-3)

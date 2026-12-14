"""RT loop logic (ctypes, deterministic time) and the HITL daemon over real UDP with real MAVLink frames."""
import ctypes as C, json, pathlib, shutil, socket, subprocess, sys, time
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(shutil.which("gcc") is None or sys.platform != "linux", reason="Linux + gcc")

SHIM = r'''
#include "rt_loop.h"
static ntn_rt_t rt;
int init(int n, int policy){ ntn_rt_cfg_t c; ntn_rt_default_cfg(&c); c.use_policy=policy; return ntn_rt_init(&rt,&c,n); }
int cell(double t,int i,double s){ return ntn_rt_feed_cell(&rt,t,i,-90,s); }
int pos(double t,double lat){ return ntn_rt_feed_pos(&rt,t,lat,83.37,100,10,0,0); }
void step(double t,int *o,double *d){ ntn_rt_out_t r; ntn_rt_step(&rt,t,0,&r);
  o[0]=r.state;o[1]=r.serving;o[2]=r.handover;o[3]=r.source; d[0]=r.lat_deg; d[1]=r.serving_sinr_db; }
'''


@pytest.fixture(scope="module")
def rt(tmp_path_factory):
    d = tmp_path_factory.mktemp("rt"); (d / "shim.c").write_text(SHIM); c = ROOT / "c_core"
    subprocess.run(["gcc", "-std=c99", "-O2", "-shared", "-fPIC", f"-I{c}", "-o", str(d / "rt.so"), str(d / "shim.c"),
                    str(c / "rt_loop.c"), str(c / "ntn_core.c"), "-lm", "-lpthread"], check=True)
    lib = C.CDLL(str(d / "rt.so"))
    lib.cell.argtypes = [C.c_double, C.c_int, C.c_double]; lib.pos.argtypes = [C.c_double] * 2
    lib.step.argtypes = [C.c_double, C.POINTER(C.c_int * 4), C.POINTER(C.c_double * 2)]
    return lib


def step(rt, t):
    o, d = (C.c_int * 4)(), (C.c_double * 2)()
    rt.step(t, C.byref(o), C.byref(d))
    return dict(state=o[0], serving=o[1], handover=o[2], source=o[3], lat=d[0], sinr=d[1])


@pytest.mark.parametrize("policy", [0, 1])
def test_watchdog_fallback_when_serving_signal_dies(rt, policy):
    rt.init(2, policy)
    for k in range(50):
        t = k * 0.02; rt.cell(t, 0, 15); rt.cell(t, 1, 8); r = step(rt, t)
    assert r["serving"] == 0 and r["state"] == 1
    seen = []
    for k in range(50, 130):
        t = k * 0.02; rt.cell(t, 1, 8); seen.append((t, step(rt, t)))
    ho = [(t, r) for t, r in seen if r["handover"]]
    assert len(ho) == 1 and ho[0][1]["serving"] == 1 and ho[0][1]["source"] == 4
    assert 1.95 <= ho[0][0] <= 2.05                                  # last sample 0.98 s + lost_s
    assert any(r["state"] == 2 for t, r in seen if t < 1.9)          # predicting before giving up


def test_no_fallback_to_nowhere_and_prediction(rt):
    rt.init(2, 0)
    for k in range(100):
        t = k * 0.02; rt.cell(t, 0, 20 - 3 * t); rt.pos(t, 26.0 + 10 * t / 111195); r = step(rt, t)
    pred = step(rt, t + 0.2)
    assert pred["state"] == 2 and pred["sinr"] < r["sinr"] and pred["lat"] > r["lat"]
    gone = step(rt, t + 5)
    assert gone["state"] == 3 and gone["handover"] == 0


def test_bad_input_rejected(rt):
    rt.init(2, 0)
    assert rt.cell(1.0, 5, 10) == -1 and rt.cell(1.0, 0, float("nan")) == -1
    assert rt.cell(1.0, 0, 10) == 0 and rt.cell(0.5, 0, 10) == -1


def test_daemon_end_to_end(tmp_path):
    mavlink = pytest.importorskip("pymavlink.dialects.v20.common")
    subprocess.run(["make", "daemon"], cwd=ROOT / "c_core", check=True, capture_output=True)

    def free():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("127.0.0.1", 0)); p = s.getsockname()[1]; s.close(); return p

    fc, modem = free(), free()
    proc = subprocess.Popen([str(ROOT / "c_core" / "ntn_hitl"), "--fc", f"udp:{fc}", "--modem-port", str(modem), "--duration", "2",
                             "--log-dir", str(tmp_path), "--orbit", "0,600000,53,0,0"], stderr=subprocess.PIPE, text=True)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(0.005)
    mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=1); rx = []
    while proc.poll() is None:
        for m in (mav.heartbeat_encode(2, 12, 0, 0, 4), mav.global_position_int_encode(0, 267600000, 833700000, 80000, 0, 100, 0, 0, 0)):
            s.sendto(m.pack(mav), ("127.0.0.1", fc))
        s.sendto(b'{"cell":0,"rsrp_dbm":-90,"sinr_db":12}\n{"cell":1,"rsrp_dbm":-99,"sinr_db":2}\nnot{json}', ("127.0.0.1", modem))
        try:
            rx += mavlink.MAVLink(None).parse_buffer(s.recvfrom(2048)[0]) or []
        except OSError:
            pass
        time.sleep(0.02)
    err = proc.stderr.read()
    assert proc.returncode == 0 and "bad_crc=0" in err, err
    assert {"HEARTBEAT", "STATUSTEXT"} <= {m.get_type() for m in rx}
    ev = [json.loads(l) for l in next(tmp_path.glob("*.jsonl")).read_text().splitlines()]
    assert ev[-1]["serving"] == 0 and ev[-1]["state"] == "OK" and ev[-1]["doppler_hz"] is not None
    assert len(next(tmp_path.glob("*.csv")).read_text().splitlines()) > 80


def test_daemon_modem_authentication(tmp_path):
    import hashlib
    subprocess.run(["make", "daemon"], cwd=ROOT / "c_core", check=True, capture_output=True)
    key = bytes(range(32)); (tmp_path / "k").write_bytes(key)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); probe.bind(("127.0.0.1", 0)); port = probe.getsockname()[1]; probe.close()
    proc = subprocess.Popen([str(ROOT / "c_core" / "ntn_hitl"), "--fc", "udp:0", "--modem-port", str(port), "--modem-key",
                             str(tmp_path / "k"), "--duration", "1", "--log-dir", str(tmp_path)], stderr=subprocess.PIPE, text=True)
    time.sleep(0.3)
    body = f'ts={time.time():.6f}\n{{"cell":0,"rsrp_dbm":-90,"sinr_db":12}}'.encode()
    good = body + b"\nmac=" + hashlib.blake2b(body, key=key, digest_size=32).hexdigest().encode()
    for d in (good, good, body, good[:-1] + (b"0" if good[-1:] != b"0" else b"1")):   # ok, replay, unsigned, forged
        s.sendto(d, ("127.0.0.1", port)); time.sleep(0.05)
    err = proc.communicate(timeout=10)[1]
    assert "modem_ok=1 " in err and "modem_auth_fail=3" in err, err

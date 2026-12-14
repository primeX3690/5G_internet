import ctypes as C, importlib.util, pathlib, shutil, subprocess, time
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
pytest.importorskip("cryptography")
spec = importlib.util.spec_from_file_location("lt", ROOT / "scripts" / "license_tool.py")
lt = importlib.util.module_from_spec(spec); spec.loader.exec_module(lt)
pytestmark = pytest.mark.skipif(shutil.which("gcc") is None, reason="needs gcc on Linux")


class Out(C.Structure):
    _fields_ = [(n, C.c_int32) for n in "state serving handover target mode source online_cells doppler_valid".split()] + \
               [(n, C.c_double) for n in "serving_sinr_db doppler_hz ta_s".split()]


@pytest.fixture(scope="module")
def sdk(tmp_path_factory):
    d = tmp_path_factory.mktemp("sdk")
    lt.keygen(str(d / "vendor.key"), str(d / "pub.h"))
    r = subprocess.run(["make", "sdk", f"PUBKEY={d / 'pub.h'}", f"OUT={d}"], cwd=ROOT / "c_core", capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    lib = C.CDLL(str(d / "libntn_sdk.so"))
    lib.ntn_sdk_strerror.restype = C.c_char_p
    lib.ntn_sdk_open.argtypes = [C.c_char_p, C.c_char_p, C.c_int32, C.c_double, C.POINTER(C.c_void_p)]
    lib.ntn_sdk_feed_cell.argtypes = [C.c_void_p, C.c_double, C.c_int32, C.c_double, C.c_double]
    lib.ntn_sdk_step.argtypes = [C.c_void_p, C.c_double, C.c_double, C.POINTER(Out)]
    lib.ntn_sdk_set_orbit.argtypes = [C.c_void_p, C.c_int32] + [C.c_double] * 4
    lib.ntn_sdk_close.argtypes = [C.c_void_p]
    hwid = subprocess.run([str(d / "ntn_hwid")], capture_output=True, text=True, check=True).stdout.strip()
    return lib, d, hwid


def open_with(sdk, text, state=None, name="t.lic"):
    lib, d, _ = sdk
    (d / name).write_text(text)
    h = C.c_void_p()
    rc = lib.ntn_sdk_open(str(d / name).encode(), str(state).encode() if state else None, 2, 2e9, C.byref(h))
    return rc, h


def lic(sdk, **kw):
    a = dict(private_path=str(sdk[1] / "vendor.key"), customer="Lab A", hwid=sdk[2], expires=int(time.time()) + 3600)
    a.update(kw)
    return lt.issue(**a)


def test_valid_licence_runs_engine(sdk):
    lib = sdk[0]
    rc, h = open_with(sdk, lic(sdk), state=sdk[1] / "state")
    assert rc == 0
    assert lib.ntn_sdk_feed_cell(h, 1.0, 0, -90, 15) == 0 and lib.ntn_sdk_feed_cell(h, 1.0, 1, -100, 3) == 0
    o = Out()
    assert lib.ntn_sdk_step(h, 1.01, time.time(), C.byref(o)) == 0 and o.serving == 0 and o.state == 1
    lib.ntn_sdk_close(h)


def test_rejections(sdk):
    good = lic(sdk)
    assert open_with(sdk, good.replace("customer=Lab A", "customer=Lab B"))[0] == -3          # tampered
    assert open_with(sdk, lic(sdk, hwid="0" * 64))[0] == -4
    assert open_with(sdk, lic(sdk, expires=int(time.time()) - 10))[0] == -5
    assert open_with(sdk, lic(sdk, issued=int(time.time()) + 10 * 86400))[0] == -6
    assert open_with(sdk, "garbage")[0] == -2
    lt.keygen(str(sdk[1] / "other.key"), str(sdk[1] / "other.h"))
    assert open_with(sdk, lic(sdk, private_path=str(sdk[1] / "other.key")))[0] == -3


def test_edited_state_file_and_feature_gate(sdk):
    state = sdk[1] / "s2"
    state.write_text("99999999999 " + "0" * 64 + "\n")
    assert open_with(sdk, lic(sdk), state=state)[0] == -6
    rc, h = open_with(sdk, lic(sdk, features=("handover",)))
    assert rc == 0 and sdk[0].ntn_sdk_set_orbit(h, 0, 6e5, 53, 0, 0) == -101
    sdk[0].ntn_sdk_close(h)


def test_only_public_api_is_exported(sdk):
    out = subprocess.run(["nm", "-D", "--defined-only", str(sdk[1] / "libntn_sdk.so")], capture_output=True, text=True).stdout
    names = [l.split()[-1] for l in out.splitlines() if " T " in l]
    assert names and all(n.startswith("ntn_sdk_") for n in names), names


def test_placeholder_key_rejects_everything(tmp_path):
    subprocess.run(["make", "sdk", f"OUT={tmp_path}"], cwd=ROOT / "c_core", check=True, capture_output=True)
    lib = C.CDLL(str(tmp_path / "libntn_sdk.so"))
    (tmp_path / "x.lic").write_text("PRIME-LIC-1\n")
    h = C.c_void_p()
    assert lib.ntn_sdk_open(str(tmp_path / "x.lic").encode(), None, 2, C.c_double(2e9), C.byref(h)) == -7

# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Native ports (C99, Rust) vs the Python reference via golden vectors. Skipped when the toolchain is missing."""
import pathlib, shutil, subprocess
import numpy as np
import pytest
from ntn_engine.fixedpoint import FxModel

ROOT = pathlib.Path(__file__).resolve().parents[1]


def run(cmd, cwd):
    return subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)


@pytest.mark.skipif(shutil.which("gcc") is None, reason="gcc not available")
def test_c_core_golden_and_selftest():
    r = run(["make", "clean", "all"], ROOT / "c_core"); assert r.returncode == 0, r.stderr
    assert "warning" not in r.stderr, r.stderr
    g = run(["./ntn_golden_test", "../tests/golden/ntn_golden.txt"], ROOT / "c_core")
    assert g.returncode == 0 and "c golden OK" in g.stdout, g.stdout
    s = run(["./ntn_selftest"], ROOT / "c_core"); assert s.returncode == 0 and "PASS" in s.stdout
    run(["make", "clean"], ROOT / "c_core")


@pytest.mark.skipif(shutil.which("rustc") is None, reason="rustc not available")
def test_rust_port_golden(tmp_path):
    lib = tmp_path / "libntn_core.rlib"
    r = run(["rustc", "--edition", "2021", "-O", "--crate-type", "lib", "--crate-name", "ntn_core", "src/lib.rs", "-o", str(lib)], ROOT / "rust")
    assert r.returncode == 0, r.stderr
    exe = tmp_path / "golden"
    r = run(["rustc", "--edition", "2021", "-O", "--test", "tests/golden.rs", "--extern", f"ntn_core={lib}", "-L", str(tmp_path), "-o", str(exe)], ROOT / "rust")
    assert r.returncode == 0, r.stderr
    t = run([str(exe), "--nocapture"], ROOT / "rust"); assert t.returncode == 0 and "rust golden OK" in t.stdout, t.stdout + t.stderr


def test_fixed_point_tracks_float_policy():
    """Quantisation cost: action agreement of the integer network vs the float network on fresh rollouts."""
    from ntn_engine.rl.env import HandoverEnv
    from ntn_engine.rl.ppo import SetPPOAgent
    from ntn_engine.rl.obs import build_obs
    ag = SetPPOAgent.load(ROOT / "models/setppo_v1.npz"); fx = FxModel(ROOT / "models/setppo_v1.npz", ROOT / "models/risk_v0.npz")
    agree = n = 0; rng = np.random.default_rng(3)
    for N in (4, 6, 9):
        env = HandoverEnv(n_drones=N); env.reset(seed=900 + N)
        for _ in range(250):
            rows, pool = build_obs(env.S, env.feats, env.on, max(env.link.serving, 0), env.ctx)
            agree += int(fx.set_act(rows, pool) == ag.act((rows, pool), greedy=True)[0]); n += 1
            _, _, done, _ = env.step(int(rng.integers(env.n_actions)))
            if done: env.reset(seed=int(rng.integers(1e6)))
    assert agree / n >= 0.95, f"fixed vs float agreement {agree}/{n}"

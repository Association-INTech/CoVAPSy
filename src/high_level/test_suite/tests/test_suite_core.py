"""Tests of the measurement suite against the simulated car (no hardware).

    cd src/high_level && uv run --with pytest pytest test_suite/tests -q
"""

from __future__ import annotations

import argparse
import math
import struct

import numpy as np
import pytest

from test_suite import analysis as A
from test_suite.analysis import dynamics, scanmatch
from test_suite.analysis.io import asof_values, load_stream, unwrap_ms
from test_suite.fakes import FakeSMBus, FakeWorld
from test_suite.recorder import RunDir
from test_suite.scip import checksum, data_lines, decode_chars, encode_chars, parse_scan_block


# ------------------------------------------------------------------ codec
def test_scip_roundtrip_and_checksum():
    v = np.array([0, 1, 21, 1234, 65533, 262143], dtype=np.uint32)
    assert np.array_equal(decode_chars(encode_chars(v, 3), 3), v)
    assert checksum(b"00") == ord("P") and checksum(b"99") == ord("b")


@pytest.mark.parametrize("intensity", [False, True])
def test_parse_scan_block(intensity):
    rng = np.random.default_rng(0)
    r = rng.integers(21, 30000, 1081).astype(np.uint32)
    i = rng.integers(0, 8000, 1081).astype(np.uint32)
    payload = encode_chars(np.stack([r, i], 1).reshape(-1) if intensity else r, 3)
    ts = encode_chars(np.array([123456]), 4)
    head = b"ME0000108000000" if intensity else b"MD0000108000000"
    block = head + b"\n99b\n" + ts + bytes([checksum(ts)]) + b"\n" + b"\n".join(data_lines(payload))
    t, rr, ii = parse_scan_block(block, intensity)
    assert t == 123456 and np.array_equal(rr, r)
    assert (ii is None) if not intensity else np.array_equal(ii, i)
    bad = bytearray(block)
    bad[-5] ^= 1  # corrupt one data char -> checksum must catch it
    with pytest.raises(ValueError):
        parse_scan_block(bytes(bad), intensity)


# ------------------------------------------------------------------ recorder / alignment
def test_recorder_chunks_and_reload(tmp_path):
    run = RunDir(tmp_path, "unit")
    w = run.stream("s", chunk_rows=7)
    for k in range(50):
        w.append(t_ns=k, x=float(k), v=np.arange(3) + k, tag="a")
    run.close()
    d = load_stream(run.path, "s")
    assert d["t_ns"].tolist() == list(range(50))
    assert d["v"].shape == (50, 3) and d["tag"][0] == "a"


def test_asof_keeps_age():
    v, age = asof_values(np.array([5, 15, 25]), np.array([10, 20]), np.array([1.0, 2.0]))
    assert np.isnan(v[0]) and v[1] == 1.0 and v[2] == 2.0
    assert age.tolist() == [-1, 5, 5]


def test_unwrap_24bit():
    ts = np.array([(1 << 24) - 50, (1 << 24) - 25, 0, 25])
    assert np.diff(unwrap_ms(ts)).tolist() == [25, 25, 25]


# ------------------------------------------------------------------ fitting
def test_fopdt_recovers_parameters():
    t = np.arange(0, 2, 0.025)
    L, tau, K = 0.08, 0.3, 0.95
    y = 1000 * K * np.where(t > L, 1 - np.exp(-(t - L) / tau), 0) + np.random.default_rng(1).normal(0, 10, t.size)
    f = dynamics.fopdt_fit(t, y, 0.0, 1000.0)
    assert abs(f["dead_time_s"] - L) < 0.02 and abs(f["tau_s"] - tau) < 0.04 and abs(f["K"] - K) < 0.03


def test_icp_point_to_line_recovers_motion():
    w = FakeWorld(pose=(3.0, 3.0, 0.2), seed=3)
    w.T["range_sigma_mm"] = (5.0, 0.0)
    w.T["dropout_p"] = 0.0
    s0 = w.raycast_mm()
    w.x, w.y, w.yaw = 3.0 + 0.03 * math.cos(0.2), 3.0 + 0.03 * math.sin(0.2), 0.2 + 0.02
    s1 = w.raycast_mm()
    p, rmse, n = scanmatch.icp(scanmatch.to_points(s1), scanmatch.to_points(s0))
    assert abs(p[0] - 0.03) < 0.004 and abs(p[1]) < 0.004 and abs(p[2] - 0.02) < 0.001


# ------------------------------------------------------------------ fake firmware behaviour
def test_fake_bus_watchdog_and_unsigned_fork():
    w = FakeWorld(seed=0)
    bus = FakeSMBus(w, 0, 0)
    t = w.t_ns
    w.set_cmd(t, -800.0, 0.0)
    for k in range(1, 60):  # keep commanding for 1.2 s
        w.set_cmd(t + k * 20_000_000, -800.0, 0.0)
    w.advance_to(t + 60 * 20_000_000)
    _, _, fork = struct.unpack("<fff", bytes(bus.read_i2c_block_data(8, 0, 12)))
    assert w.v < -0.3 and fork > 300  # reversing, fork reads positive
    w.advance_to(w.t_ns + 400_000_000)  # no command for 400 ms -> watchdog -> neutral
    assert abs(w.v) < abs(-0.3)


# ------------------------------------------------------------------ end to end on the simulated car
def _args(tmp_path, **kw):
    base = dict(out=str(tmp_path), label="", notes="", dry_run=True, yes=True, no_analyze=True, plots=False,
                lidar_ip="", lidar_port=0, no_intensity=False, beep=False, steer_limit=18.0, guard_mm=600.0,
                guard_s=0.6, wheelbase=0.257, seed=0)
    base.update(kw)
    return argparse.Namespace(**base)


@pytest.mark.slow
def test_e2e_speed_step_identifies_dead_time(tmp_path):
    from test_suite.procedures import proc_speed_step

    a = _args(tmp_path, speeds=[1500.0], repeats=1, step_s=1.5, post_s=1.0, stop="brake", read_sleep=0.005)
    proc_speed_step(a)
    S = A.analyze(a._last_run, plots=False)
    st = S["speed_step"]
    truth = FakeWorld.TRUTH
    assert abs(st["lidar_dead_time_s"]["p50"] - truth["dead_time_s"]) < 0.04
    assert abs(st["lidar_tau_s"]["p50"] - truth["tau_v_s"]) < 0.08
    assert 0.0 <= st["fork_vs_lidar"]["lag_s"] <= 0.08


@pytest.mark.slow
def test_e2e_circle_identifies_steering_gain(tmp_path):
    from test_suite.procedures import proc_circle

    a = _args(tmp_path, speeds=[800.0], angles=[-18.0, 12.0], duration=4.0, straight_s=2.0, read_sleep=0.01)
    proc_circle(a)
    S = A.analyze(a._last_run, plots=False)
    fit = S["circle"]["steer_fit"]
    assert abs(fit["gain"] - FakeWorld.TRUTH["steer_gain"]) < 0.05
    assert "LEFT" in S["circle"]["steer_sign"]


@pytest.mark.slow
def test_e2e_lidar_static_noise_model(tmp_path):
    from test_suite.procedures import proc_lidar_static

    a = _args(tmp_path, duration=3.0, target="far wall", material="", truth_mm=11000.0, truth_beam_deg=0.0,
              incidence_deg=0.0)
    proc_lidar_static(a)
    S = A.analyze(a._last_run, plots=False)
    ls = S["lidar_static"]
    assert abs(ls["truth"]["bias_mm"]) < 30
    assert 0.002 < ls["sigma_fit"]["b"] < 0.006
    assert S["lidar_timing"]["rate_hz"] == pytest.approx(40, rel=0.1)

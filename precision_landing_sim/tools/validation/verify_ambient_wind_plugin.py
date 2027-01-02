#!/usr/bin/env python3
"""Unit test for libAmbientWindPlugin.so (1 kHz Gazebo Harmonic 8.15.0).

Checks:
  1. XB_WIND_ENABLED=0 -> exact 0.000000 N wrench.
  2. Stationary drone at z=2.0 m, V=8 m/s @ 90 deg, gust=0, turb=0, omega=0:
     - rotor drag == 0.000 N (deadband guarantee)
     - Fw_y matches analytical 0.5 * 1.225 * 1.15 * 0.048 * 8^2 = 2.1638 N (<1.5%)
  3. 1-cosine gust (gust=4.0 m/s, T=4.0 s, start=0.2 s, duration=2.2 s):
     - gust_factor reaches > 0.85 and returns to 0.0 after pulse.
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import gz.transport13 as gzt
from gz.msgs10.float_v_pb2 import Float_V

SIM_ROOT = Path(__file__).resolve().parents[2]
PLUGIN_DIR = SIM_ROOT / "plugins/build"
TMP_DIR = Path("/tmp/xb_test_ambient_wind")


def _write_world(gust_start_s: float = 1.5, gust_period_s: float = 4.0) -> Path:
    if TMP_DIR.exists():
        shutil.rmtree(TMP_DIR, ignore_errors=True)
    TMP_DIR.mkdir(parents=True, exist_ok=True)
    world_p = TMP_DIR / "wind_unit.sdf"
    world_p.write_text(
        f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="wind_unit">
    <physics name="1ms" type="ignore">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <model name="test_drone">
      <static>false</static>
      <pose>0 0 2.0 0 0 0</pose>
      <link name="base_link">
        <gravity>false</gravity>
        <inertial><mass>1.8</mass><inertia><ixx>0.02</ixx><iyy>0.02</iyy><izz>0.03</izz></inertia></inertial>
      </link>
      <plugin filename="libAmbientWindPlugin.so" name="xb_aero::AmbientWindPlugin">
        <dock_model_name>none_dock</dock_model_name>
        <gust_start_s>{gust_start_s:.2f}</gust_start_s>
        <gust_period_s>{gust_period_s:.2f}</gust_period_s>
      </plugin>
    </model>
  </world>
</sdf>
""",
        encoding="utf-8",
    )
    return world_p


def _run_case(name: str, wind_env: dict[str, str], sim_stop_s: float, gust_start_s: float = 1.5, gust_period_s: float = 4.0) -> list[list[float]]:
    world_p = _write_world(gust_start_s=gust_start_s, gust_period_s=gust_period_s)
    part = f"xb_wtest_{os.getpid()}_{int(time.time() * 1000) % 1000000}"
    env = os.environ.copy()
    env["GZ_PARTITION"] = part
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = f"{PLUGIN_DIR}:{env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}"
    env.update(wind_env)

    opts = gzt.NodeOptions()
    opts.partition = part
    node = gzt.Node(opts)
    samples: list[list[float]] = []
    lock = threading.Lock()

    def _on_msg(msg: Float_V) -> None:
        if len(msg.data) >= 12:
            with lock:
                samples.append([float(v) for v in msg.data])

    node.subscribe(Float_V, "/xb_drone/wind/state", _on_msg)
    log_p = TMP_DIR / f"{name}.log"
    with log_p.open("w", encoding="utf-8") as lf:
        proc = subprocess.Popen(
            ["gz", "sim", "-s", "-r", str(world_p)],
            env=env, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True,
        )
    try:
        dl = time.time() + 18.0
        while time.time() < dl:
            if proc.poll() is not None:
                raise RuntimeError(f"[{name}] gz exited rc={proc.returncode}: {log_p.read_text()[-600:]}")
            with lock:
                if samples and samples[-1][0] >= sim_stop_s:
                    break
            time.sleep(0.05)
    finally:
        if proc.poll() is None:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            try:
                proc.wait(timeout=4.0)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                proc.wait(timeout=2.0)

    if not samples:
        raise RuntimeError(f"[{name}] No telemetry samples! Log: {log_p.read_text()[-600:]}")
    return samples


def main() -> int:
    # 1. Disabled -> exact zero wrench & zero tau_z
    s_off = _run_case("off", {"XB_WIND_ENABLED": "0", "XB_WIND_SPEED_MPS": "8.0"}, sim_stop_s=0.6)
    max_f_off = max(max(abs(x[5]), abs(x[6]), abs(x[7])) for x in s_off)
    assert len(s_off[0]) >= 13, f"Expected 13 telemetry fields, got {len(s_off[0])}"
    max_tz_off = max(abs(x[12]) for x in s_off)
    print(f"[1] disabled: n={len(s_off)} max|F|={max_f_off:.6f} N max|tau_z|={max_tz_off:.6f} N*m")
    assert max_f_off == 0.0, f"Expected 0.0 N when disabled, got {max_f_off}"
    assert max_tz_off == 0.0, f"Expected 0.0 N*m when disabled, got {max_tz_off}"

    # 2. Steady 8 m/s @ 90 deg, gust=0, turb=0, omega=0 -> analytical body drag at t~0
    s_steady = _run_case(
        "steady",
        {
            "XB_WIND_ENABLED": "1",
            "XB_WIND_SPEED_MPS": "8.0",
            "XB_WIND_DIR_DEG": "90.0",
            "XB_WIND_GUST_MPS": "0.0",
            "XB_WIND_GUST_JITTER": "0.0",
            "XB_WIND_TURB": "0.0",
            "XB_WIND_SEED": "42",
        },
        sim_stop_s=0.25,
    )
    first = s_steady[0]
    fy = first[6]
    f_rot = max(x[11] for x in s_steady)
    expected = 0.5 * 1.225 * 1.15 * 0.048 * (8.0 ** 2)
    rel_err = abs(fy - expected) / expected * 100.0
    print(f"[2] steady 8 m/s @ 90 deg (t={first[0]:.3f}s): Fw_y={fy:.4f} N (expected {expected:.4f} N, err={rel_err:.2f}%), max F_rotor={f_rot:.6f} N")
    assert f_rot == 0.0, f"Expected rotor drag 0.0 N when stopped, got {f_rot}"
    assert rel_err < 1.5, f"Body drag error too large: {rel_err:.2f}%"

    # 3. 1-cosine gust profile (deterministic periodic mode: gust_jitter=0)
    s_gust = _run_case(
        "gust",
        {
            "XB_WIND_ENABLED": "1",
            "XB_WIND_SPEED_MPS": "5.0",
            "XB_WIND_DIR_DEG": "90.0",
            "XB_WIND_GUST_MPS": "4.0",
            "XB_WIND_GUST_PERIOD_S": "4.0",
            "XB_WIND_GUST_JITTER": "0.0",
            "XB_WIND_TURB": "0.18",
            "XB_WIND_SEED": "42",
        },
        sim_stop_s=3.6,
        gust_start_s=0.2,
        gust_period_s=4.0,
    )
    peak_g = max(x[10] for x in s_gust)
    tail_g = s_gust[-1][10]
    print(f"[3] gust 1-cos: n={len(s_gust)} peak_gust_factor={peak_g:.3f} tail_gust_factor={tail_g:.3f} peak_vw={max((x[2]**2+x[3]**2)**0.5 for x in s_gust):.2f} m/s")
    assert peak_g > 0.85, f"Expected gust peak > 0.85, got {peak_g}"
    assert tail_g < 0.05, f"Expected gust decay back to 0, got {tail_g}"

    # 4. Aerodynamic yaw torque (weathercocking r_cp_x=-0.022 + Dryden yaw turbulence)
    s_yaw = _run_case(
        "yaw_torque",
        {
            "XB_WIND_ENABLED": "1",
            "XB_WIND_SPEED_MPS": "8.0",
            "XB_WIND_DIR_DEG": "90.0",
            "XB_WIND_GUST_MPS": "0.0",
            "XB_WIND_GUST_JITTER": "0.0",
            "XB_WIND_TURB": "0.18",
            "XB_WIND_SEED": "42",
        },
        sim_stop_s=1.0,
    )
    tz_vals = [x[12] for x in s_yaw]
    tz_max_abs = max(abs(v) for v in tz_vals)
    tz_mean = sum(tz_vals) / len(tz_vals)
    tz_var = sum((v - tz_mean) ** 2 for v in tz_vals) / len(tz_vals)
    print(f"[4] yaw_torque: n={len(s_yaw)} mean_tau_z={tz_mean:+.4f} N*m max|tau_z|={tz_max_abs:.4f} N*m std={tz_var**0.5:.4f} N*m")
    assert len(s_yaw[0]) >= 13, "Expected >=13 telemetry elements"
    assert tz_max_abs > 0.008, f"Expected max|tau_z| > 0.008 N*m, got {tz_max_abs:.4f}"
    assert tz_mean < -0.002, f"Expected negative mean weathercocking tau_z < -0.002 for +Y wind and r_cp_x=-0.004, got {tz_mean:+.4f}"
    assert tz_var > 1e-7, f"Expected nonzero yaw turbulence variance, got {tz_var}"

    # 5. Random jittered gust reproducibility & seed diversity
    j_base = {
        "XB_WIND_ENABLED": "1",
        "XB_WIND_SPEED_MPS": "6.0",
        "XB_WIND_DIR_DEG": "90.0",
        "XB_WIND_GUST_MPS": "2.5",
        "XB_WIND_GUST_PERIOD_S": "3.5",
        "XB_WIND_GUST_JITTER": "0.35",
        "XB_WIND_TURB": "0.18",
    }
    s_101a = _run_case("jit_101a", {**j_base, "XB_WIND_SEED": "101"}, sim_stop_s=3.2, gust_start_s=0.3, gust_period_s=3.5)
    s_101b = _run_case("jit_101b", {**j_base, "XB_WIND_SEED": "101"}, sim_stop_s=3.2, gust_start_s=0.3, gust_period_s=3.5)
    s_202 = _run_case("jit_202", {**j_base, "XB_WIND_SEED": "202"}, sim_stop_s=3.2, gust_start_s=0.3, gust_period_s=3.5)

    def _align_max_diff(a: list[list[float]], b: list[list[float]], idxs: tuple[int, ...]) -> float:
        map_b = {round(row[0], 3): row for row in b}
        diffs = [
            abs(row[k] - map_b[round(row[0], 3)][k])
            for row in a
            if round(row[0], 3) in map_b
            for k in idxs
        ]
        assert diffs, "No overlapping timestamps to compare"
        return max(diffs)

    repro_diff = _align_max_diff(s_101a, s_101b, (2, 3, 10, 12))
    seed_diff = _align_max_diff(s_101a, s_202, (2, 3, 10, 12))
    print(f"[5] random_jitter_gust: repro_diff={repro_diff:.9f} seed_101_vs_202_diff={seed_diff:.4f}")
    assert repro_diff < 1e-9, f"Same seed should reproduce identically, got diff={repro_diff}"
    assert seed_diff > 0.05, f"Different seeds should diverge meaningfully, got diff={seed_diff}"

    print("ALL AMBIENT WIND PLUGIN UNIT TESTS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())

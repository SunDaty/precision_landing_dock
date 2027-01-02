#!/usr/bin/env python3
"""Fast headless unit verification for libRotorGroundEffectPlugin.so in Gazebo Harmonic.

Checks:
  1. Plugin loads cleanly on worlds/precision_landing.sdf (no crash, telemetry received).
  2. When disarmed / rotors stopped (max_omega < 1 rad/s), ALL forces/torques are strictly 0.0.
  3. XB_GROUND_EFFECT=off reports enabled=0.0 and strictly 0.0 wrench.
  4. XB_GROUND_EFFECT=strong reports enabled=1.0 and clean telemetry schema (14 floats).
"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import gz.transport13 as gzt
from gz.msgs10.float_v_pb2 import Float_V

SIM_ROOT = Path("/home/nxd/precision_landing_project_docs/precision_landing_sim")
WORLD_SDF = SIM_ROOT / "worlds/precision_landing.sdf"
MODELS_DIR = SIM_ROOT / "models"
LOCAL_PLUGIN_DIR = SIM_ROOT / "plugins/build"
ARDUPILOT_PLUGIN_DIR = Path("/home/nxd/ardupilot_gazebo/build")
TOPIC = "/xb_drone/ground_effect/state"


def run_mode(mode: str, wait_s: float = 5.0) -> list[list[float]]:
    env = os.environ.copy()
    env.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
    env.pop("QT_QPA_FONTDIR", None)
    env["GZ_SIM_RESOURCE_PATH"] = f"{MODELS_DIR}:{env.get('GZ_SIM_RESOURCE_PATH', '')}"
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = (
        f"{LOCAL_PLUGIN_DIR}:{ARDUPILOT_PLUGIN_DIR}:{env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}"
    )
    env["XB_GROUND_EFFECT"] = mode

    samples: list[list[float]] = []
    lock = threading.Lock()
    node = gzt.Node()

    def _cb(msg: Float_V) -> None:
        with lock:
            samples.append([float(v) for v in msg.data])

    if not node.subscribe(Float_V, TOPIC, _cb):
        raise RuntimeError(f"Failed to subscribe to {TOPIC}")

    log_path = Path(f"/tmp/xb_ge_unit_{mode}.log")
    with log_path.open("w", encoding="utf-8") as log_f:
        proc = subprocess.Popen(
            ["gz", "sim", "-s", "-r", str(WORLD_SDF)],
            env=env,
            stdout=log_f,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            deadline = time.time() + wait_s + 8.0
            t_first = None
            while time.time() < deadline:
                if proc.poll() is not None:
                    raise RuntimeError(f"gz sim exited early ({proc.returncode}) for mode={mode}")
                with lock:
                    n = len(samples)
                if n > 0 and t_first is None:
                    t_first = time.time()
                if t_first is not None and (time.time() - t_first) >= wait_s and n >= 15:
                    break
                time.sleep(0.1)
        finally:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                proc.wait(timeout=4.0)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass

    log_txt = log_path.read_text(errors="ignore")
    for line in log_txt.splitlines():
        if "RotorGroundEffectPlugin" in line:
            print(f"  [LOG {mode}] {line.strip()}")
    if "Failed to load" in log_txt or "Could not find" in log_txt:
        print(f"  [WARN {mode}] Plugin load warning detected in {log_path}")
    log_path.unlink(missing_ok=True)
    return samples


def main() -> int:
    ok = True
    for mode, expected_enabled in (("off", 0.0), ("nominal", 1.0), ("strong", 1.0)):
        print(f"[TEST] Checking XB_GROUND_EFFECT={mode} (rotors stopped)...")
        samples = run_mode(mode, wait_s=2.5)
        if not samples:
            print(f"  [FAIL] No telemetry received on {TOPIC} for mode={mode}")
            ok = False
            continue
        last = samples[-1]
        if len(last) != 14:
            print(f"  [FAIL] Expected 14 floats, got {len(last)}")
            ok = False
            continue
        enabled_flag = last[1]
        max_omega = max(abs(s[13]) for s in samples)
        max_force = max(
            max(abs(s[5]), abs(s[6]), abs(s[7]), abs(s[8]), abs(s[9]), abs(s[10]), abs(s[11]), abs(s[12]))
            for s in samples
        )
        print(
            f"  samples={len(samples)} sim_t={last[0]:.2f}s enabled={enabled_flag:.0f} "
            f"max_omega={max_omega:.3f}rad/s max_abs_wrench={max_force:.6f} h_rot={last[3]:.3f}m"
        )
        if enabled_flag != expected_enabled:
            print(f"  [FAIL] Expected enabled={expected_enabled}, got {enabled_flag}")
            ok = False
        if max_force != 0.0:
            print(f"  [FAIL] Expected strictly 0.0 wrench while stopped, got {max_force}")
            ok = False
    print("[PASS] RotorGroundEffectPlugin unit test passed." if ok else "[FAIL] Unit test failed.")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

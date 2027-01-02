#!/usr/bin/env python3
"""Headless A/B/C verification suite for RotorGroundEffectPlugin.

Runs 6 sequential ArduPilot SITL + Gazebo Harmonic flights on worlds/precision_landing.sdf
(mass = 1.800 kg, oblique dock at (3.20, 1.40, +30 deg)):
  1. mission_off       (H-pad -> dock, pure 7-tag MIP_36h12 vision, XB_GROUND_EFFECT=off)
  2. mission_nominal   (H-pad -> dock, XB_GROUND_EFFECT=nominal)
  3. mission_strong    (H-pad -> dock, XB_GROUND_EFFECT=strong)
  4. offset40_off      (dy_dock = +40 mm drop, v_z = -0.25 m/s, h_cut = 0.04 m, off)
  5. offset40_nominal  (dy_dock = +40 mm drop, nominal)
  6. offset40_strong   (dy_dock = +40 mm drop, strong)

Saves combined JSON to precision_landing_sim/tests/ground_effect/ground_effect_ab_results.json.
"""

from __future__ import annotations

import json
import shutil
import subprocess
import time
from pathlib import Path
from typing import Any

SIM_ROOT = Path("/home/nxd/precision_landing_project_docs/precision_landing_sim")
VAL_DIR = SIM_ROOT / "tools/validation"
OUT_DIR = SIM_ROOT / "tests/ground_effect"
COMBINED_JSON = OUT_DIR / "ground_effect_ab_results.json"


def cleanup_tmp_and_procs() -> None:
    subprocess.run(["pkill", "-f", "[g]z sim"], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(["pkill", "-f", "[a]rducopter"], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(0.5)
    for name in ("xb_optimal_mission", "xb_demo_output2", "xb_demo_output1"):
        p = Path("/tmp") / name
        if p.exists():
            shutil.rmtree(p, ignore_errors=True)


def run_case(label: str, cmd: list[str], report_path: Path, timeout_s: int = 240) -> dict[str, Any]:
    cleanup_tmp_and_procs()
    if report_path.exists():
        report_path.unlink()
    print(f"\n==================================================================")
    print(f"[AB] START {label}: {' '.join(cmd)}")
    print(f"==================================================================")
    t0 = time.time()
    proc = subprocess.run(cmd, timeout=timeout_s, check=False)
    wall_s = time.time() - t0
    data: dict[str, Any] = {}
    if report_path.exists():
        data = json.loads(report_path.read_text(encoding="utf-8"))
    summary = {
        "label": label,
        "exit_code": int(proc.returncode),
        "wall_duration_s": round(wall_s, 1),
        "report_path": str(report_path),
        "pass": bool(data.get("mission_pass", data.get("pass", False))),
        "error": data.get("error"),
        "ground_effect_metrics": data.get("ground_effect_metrics", {}),
        "final_error_vs_dock_center": data.get("final_error_vs_dock_center", {}),
        "final_settled_gt": data.get("final_settled_gt", {}),
        "total_aruco_frames": data.get("total_aruco_frames"),
        "false_positive_count": data.get("false_positive_count"),
        "tiers_seen": data.get("tiers_seen"),
        "cutoff_delta_y_m": data.get("cutoff_delta_y_m"),
        "cutoff_h_m": data.get("cutoff_h_m"),
        "self_centering_shift_m": data.get("self_centering_shift_m"),
        "pre_cutoff_pwm_spread": data.get("pre_cutoff_pwm_spread"),
        "post_cutoff_pwm_spread": data.get("post_cutoff_pwm_spread"),
        "cutoff_trigger": data.get("cutoff_trigger"),
        "landed_and_disarmed": data.get("landed_and_disarmed"),
    }
    print(
        f"[AB] DONE {label} rc={summary['exit_code']} pass={summary['pass']} wall={wall_s:.1f}s "
        f"err={summary['final_error_vs_dock_center']} ge={summary['ground_effect_metrics'].get('max_ige_boost_pct')}% "
        f"rtf={summary['ground_effect_metrics'].get('rtf')}"
    )
    return summary


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    cases = [
        (
            "mission_off",
            ["/usr/bin/python3", "-u", str(VAL_DIR / "run_optimal_h_to_dock_mission.py"),
             "--ge-mode", "off", "--report-out", str(OUT_DIR / "mission_off.json")],
            OUT_DIR / "mission_off.json",
        ),
        (
            "mission_nominal",
            ["/usr/bin/python3", "-u", str(VAL_DIR / "run_optimal_h_to_dock_mission.py"),
             "--ge-mode", "nominal", "--report-out", str(OUT_DIR / "mission_nominal.json")],
            OUT_DIR / "mission_nominal.json",
        ),
        (
            "mission_strong",
            ["/usr/bin/python3", "-u", str(VAL_DIR / "run_optimal_h_to_dock_mission.py"),
             "--ge-mode", "strong", "--report-out", str(OUT_DIR / "mission_strong.json")],
            OUT_DIR / "mission_strong.json",
        ),
        (
            "offset40_off",
            ["/usr/bin/python3", "-u", str(VAL_DIR / "run_demo_output2_dock_flight.py"),
             "--headless", "--ge-mode", "off", "--report-out", str(OUT_DIR / "offset40_off.json")],
            OUT_DIR / "offset40_off.json",
        ),
        (
            "offset40_nominal",
            ["/usr/bin/python3", "-u", str(VAL_DIR / "run_demo_output2_dock_flight.py"),
             "--headless", "--ge-mode", "nominal", "--report-out", str(OUT_DIR / "offset40_nominal.json")],
            OUT_DIR / "offset40_nominal.json",
        ),
        (
            "offset40_strong",
            ["/usr/bin/python3", "-u", str(VAL_DIR / "run_demo_output2_dock_flight.py"),
             "--headless", "--ge-mode", "strong", "--report-out", str(OUT_DIR / "offset40_strong.json")],
            OUT_DIR / "offset40_strong.json",
        ),
    ]

    results: dict[str, Any] = {
        "generated_at": time.strftime("%Y-%m-%d %H:%M:%S %z"),
        "world": str(SIM_ROOT / "worlds/precision_landing.sdf"),
        "cases": {},
    }
    try:
        for label, cmd, rpath in cases:
            results["cases"][label] = run_case(label, cmd, rpath)
            COMBINED_JSON.write_text(json.dumps(results, indent=2), encoding="utf-8")
    finally:
        cleanup_tmp_and_procs()

    print("\n================ A/B/C SUMMARY TABLE ================")
    for label, s in results["cases"].items():
        m = s.get("ground_effect_metrics", {})
        e = s.get("final_error_vs_dock_center", {})
        print(
            f"{label:17s} pass={str(s['pass']):5s} rtf={m.get('rtf', 0):.2f} "
            f"vz<0.3={m.get('sub30cm_mean_vz_m_s', 0):+.3f} dPWM={m.get('pwm_drop_sub30cm_us', 0):+.1f} "
            f"IGEmax={m.get('max_ige_boost_pct', 0):.1f}% "
            f"err=({e.get('err_x_m', 0)*1000:+.1f},{e.get('err_y_m', 0)*1000:+.1f},{e.get('err_z_above_main_floor_m', 0)*1000:+.1f})mm "
            f"roll_pre={m.get('pre_cutoff_roll_deg', 0):+.2f} F_end={m.get('post_cutoff_settled_ge_force_n', 0):.5f}N "
            f"FP={s.get('false_positive_count')}"
        )
    print(f"[INFO] Saved combined summary: {COMBINED_JSON}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Batch N-trial Auto-Test scheduler, statistics evaluator, and CLI runner.

Runs a pluggable landing controller (e.g., ``cpp_mpc_v1``, ``cpp_precland_v1``)
headlessly inside Gazebo Harmonic + ArduPilot SITL across N reproducible
stratified wind scenarios (default: 10 trials covering 0-360 deg), computes
landing accuracy / robustness metrics, and exports CSV + JSON + Markdown reports.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import random
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any

# Ensure repo root is importable when executed directly
_REPO_ROOT = Path(__file__).resolve().parents[3]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from .controller_registry import ControllerRegistry
from .model_registry import ModelRegistry, SIM_ROOT
from .sim_backends import WindLandingConfig, WindLandingResult, WindLandingRunner, wait_sim_ports_free

WIND_PRESETS: dict[str, tuple[bool, float, float, float]] = {
    "calm": (False, 0.0, 0.0, 0.0),
    "B3": (True, 3.5, 1.2, 0.14),
    "B4": (True, 6.0, 2.2, 0.18),
    "B5": (True, 8.5, 3.5, 0.22),
}


def generate_trial_schedule(
    base_cfg: WindLandingConfig,
    num_trials: int,
    randomize_seed: bool = False,
    randomize_dir: bool = True,
) -> tuple[int, list[WindLandingConfig]]:
    """Build N headless WindLandingConfig trials with reproducible stratified 0-360 deg wind."""
    n = max(1, int(num_trials))
    batch_seed = random.randint(1000, 89999) if randomize_seed else int(base_cfg.wind_seed)
    rng = random.Random(batch_seed)

    if randomize_dir and base_cfg.wind_enabled and (base_cfg.wind_speed_mps > 0.0 or base_cfg.wind_gust_mps > 0.0):
        sector = 360.0 / float(n)
        dirs = [round((k * sector + rng.uniform(0.0, sector)) % 360.0, 1) for k in range(n)]
        rng.shuffle(dirs)
    else:
        dirs = [round(float(base_cfg.wind_dir_deg) % 360.0, 1) for _ in range(n)]

    configs: list[WindLandingConfig] = []
    base_ge_seed = int(base_cfg.ge_seed)
    for k in range(n):
        if k == 0 and not randomize_seed:
            w_seed = batch_seed
            ge_seed = base_ge_seed
        else:
            w_seed = (batch_seed + k * 9973) % 99991 + 1
            ge_seed = (base_ge_seed + k * 7919) % 99991 + 1
        configs.append(
            WindLandingConfig(
                drone=base_cfg.drone,
                dock=base_cfg.dock,
                feedback_mode=base_cfg.feedback_mode,
                controller_spec=base_cfg.controller_spec,
                h_approach_m=base_cfg.h_approach_m,
                h_cut_m=base_cfg.h_cut_m,
                active_h_cut=base_cfg.active_h_cut,
                mu=base_cfg.mu,
                wind_enabled=base_cfg.wind_enabled,
                wind_speed_mps=base_cfg.wind_speed_mps,
                wind_dir_deg=dirs[k],
                wind_gust_mps=base_cfg.wind_gust_mps,
                wind_gust_period_s=base_cfg.wind_gust_period_s,
                wind_gust_jitter=base_cfg.wind_gust_jitter,
                wind_turb=base_cfg.wind_turb,
                wind_seed=w_seed,
                ge_enabled=base_cfg.ge_enabled,
                ge_preset=base_cfg.ge_preset,
                ge_ige=base_cfg.ge_ige,
                ge_recirc=base_cfg.ge_recirc,
                ge_turb=base_cfg.ge_turb,
                ge_seed=ge_seed,
                open_gz_gui=False,
                skin_id=base_cfg.skin_id,
                show_logos=base_cfg.show_logos,
                enable_hud_preview=False,
            )
        )
    return batch_seed, configs


def make_trial_record(
    cfg: WindLandingConfig,
    res: WindLandingResult,
    batch_id: str = "",
    trial_idx: int = 0,
) -> dict[str, Any]:
    """Create a standardized history/evaluation dictionary matching Tab 3 CSV schema."""
    wind_lbl = (
        "0"
        if (not cfg.wind_enabled or (cfg.wind_speed_mps == 0 and cfg.wind_gust_mps == 0))
        else f"{cfg.wind_speed_mps:.1f}+{cfg.wind_gust_mps:.1f}"
    )
    ge_lbl = "off" if (not cfg.ge_enabled or cfg.ge_preset == "off") else cfg.ge_preset
    err_x_mm = round(res.x_f_m * 1000.0, 2)
    err_y_mm = round(res.y_f_m * 1000.0, 2)
    rad_err_mm = round(math.hypot(err_x_mm, err_y_mm), 2)
    return {
        "time": datetime.now().strftime("%H:%M:%S"),
        "batch_id": batch_id,
        "trial_idx": trial_idx,
        "dock": cfg.dock.name,
        "drone": cfg.drone.name,
        "controller": res.controller_name or cfg.feedback_mode,
        "wind_mps": wind_lbl,
        "wind_dir_deg": round(float(cfg.wind_dir_deg), 1),
        "wind_seed": int(cfg.wind_seed),
        "ge": ge_lbl,
        "outcome": res.outcome,
        "err_x_mm": err_x_mm,
        "err_y_mm": err_y_mm,
        "rad_err_mm": rad_err_mm,
        "yaw_f_deg": round(res.yaw_f_deg, 2),
        "max_yaw_err_deg": round(res.max_yaw_err_deg, 2),
        "max_tilt_deg": round(res.max_tilt_deg, 2),
        "peak_tau_z_nm": round(res.peak_wind_tau_z_nm, 4),
        "peak_fw_n": round(res.peak_wind_force_n, 2),
        "peak_vw_mps": round(res.peak_wind_mps, 2),
        "land_time_s": round(res.land_time_s, 2),
        "targets_sent": int(res.targets_sent),
        "aruco_fp": int(res.aruco_fp),
    }


def _mean_std(vals: list[float]) -> tuple[float, float]:
    if not vals:
        return 0.0, 0.0
    if len(vals) == 1:
        return float(vals[0]), 0.0
    return float(statistics.mean(vals)), float(statistics.stdev(vals))


def _percentile(vals: list[float], pct: float) -> float:
    if not vals:
        return 0.0
    s = sorted(vals)
    idx = (pct / 100.0) * (len(s) - 1)
    lo = int(math.floor(idx))
    hi = int(math.ceil(idx))
    if lo == hi:
        return float(s[lo])
    frac = idx - lo
    return float(s[lo] * (1.0 - frac) + s[hi] * frac)


def compute_controller_stats(records: list[dict[str, Any]]) -> dict[str, dict[str, Any]]:
    """Aggregate per-controller landing accuracy, robustness, and timing statistics."""
    grouped: dict[str, list[dict[str, Any]]] = {}
    for rec in records:
        ctrl = str(rec.get("controller") or "unknown")
        grouped.setdefault(ctrl, []).append(rec)

    stats: dict[str, dict[str, Any]] = {}
    for ctrl, recs in grouped.items():
        total = len(recs)
        outcomes: dict[str, int] = {}
        for r in recs:
            oc = str(r.get("outcome") or "UNKNOWN")
            outcomes[oc] = outcomes.get(oc, 0) + 1
        n_success = outcomes.get("SUCCESS_CENTERED", 0)
        success_rate_pct = (100.0 * n_success / total) if total > 0 else 0.0

        eval_recs = [r for r in recs if r.get("outcome") == "SUCCESS_CENTERED"]
        if not eval_recs:
            eval_recs = [r for r in recs if r.get("outcome") not in ("ERROR", "STOPPED")]

        dy_vals = [float(r["err_y_mm"]) for r in eval_recs]
        abs_dy = [abs(v) for v in dy_vals]
        abs_dx = [abs(float(r["err_x_mm"])) for r in eval_recs]
        rad_vals = [
            float(r["rad_err_mm"])
            if "rad_err_mm" in r
            else math.hypot(float(r["err_x_mm"]), float(r["err_y_mm"]))
            for r in eval_recs
        ]
        abs_yaw = [abs(float(r["yaw_f_deg"])) for r in eval_recs]
        peak_yaw = [float(r["max_yaw_err_deg"]) for r in eval_recs]
        tilts = [float(r["max_tilt_deg"]) for r in eval_recs]
        times = [float(r["land_time_s"]) for r in eval_recs]

        abs_dy_mean, abs_dy_std = _mean_std(abs_dy)
        dy_rms = math.sqrt(sum(v * v for v in dy_vals) / len(dy_vals)) if dy_vals else 0.0
        abs_dx_mean, abs_dx_std = _mean_std(abs_dx)
        rad_mean, rad_std = _mean_std(rad_vals)
        t_mean, t_std = _mean_std(times)

        stats[ctrl] = {
            "total": total,
            "n_success": n_success,
            "n_eval": len(eval_recs),
            "success_rate_pct": round(success_rate_pct, 1),
            "outcomes": outcomes,
            "abs_dy_mean_mm": round(abs_dy_mean, 2),
            "abs_dy_std_mm": round(abs_dy_std, 2),
            "dy_rms_mm": round(dy_rms, 2),
            "abs_dy_max_mm": round(max(abs_dy), 2) if abs_dy else 0.0,
            "abs_dx_mean_mm": round(abs_dx_mean, 2),
            "abs_dx_std_mm": round(abs_dx_std, 2),
            "abs_dx_max_mm": round(max(abs_dx), 2) if abs_dx else 0.0,
            "rad_mean_mm": round(rad_mean, 2),
            "rad_std_mm": round(rad_std, 2),
            "cep50_mm": round(_percentile(rad_vals, 50.0), 2),
            "p95_rad_mm": round(_percentile(rad_vals, 95.0), 2),
            "rad_max_mm": round(max(rad_vals), 2) if rad_vals else 0.0,
            "abs_yaw_mean_deg": round(float(statistics.mean(abs_yaw)), 2) if abs_yaw else 0.0,
            "abs_yaw_max_deg": round(max(abs_yaw), 2) if abs_yaw else 0.0,
            "peak_yaw_max_deg": round(max(peak_yaw), 2) if peak_yaw else 0.0,
            "tilt_mean_deg": round(float(statistics.mean(tilts)), 2) if tilts else 0.0,
            "tilt_max_deg": round(max(tilts), 2) if tilts else 0.0,
            "land_time_mean_s": round(t_mean, 2),
            "land_time_std_s": round(t_std, 2),
            "total_fp": int(sum(int(r.get("aruco_fp", 0)) for r in recs)),
            "mean_targets_sent": round(
                float(statistics.mean([int(r.get("targets_sent", 0)) for r in recs])), 1
            )
            if recs
            else 0.0,
        }
    return stats


def format_summary_lines(stats_by_ctrl: dict[str, dict[str, Any]], max_ctrls: int = 4) -> str:
    """Format concise multi-controller evaluation lines for the Tab 3 summary box."""
    if not stats_by_ctrl:
        return "Đánh giá thống kê: Chưa có dữ liệu. Chạy Start hoặc Auto Test (mặc định 10 lượt) để tổng hợp chỉ số."
    lines: list[str] = []
    for ctrl, st in list(stats_by_ctrl.items())[:max_ctrls]:
        lines.append(
            f"[{ctrl} | {st['total']} lượt] Thành công: {st['n_success']}/{st['total']} ({st['success_rate_pct']:.0f}%) | "
            f"|dy|={st['abs_dy_mean_mm']:.1f}±{st['abs_dy_std_mm']:.1f} mm (RMS {st['dy_rms_mm']:.1f}, max {st['abs_dy_max_mm']:.1f}) | "
            f"|dx|={st['abs_dx_mean_mm']:.1f}±{st['abs_dx_std_mm']:.1f} mm | "
            f"CEP50={st['cep50_mm']:.1f} mm (max {st['rad_max_mm']:.1f}) | "
            f"|yaw|={st['abs_yaw_mean_deg']:.2f}° | tilt_max={st['tilt_max_deg']:.1f}° | "
            f"t={st['land_time_mean_s']:.1f}±{st['land_time_std_s']:.1f} s | ΣFP={st['total_fp']}"
        )
    if len(stats_by_ctrl) > max_ctrls:
        lines.append(f"... (+{len(stats_by_ctrl) - max_ctrls} controller khác — xem file báo cáo MD/CSV)")
    return "\n".join(lines)


def build_markdown_report(records: list[dict[str, Any]], stats_by_ctrl: dict[str, dict[str, Any]]) -> str:
    ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lines = [
        "# Báo cáo Đánh giá Auto-Test Hạ cánh Chính xác (Gazebo Harmonic + SITL)",
        "",
        f"- Thời gian xuất: `{ts}`",
        f"- Tổng số lượt chạy: **{len(records)}**",
        "",
        "## 1. Bảng tổng hợp theo Mã nguồn bay (Controller)",
        "",
        "| Controller | Success | |dy| mean±std (mm) | dy RMS (mm) | |dy| max (mm) | |dx| mean±std (mm) | CEP50 (mm) | r max (mm) | |yaw_f| TB (°) | tilt max (°) | t_land (s) | ΣFP |",
        "| --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for ctrl, st in stats_by_ctrl.items():
        lines.append(
            f"| `{ctrl}` | {st['n_success']}/{st['total']} ({st['success_rate_pct']:.1f}%) | "
            f"{st['abs_dy_mean_mm']:.2f}±{st['abs_dy_std_mm']:.2f} | {st['dy_rms_mm']:.2f} | {st['abs_dy_max_mm']:.2f} | "
            f"{st['abs_dx_mean_mm']:.2f}±{st['abs_dx_std_mm']:.2f} | {st['cep50_mm']:.2f} | {st['rad_max_mm']:.2f} | "
            f"{st['abs_yaw_mean_deg']:.2f} | {st['tilt_max_deg']:.2f} | "
            f"{st['land_time_mean_s']:.2f}±{st['land_time_std_s']:.2f} | {st['total_fp']} |"
        )

    lines.extend([
        "",
        "## 2. Chi tiết từng lượt thử",
        "",
        "| # | Controller | Dock | Gió (m/s) | Hướng (°) | Seed | GE | Kết quả | dx (mm) | dy (mm) | r (mm) | yaw f/max (°) | tilt (°) | t (s) | FP |",
        "| :---: | --- | --- | :---: | :---: | :---: | :---: | --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ])
    for i, r in enumerate(records, start=1):
        rad = r.get("rad_err_mm", round(math.hypot(float(r["err_x_mm"]), float(r["err_y_mm"])), 2))
        lines.append(
            f"| {i} | `{r['controller']}` | `{r['dock']}` | {r['wind_mps']} | {r['wind_dir_deg']:.1f} | "
            f"{r['wind_seed']} | {r['ge']} | `{r['outcome']}` | {r['err_x_mm']:+.1f} | {r['err_y_mm']:+.1f} | "
            f"{rad:.1f} | {r['yaw_f_deg']:+.1f}/{r['max_yaw_err_deg']:.1f} | {r['max_tilt_deg']:.1f} | "
            f"{r['land_time_s']:.1f} | {r.get('aruco_fp', 0)} |"
        )
    lines.append("")
    return "\n".join(lines)


def export_evaluation_bundle(
    records: list[dict[str, Any]],
    out_dir: Path,
    prefix: str = "wind_autotest",
) -> tuple[Path, Path, Path]:
    """Export CSV + summary JSON + Markdown comparison report into ``out_dir``."""
    out_dir.mkdir(parents=True, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = out_dir / f"{prefix}_{ts}.csv"
    json_path = out_dir / f"{prefix}_{ts}_summary.json"
    md_path = out_dir / f"{prefix}_{ts}_report.md"

    fieldnames: list[str] = []
    for rec in records:
        for k in rec.keys():
            if k not in fieldnames:
                fieldnames.append(k)
    if not fieldnames:
        fieldnames = [
            "time", "batch_id", "trial_idx", "dock", "drone", "controller",
            "wind_mps", "wind_dir_deg", "wind_seed", "ge", "outcome",
            "err_x_mm", "err_y_mm", "rad_err_mm", "yaw_f_deg", "max_yaw_err_deg",
            "max_tilt_deg", "peak_tau_z_nm", "peak_fw_n", "peak_vw_mps",
            "land_time_s", "targets_sent", "aruco_fp",
        ]

    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(records)

    stats = compute_controller_stats(records)
    summary_payload = {
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "total_trials": len(records),
        "controllers": stats,
        "records": records,
    }
    json_path.write_text(json.dumps(summary_payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    md_path.write_text(build_markdown_report(records, stats), encoding="utf-8")
    return csv_path, json_path, md_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Run N headless Gazebo + SITL auto-test trials per controller and generate evaluation reports."
    )
    parser.add_argument(
        "--controller",
        default="cpp_mpc_v1",
        help="Controller name(s), comma-separated (e.g. cpp_mpc_v1,cpp_precland_v1,aruco_2k,gt_ekf)",
    )
    parser.add_argument("--trials", type=int, default=10, help="Number of trials per controller (default: 10)")
    parser.add_argument("--wind-preset", choices=list(WIND_PRESETS.keys()), default="B4")
    parser.add_argument("--wind-speed", type=float, default=None, help="Override wind speed V_ref (m/s)")
    parser.add_argument("--wind-gust", type=float, default=None, help="Override 1-cosine gust amplitude (m/s)")
    parser.add_argument("--wind-dir", type=float, default=90.0, help="Fixed wind dir (deg) if --fixed-dir is set")
    parser.add_argument("--wind-turb", type=float, default=None, help="Override Dryden turbulence intensity")
    parser.add_argument("--seed", type=int, default=42, help="Base wind/GE seed (reproducible across controllers)")
    parser.add_argument("--random-seed", action="store_true", help="Randomize base seed instead of using --seed")
    parser.add_argument("--fixed-dir", action="store_true", help="Keep --wind-dir constant instead of 0-360 stratified")
    parser.add_argument("--ge-preset", choices=["nominal", "strong", "off"], default="nominal")
    parser.add_argument("--dock", default="landing_dock_optimal")
    parser.add_argument("--drone", default="xb_drone")
    parser.add_argument("--h-approach", type=float, default=1.50)
    parser.add_argument("--out-dir", default=str(SIM_ROOT / "tests/gui_captures"))
    args = parser.parse_args(argv)

    model_reg = ModelRegistry()
    ctrl_reg = ControllerRegistry()
    drone = model_reg.drones.get(args.drone)
    dock = model_reg.docks.get(args.dock)
    if drone is None or dock is None:
        print(f"ERROR: drone='{args.drone}' or dock='{args.dock}' not found in models/.", file=sys.stderr)
        return 2

    w_en, w_spd, w_gst, w_trb = WIND_PRESETS[args.wind_preset]
    if args.wind_speed is not None:
        w_spd = args.wind_speed
        w_en = w_spd > 0.0 or w_gst > 0.0
    if args.wind_gust is not None:
        w_gst = args.wind_gust
        w_en = w_spd > 0.0 or w_gst > 0.0
    if args.wind_turb is not None:
        w_trb = args.wind_turb

    ctrl_names = [c.strip() for c in args.controller.split(",") if c.strip()]
    runner = WindLandingRunner()
    all_records: list[dict[str, Any]] = []
    batch_id = f"cli_{datetime.now().strftime('%H%M%S')}"
    common_batch_seed = random.randint(1000, 89999) if args.random_seed else int(args.seed)

    print(
        f"=== Auto-Test: controllers={ctrl_names} | N={args.trials}/ctrl | "
        f"dock={dock.name} | wind={w_spd:.1f}+{w_gst:.1f} m/s (preset={args.wind_preset}, seed={common_batch_seed}) | "
        f"GE={args.ge_preset} ===",
        flush=True,
    )

    try:
        for cname in ctrl_names:
            if cname in ("aruco_2k", "gt_ekf"):
                fb_mode = cname
                ext_spec = None
            else:
                ext_spec = ctrl_reg.get(cname)
                if ext_spec is None:
                    print(f"ERROR: controller '{cname}' not found in ControllerRegistry.", file=sys.stderr)
                    return 3
                if ext_spec.kind != "python" and not ext_spec.built:
                    print(f"ERROR: controller '{cname}' is not built yet. Run build_all.sh first.", file=sys.stderr)
                    return 4
                fb_mode = "external_ctrl"

            base_cfg = WindLandingConfig(
                drone=drone,
                dock=dock,
                feedback_mode=fb_mode,
                controller_spec=ext_spec,
                h_approach_m=float(args.h_approach),
                mu=dock.mu_wing_default,
                wind_enabled=w_en,
                wind_speed_mps=w_spd,
                wind_dir_deg=float(args.wind_dir),
                wind_gust_mps=w_gst,
                wind_gust_period_s=6.0,
                wind_gust_jitter=0.35,
                wind_turb=w_trb,
                wind_seed=common_batch_seed,
                ge_enabled=(args.ge_preset != "off"),
                ge_preset=args.ge_preset,
                ge_seed=common_batch_seed,
                open_gz_gui=False,
                enable_hud_preview=False,
            )
            _, schedule = generate_trial_schedule(
                base_cfg,
                num_trials=args.trials,
                randomize_seed=False,  # identical scenario schedule across all controllers in this CLI run
                randomize_dir=(not args.fixed_dir),
            )

            print(f"\n--- Running '{cname}' ({len(schedule)} trials) ---", flush=True)
            for idx, tcfg in enumerate(schedule, start=1):
                t0 = time.monotonic()
                print(
                    f"[{cname} {idx}/{len(schedule)}] seed={tcfg.wind_seed} dir={tcfg.wind_dir_deg:.1f}° ...",
                    flush=True,
                )
                res = runner.run(tcfg)
                dt_wall = time.monotonic() - t0
                rec = make_trial_record(tcfg, res, batch_id=batch_id, trial_idx=idx)
                all_records.append(rec)
                print(
                    f"  -> {rec['outcome']} | dx={rec['err_x_mm']:+.1f} dy={rec['err_y_mm']:+.1f} "
                    f"r={rec['rad_err_mm']:.1f} mm | yaw={rec['yaw_f_deg']:+.2f}° | "
                    f"tilt={rec['max_tilt_deg']:.1f}° | t_land={rec['land_time_s']:.1f}s "
                    f"FP={rec['aruco_fp']} (wall {dt_wall:.1f}s)",
                    flush=True,
                )
                if res.outcome == "ERROR":
                    print(f"     ERROR_MSG: {res.error_msg}", flush=True)
                if idx < len(schedule):
                    wait_sim_ports_free(timeout_s=4.0)
                    time.sleep(0.35)
    except KeyboardInterrupt:
        print("\nInterrupted by user — stopping simulator...", flush=True)
        runner.stop()

    stats = compute_controller_stats(all_records)
    print("\n=== SUMMARY ===", flush=True)
    print(format_summary_lines(stats, max_ctrls=20), flush=True)

    csv_p, json_p, md_p = export_evaluation_bundle(all_records, Path(args.out_dir))
    print(f"\nReports saved:\n  CSV : {csv_p}\n  JSON: {json_p}\n  MD  : {md_p}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Generate 2 comparative A/B/C plots (off vs nominal vs strong) from ground_effect_ab_results."""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SIM_ROOT = Path("/home/nxd/precision_landing_project_docs/precision_landing_sim")
GE_DIR = SIM_ROOT / "tests/ground_effect"
FIG_DIR = SIM_ROOT / "docs/figures"

COLORS = {"off": "#4C78A8", "nominal": "#F58518", "strong": "#E45756"}
LABELS = {"off": "OFF (Baseline)", "nominal": "NOMINAL (IGE+Recirc+OU)", "strong": "STRONG (Stress 1.6x/2x)"}


def load_case(name: str) -> dict:
    return json.loads((GE_DIR / f"{name}.json").read_text(encoding="utf-8"))


def plot_cushion_and_pwm(out_path: Path) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.2), dpi=160)
    fig.suptitle(
        "Ground Effect & Downwash Recirculation — Cushion, Velocity, PWM & Funnel Disturbance\n"
        "(xb_drone 1.800 kg | Oblique Dock 42 deg PTFE @ (3.20, 1.40, +30 deg) | OFF vs NOMINAL vs STRONG)",
        fontsize=11.5, fontweight="bold", y=0.98,
    )

    ax_f, ax_vz, ax_pwm, ax_rec = axes.ravel()

    # Use offset40 runs (cleaner identical vertical profile starting from dy=+40 mm, z=1.2 m)
    for mode in ("off", "nominal", "strong"):
        data = load_case(f"offset40_{mode}")
        desc = [s for s in data.get("ge_descent_samples", []) if s["phase"] == "descent" and s["h_gt_m"] <= 0.65]
        if not desc:
            continue
        desc.sort(key=lambda r: r["h_gt_m"])
        h = np.array([r["h_gt_m"] for r in desc])
        f_ige = np.array([r["ge_f_ige_z_n"] for r in desc])
        boost = np.array([r["ge_boost_frac"] * 100.0 for r in desc])
        vz = np.array([r["vz_m_s"] for r in desc])
        pwm = np.array([r["pwm_mean"] for r in desc])
        f_rec = np.array([r["ge_f_recirc_y_n"] for r in desc])
        roll = np.array([r["roll_deg"] for r in desc])

        c = COLORS[mode]
        lb = LABELS[mode]
        ax_f.plot(h, f_ige, color=c, lw=2.0, label=f"{lb} (peak {f_ige.max():.2f} N / {boost.max():.1f}%)")
        ax_vz.plot(h, vz, color=c, lw=1.9, label=lb)
        ax_pwm.plot(h, pwm, color=c, lw=1.9, label=lb)
        ax_rec.plot(h, f_rec, color=c, lw=1.9, label=f"{lb} F_rec,y (N)")
        ax_rec.plot(h, roll * 0.2, color=c, lw=1.1, ls="--", alpha=0.75)

    ax_f.axvline(0.042, color="#333333", ls=":", lw=1.2, label="h_cut = 0.042 m")
    ax_f.set_title("A. Vertical IGE Lift Boost vs Height Above Slot Floor")
    ax_f.set_xlabel("h_above_floor (m)")
    ax_f.set_ylabel("F_ige,z (N)")
    ax_f.set_xlim(0.65, 0.0)
    ax_f.grid(True, alpha=0.3)
    ax_f.legend(fontsize=7.6, loc="upper left")

    ax_vz.axhline(-0.25, color="#2ca02c", ls="--", lw=1.3, label="Setpoint v_z = -0.25 m/s")
    ax_vz.axvline(0.30, color="#888888", ls="--", lw=1.0, label="Cushion zone z < 0.30 m")
    ax_vz.axvline(0.042, color="#333333", ls=":", lw=1.2)
    ax_vz.set_title("B. Actual Descent Speed v_z (Air-Cushion Check)")
    ax_vz.set_xlabel("h_above_floor (m)")
    ax_vz.set_ylabel("v_z (m/s, negative = down)")
    ax_vz.set_xlim(0.65, 0.0)
    ax_vz.grid(True, alpha=0.3)
    ax_vz.legend(fontsize=7.6, loc="lower left")

    ax_pwm.axvline(0.30, color="#888888", ls="--", lw=1.0)
    ax_pwm.axvline(0.042, color="#333333", ls=":", lw=1.2)
    ax_pwm.set_title("C. Mean Motor PWM Output (Throttle Drop in Cushion)")
    ax_pwm.set_xlabel("h_above_floor (m)")
    ax_pwm.set_ylabel("Mean PWM (us)")
    ax_pwm.set_xlim(0.65, 0.0)
    ax_pwm.grid(True, alpha=0.3)
    ax_pwm.legend(fontsize=7.6, loc="lower left")

    ax_rec.axvline(0.042, color="#333333", ls=":", lw=1.2)
    ax_rec.set_title("D. V-Funnel Recirculation F_rec,y (solid) & 0.2*Roll (dashed)")
    ax_rec.set_xlabel("h_above_floor (m)")
    ax_rec.set_ylabel("F_rec,y (N) / 0.2*roll (deg)")
    ax_rec.set_xlim(0.65, 0.0)
    ax_rec.grid(True, alpha=0.3)
    ax_rec.legend(fontsize=7.4, loc="upper left")

    fig.tight_layout(rect=[0, 0, 1, 0.92])
    fig.savefig(out_path, dpi=160)
    plt.close(fig)
    print(f"[PLOT] Saved {out_path}")


def plot_landing_accuracy(out_path: Path) -> None:
    combined = json.loads((GE_DIR / "ground_effect_ab_results.json").read_text(encoding="utf-8"))
    cases = combined["cases"]
    modes = ("off", "nominal", "strong")
    x = np.arange(len(modes))
    width = 0.34

    fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.0), dpi=160)
    fig.suptitle(
        "Ground Effect A/B/C Verification — Final Accuracy, Attitude Disturbance, ArUco & RTF\n"
        "(Closed-Loop Visual Mission & +40 mm Lateral Offset Drop @ v_z = -0.25 m/s, h_cut = 0.04 m)",
        fontsize=11.5, fontweight="bold", y=0.98,
    )

    ax_err, ax_att, ax_cut, ax_rtf = axes.ravel()

    # Panel A: Final |err_x| and |err_y| (mm)
    mx = [abs(cases[f"mission_{m}"]["final_error_vs_dock_center"].get("err_x_m", 0.0)) * 1000 for m in modes]
    my = [abs(cases[f"mission_{m}"]["final_error_vs_dock_center"].get("err_y_m", 0.0)) * 1000 for m in modes]
    ox = [abs(cases[f"offset40_{m}"]["final_error_vs_dock_center"].get("err_x_m", 0.0)) * 1000 for m in modes]
    oy = [abs(cases[f"offset40_{m}"]["final_error_vs_dock_center"].get("err_y_m", 0.0)) * 1000 for m in modes]

    w4 = 0.19
    ax_err.bar(x - 1.5 * w4, mx, w4, label="Mission |err_x|", color="#4C78A8")
    ax_err.bar(x - 0.5 * w4, my, w4, label="Mission |err_y|", color="#72B7B2")
    ax_err.bar(x + 0.5 * w4, ox, w4, label="Offset40 |err_x|", color="#F58518")
    ax_err.bar(x + 1.5 * w4, oy, w4, label="Offset40 |err_y|", color="#E45756")
    ax_err.axhline(8.0, color="#E45756", ls="--", lw=1.1, label="Slot |err_y| gate (8 mm)")
    ax_err.axhline(40.0, color="#4C78A8", ls=":", lw=1.1, label="Slot |err_x| gate (40 mm)")
    ax_err.set_xticks(x, [m.upper() for m in modes])
    ax_err.set_ylabel("Final settled error (mm)")
    ax_err.set_title("A. Final Settled Position Error vs Dock Center")
    ax_err.grid(True, axis="y", alpha=0.3)
    ax_err.legend(fontsize=7.2, ncol=2)

    # Panel B: Max |roll| & |pitch| during z < 0.30 m descent vs post-cutoff settle
    m_desc_r = [cases[f"mission_{m}"]["ground_effect_metrics"].get("max_abs_roll_desc_deg", 0.0) for m in modes]
    o_desc_r = [cases[f"offset40_{m}"]["ground_effect_metrics"].get("max_abs_roll_desc_deg", 0.0) for m in modes]
    o_desc_p = [cases[f"offset40_{m}"]["ground_effect_metrics"].get("max_abs_pitch_desc_deg", 0.0) for m in modes]
    o_post_r = [cases[f"offset40_{m}"]["ground_effect_metrics"].get("post_cutoff_max_roll_deg", 0.0) for m in modes]
    ax_att.bar(x - 1.5 * w4, m_desc_r, w4, label="Mission sub-30cm |roll|", color="#4C78A8")
    ax_att.bar(x - 0.5 * w4, o_desc_r, w4, label="Offset40 sub-30cm |roll|", color="#F58518")
    ax_att.bar(x + 0.5 * w4, o_desc_p, w4, label="Offset40 sub-30cm |pitch|", color="#B279A2")
    ax_att.bar(x + 1.5 * w4, o_post_r, w4, label="Offset40 post-cut max |roll|", color="#54A24B")
    ax_att.set_xticks(x, [m.upper() for m in modes])
    ax_att.set_ylabel("Attitude angle (deg)")
    ax_att.set_title("B. Peak Roll/Pitch Disturbance (Pre- vs Post-Cutoff)")
    ax_att.grid(True, axis="y", alpha=0.3)
    ax_att.legend(fontsize=7.3)

    # Panel C: Offset40 dy_dock before cutoff vs final settled |err_y| & self-centering shift
    pre_dy = [cases[f"offset40_{m}"]["ground_effect_metrics"].get("pre_cutoff_dy_m", 0.0) * 1000 for m in modes]
    shift_y = [cases[f"offset40_{m}"].get("self_centering_shift_m", 0.0) * 1000 if cases[f"offset40_{m}"].get("self_centering_shift_m") is not None else 0.0 for m in modes]
    end_dy = [cases[f"offset40_{m}"]["final_error_vs_dock_center"].get("err_y_m", 0.0) * 1000 for m in modes]
    ax_cut.bar(x - width / 3, pre_dy, width / 1.5, label="Pre-cut dy_dock (mm)", color="#F58518")
    ax_cut.bar(x, shift_y, width / 1.5, label="Self-centering shift (mm)", color="#4C78A8")
    ax_cut.bar(x + width / 3, end_dy, width / 1.5, label="Final err_y (mm)", color="#54A24B")
    ax_cut.axhline(40.0, color="#888888", ls="--", lw=1.0, label="Target +40 mm")
    ax_cut.axhline(0.0, color="#333333", lw=0.8)
    ax_cut.set_xticks(x, [m.upper() for m in modes])
    ax_cut.set_ylabel("Lateral offset / shift (mm)")
    ax_cut.set_title("C. +40 mm Drop: Pre-Cutoff Drift & PTFE Self-Centering")
    ax_cut.grid(True, axis="y", alpha=0.3)
    ax_cut.legend(fontsize=7.4)

    # Panel D: RTF + ArUco frames (Mission) & PWM drop
    rtf_m = [cases[f"mission_{m}"]["ground_effect_metrics"].get("rtf", 0.0) for m in modes]
    rtf_o = [cases[f"offset40_{m}"]["ground_effect_metrics"].get("rtf", 0.0) for m in modes]
    bars1 = ax_rtf.bar(x - width / 2, rtf_m, width, label="Mission RTF", color="#4C78A8")
    bars2 = ax_rtf.bar(x + width / 2, rtf_o, width, label="Offset40 RTF", color="#F58518")
    ax_rtf.axhline(1.0, color="#2ca02c", ls="--", lw=1.1, label="Real-time (1.0x)")
    for b, m in zip(bars1, modes):
        aruco_n = cases[f"mission_{m}"].get("total_aruco_frames", 0)
        fp_n = cases[f"mission_{m}"].get("false_positive_count", 0)
        ax_rtf.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.03,
                    f"{b.get_height():.2f}x\n{aruco_n}f/{fp_n}FP", ha="center", va="bottom", fontsize=7.0)
    for b in bars2:
        ax_rtf.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.03,
                    f"{b.get_height():.2f}x", ha="center", va="bottom", fontsize=7.0)
    ax_rtf.set_ylim(0, max(max(rtf_m), max(rtf_o), 1.0) * 1.48)
    ax_rtf.set_xticks(x, [m.upper() for m in modes])
    ax_rtf.set_ylabel("Real-Time Factor (RTF)")
    ax_rtf.set_title("D. Simulation Speed (RTF) & Mission ArUco Frames / FP")
    ax_rtf.grid(True, axis="y", alpha=0.3)
    ax_rtf.legend(fontsize=7.5, loc="upper left", ncol=3)

    fig.tight_layout(rect=[0, 0, 1, 0.92])
    fig.savefig(out_path, dpi=160)
    plt.close(fig)
    print(f"[PLOT] Saved {out_path}")


def main() -> int:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    plot_cushion_and_pwm(FIG_DIR / "fig_ground_effect_ab_cushion_and_pwm.png")
    plot_landing_accuracy(FIG_DIR / "fig_ground_effect_ab_landing_accuracy.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

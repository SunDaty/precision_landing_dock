#!/usr/bin/env python3
"""Separate Live Demo — OUTPUT 2: Optimal PTFE Dock Funnel, Flight Envelope & Active Cutoff.

Showcases ONLY Output 2 (mechanical self-centering & optimal flight limits), isolated
from ArUco vision:
  - Applies exact Output 2 ArduPilot params (LAND_SPEED=25, LAND_SPEED_HIGH=50,
    LAND_ALT_LOW=100, LAND_REPOSITION=0, ATC_ANGLE_MAX=20, WPNAV_SPEED_DN=35,
    DISARM_DELAY=10 on takeoff -> 2 on descent).
  - Takes off from H-pad (0, 0) to 2.0 m, then hovers above dock with intentional
    lateral offset Delta_y = +40 mm (over the slick 42 deg PTFE left wing, mu=0.22).
  - Descends at exact optimal terminal speed v_z = -0.25 m/s (|v_xy| <= 0.25 m/s).
  - Triggers active motor cutoff (FORCE_DISARM_MAGIC = 21196) at h_cut <= 0.042 m
    (clear of the 45.9 mm wing), dropping pwm_spread -> 0 us (zero wall-fight!).
  - Drone slides passively down the 42 deg PTFE wing and self-centers to |y| <= 8 mm!

Captures ORIG_ENV BEFORE importing cv2 so Gazebo Harmonic's system Qt5 never loads
OpenCV's bundled Qt xcb plugin.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable

# Snapshot clean environment BEFORE importing cv2 (prevents Qt5 xcb crash in Gazebo).
ORIG_ENV = os.environ.copy()

import cv2
import numpy as np
from pymavlink import mavutil

import gz.transport13 as gzt
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.float_v_pb2 import Float_V


SIM_ROOT = Path("/home/nxd/precision_landing_project_docs/precision_landing_sim")
WORLD_SDF = SIM_ROOT / "worlds/precision_landing.sdf"
MODELS_DIR = SIM_ROOT / "models"
LOCAL_PLUGIN_DIR = SIM_ROOT / "plugins/build"
PLUGIN_DIR = Path("/home/nxd/ardupilot_gazebo/build")
ARDUCOPTER_BIN = Path("/home/nxd/ardupilot/build/sitl/bin/arducopter")
PARAM_DEFAULTS = (
    "/home/nxd/ardupilot/Tools/autotest/default_params/copter.parm,"
    "/home/nxd/ardupilot/Tools/autotest/default_params/gazebo-iris.parm"
)
SITL_TMP_DIR = Path("/tmp/xb_demo_output2")
OUT_DIR = SIM_ROOT / "tests/mission"
CAPTURES_DIR = OUT_DIR / "captures"
REPORT_JSON = OUT_DIR / "output2_dock_flight_report.json"

CAMERA_TOPIC = "/xb_drone/camera/image"
POSE_TOPIC = "/world/precision_landing/dynamic_pose/info"
GE_TOPIC = "/xb_drone/ground_effect/state"
DOCK_WORLD_XYZ = np.array([3.20, 1.40, 0.0], dtype=np.float64)
DOCK_YAW_ENU_RAD = math.radians(30.0)
DOCK_YAW_NED_RAD = math.pi / 2.0 - DOCK_YAW_ENU_RAD
MAIN_FLOOR_Z = 0.012
OFFSET_Y_TARGET_M = 0.040  # Intentional +40 mm lateral offset in dock frame
CUTOFF_H_ABOVE_FLOOR_M = 0.042
FORCE_DISARM_MAGIC = 21196
MAV_SYS_STATUS_PREARM_CHECK = 0x10000000


def world_to_dock_frame(gt: dict[str, float]) -> tuple[float, float, float]:
    dx_w = gt["x"] - DOCK_WORLD_XYZ[0]
    dy_w = gt["y"] - DOCK_WORLD_XYZ[1]
    c = math.cos(DOCK_YAW_ENU_RAD)
    s = math.sin(DOCK_YAW_ENU_RAD)
    dx_d = c * dx_w + s * dy_w
    dy_d = -s * dx_w + c * dy_w
    dyaw = (gt["yaw"] - math.degrees(DOCK_YAW_ENU_RAD) + 180.0) % 360.0 - 180.0
    return dx_d, dy_d, dyaw


def build_temp_world(dock: str, friction: str, out_dir: Path) -> Path:
    """Create temporary world SDF in /tmp/ for baseline dock or optimal PLA override."""
    txt = WORLD_SDF.read_text(encoding="utf-8")
    if dock == "baseline":
        txt = txt.replace("model://landing_dock_optimal", "model://landing_dock_baseline")
    elif friction == "pla":
        # Create a temporary PLA copy of landing_dock_optimal (mu_wing = 0.40, mu_floor = 0.45)
        tmp_models = out_dir / "models"
        dst = tmp_models / "landing_dock_optimal_pla"
        if dst.exists():
            shutil.rmtree(dst, ignore_errors=True)
        shutil.copytree(MODELS_DIR / "landing_dock_optimal", dst)
        sdf_p = dst / "model.sdf"
        msdf = sdf_p.read_text(encoding="utf-8")
        msdf = msdf.replace('name="landing_dock_optimal"', 'name="landing_dock_optimal_pla"')
        msdf = msdf.replace("model://landing_dock_optimal/", "model://landing_dock_optimal_pla/")
        msdf = msdf.replace("<mu>0.220</mu><mu2>0.220</mu2>", "<mu>0.400</mu><mu2>0.400</mu2>")
        sdf_p.write_text(msdf, encoding="utf-8")
        txt = txt.replace("model://landing_dock_optimal", "model://landing_dock_optimal_pla")
    out_world = out_dir / "temp_world.sdf"
    out_world.write_text(txt, encoding="utf-8")
    return out_world


def make_gz_env() -> dict[str, str]:
    env = ORIG_ENV.copy()
    env.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
    env.pop("QT_QPA_FONTDIR", None)
    qt_plugin_path = env.get("QT_PLUGIN_PATH", "")
    if qt_plugin_path:
        cleaned = [p for p in qt_plugin_path.split(":") if p and "cv2" not in p]
        if cleaned:
            env["QT_PLUGIN_PATH"] = ":".join(cleaned)
        else:
            env.pop("QT_PLUGIN_PATH", None)
    env["GZ_SIM_RESOURCE_PATH"] = f"{MODELS_DIR}:{env.get('GZ_SIM_RESOURCE_PATH', '')}"
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = f"{LOCAL_PLUGIN_DIR}:{PLUGIN_DIR}:{env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}"
    return env


def print_log_tail(log_path: Path, lines: int = 25) -> None:
    if log_path.exists():
        print(f"--- Last {lines} lines of {log_path} ---")
        print("\n".join(log_path.read_text(errors="ignore").splitlines()[-lines:]))


def quat_to_rpy_deg(qw: float, qx: float, qy: float, qz: float) -> tuple[float, float, float]:
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def draw_gauge(
    canvas: np.ndarray,
    x: int,
    y: int,
    w: int,
    label: str,
    val: float,
    max_val: float,
    opt_val: float,
    lim_val: float,
    unit: str,
    value_text: str,
) -> None:
    cv2.putText(canvas, f"{label}: {value_text}", (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 242, 250), 1, cv2.LINE_AA)
    bx, by, bw, bh = x, y + 8, w, 16
    cv2.rectangle(canvas, (bx, by), (bx + bw, by + bh), (42, 48, 58), -1)
    frac = max(0.0, min(1.0, abs(val) / max_val))
    fill_col = (60, 220, 120) if abs(val) <= opt_val * 1.15 else ((0, 200, 255) if abs(val) <= lim_val else (60, 70, 255))
    cv2.rectangle(canvas, (bx, by), (bx + int(bw * frac), by + bh), fill_col, -1)
    ox = bx + int(bw * min(1.0, opt_val / max_val))
    lx = bx + int(bw * min(1.0, lim_val / max_val))
    cv2.line(canvas, (ox, by - 2), (ox, by + bh + 2), (100, 255, 160), 2)
    cv2.line(canvas, (lx, by - 2), (lx, by + bh + 2), (70, 80, 255), 2)
    cv2.putText(canvas, f"opt {opt_val:g}{unit}", (bx, by + bh + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (120, 235, 165), 1, cv2.LINE_AA)
    cv2.putText(canvas, f"lim {lim_val:g}{unit}", (bx + bw - 78, by + bh + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (120, 130, 255), 1, cv2.LINE_AA)


def render_output2_dashboard(
    rgb: np.ndarray | None,
    phase: str,
    gt: dict[str, float],
    vz_mps: float,
    vxy_mps: float,
    servos: list[int],
    armed: bool,
    cutoff_info: dict[str, Any],
) -> np.ndarray:
    canvas = np.full((720, 1280, 3), (20, 24, 32), dtype=np.uint8)

    # Left panel: downward camera feed + lateral offset envelope overlay (680x510)
    if rgb is not None:
        cam_bgr = cv2.resize(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), (640, 360), interpolation=cv2.INTER_AREA)
    else:
        cam_bgr = np.full((360, 640, 3), (35, 40, 48), dtype=np.uint8)
    canvas[80:440, 24:664] = cam_bgr
    cv2.rectangle(canvas, (24, 80), (664, 440), (70, 160, 220), 2)

    # Draw lateral slot & funnel envelope bar under camera view
    dx_d, dy_d, _ = world_to_dock_frame(gt)
    dy_mm = dy_d * 1000.0
    dx_mm = dx_d * 1000.0
    h_floor_mm = (gt["z"] - MAIN_FLOOR_Z) * 1000.0
    cv2.putText(canvas, "OUTPUT 2: OPTIMAL PTFE DOCK (86mm / 42deg) & FLIGHT ENVELOPE", (24, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (100, 215, 255), 2, cv2.LINE_AA)
    cv2.putText(canvas, f"PHASE: {phase}", (24, 68), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (235, 240, 248), 1, cv2.LINE_AA)

    # Lateral cross-section schematic of dock funnel (Y in [-120, +120] mm)
    sx0, sy0, sw, sh = 24, 470, 640, 220
    cv2.rectangle(canvas, (sx0, sy0), (sx0 + sw, sy0 + sh), (28, 34, 44), -1)
    cv2.rectangle(canvas, (sx0, sy0), (sx0 + sw, sy0 + sh), (70, 90, 110), 1)
    cv2.putText(canvas, "LATERAL FUNNEL CROSS-SECTION (PTFE mu=0.22, slot +-43mm, capture +-90mm)", (sx0 + 16, sy0 + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (180, 215, 245), 1, cv2.LINE_AA)

    def y_to_px(y_mm: float) -> int:
        return sx0 + sw // 2 - int(y_mm * 2.2)  # Left (+Y) on left side

    def z_to_px(z_mm: float) -> int:
        return sy0 + sh - 28 - int(max(-5.0, min(140.0, z_mm)) * 1.15)

    # Capture envelope shading (+-90 mm)
    cv2.rectangle(canvas, (y_to_px(90), sy0 + 40), (y_to_px(-90), z_to_px(0)), (38, 48, 60), -1)
    # Slot floor (+-43 mm at Z=12 mm)
    cv2.line(canvas, (y_to_px(43), z_to_px(12)), (y_to_px(-43), z_to_px(12)), (190, 200, 215), 4)
    # 42 deg PTFE wings from (+-43, 12) up to (+-180, 135) -> clipped to +-120 mm
    wing_top_z = 12.0 + (120.0 - 43.0) * math.tan(math.radians(42.0))
    cv2.line(canvas, (y_to_px(43), z_to_px(12)), (y_to_px(120), z_to_px(wing_top_z)), (220, 175, 50), 4)
    cv2.line(canvas, (y_to_px(-43), z_to_px(12)), (y_to_px(-120), z_to_px(wing_top_z)), (220, 175, 50), 4)
    # h_cut dashed line (Z=52 mm = 40 mm above floor)
    cv2.line(canvas, (y_to_px(110), z_to_px(52)), (y_to_px(-110), z_to_px(52)), (0, 220, 255), 1)
    cv2.putText(canvas, "h_cut=40mm", (y_to_px(-108), z_to_px(52) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 220, 255), 1, cv2.LINE_AA)
    # Drone fuselage lower box (81.24 mm wide)
    dr_y = y_to_px(dy_mm)
    dr_z = z_to_px(max(12.0, gt["z"] * 1000.0))
    cv2.circle(canvas, (dr_y, dr_z), 10, (0, 255, 110) if abs(dy_mm) <= 8.0 else (0, 190, 255), -1)
    cv2.line(canvas, (y_to_px(0), sy0 + 40), (y_to_px(0), z_to_px(0)), (80, 110, 95), 1)
    cv2.putText(canvas, f"Drone: dy={dy_mm:+.1f}mm  dx={dx_mm:+.1f}mm  h_floor={h_floor_mm:.1f}mm", (sx0 + 16, sy0 + sh - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (235, 245, 255), 1, cv2.LINE_AA)

    # Right panel: live telemetry gauges vs Output 2 optimal & limit values
    rx, rw = 700, 540
    cv2.rectangle(canvas, (rx - 14, 80), (1256, 690), (28, 34, 44), -1)
    cv2.rectangle(canvas, (rx - 14, 80), (1256, 690), (70, 90, 110), 1)

    draw_gauge(canvas, rx, 112, rw, "Vertical Speed |v_z|", abs(vz_mps), 0.80, 0.25, 0.60, "m/s", f"{vz_mps:+.2f} m/s")
    draw_gauge(canvas, rx, 174, rw, "Horizontal Speed |v_xy|", vxy_mps, 0.60, 0.25, 0.45, "m/s", f"{vxy_mps:.2f} m/s")
    draw_gauge(canvas, rx, 236, rw, "Lateral Offset |Delta_y|", abs(dy_mm), 120.0, 43.0, 90.0, "mm", f"{dy_mm:+.1f} mm")
    draw_gauge(canvas, rx, 298, rw, "Max Tilt |Roll/Pitch|", max(abs(gt["roll"]), abs(gt["pitch"])), 12.0, 5.0, 8.0, "deg", f"r={gt['roll']:+.1f} p={gt['pitch']:+.1f} deg")

    # Motor PWM bars + spread
    pwm_spread = (max(servos) - min(servos)) if servos and min(servos) > 0 else 0
    cv2.putText(canvas, f"MOTORS ({'ARMED' if armed else 'CUTOFF/DISARMED'})  pwm_spread = {pwm_spread} us", (rx, 372), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (80, 255, 140) if not armed else (255, 220, 100), 2, cv2.LINE_AA)
    for i, pwm in enumerate(servos[:4]):
        bx = rx + i * 135
        by = 388
        cv2.rectangle(canvas, (bx, by), (bx + 115, by + 24), (42, 48, 58), -1)
        pfrac = max(0.0, min(1.0, (pwm - 1000) / 1000.0))
        pcol = (80, 200, 255) if armed else (90, 100, 115)
        cv2.rectangle(canvas, (bx, by), (bx + int(115 * pfrac), by + 24), pcol, -1)
        cv2.putText(canvas, f"M{i+1}: {pwm}", (bx + 8, by + 17), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1, cv2.LINE_AA)

    # Cutoff & Self-Centering Result Card
    cv2.rectangle(canvas, (rx, 434), (rx + rw, 668), (18, 22, 30), -1)
    cv2.rectangle(canvas, (rx, 434), (rx + rw, 668), (0, 210, 255), 1)
    cv2.putText(canvas, "ACTIVE CUTOFF & PASSIVE SELF-CENTERING", (rx + 14, 464), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (100, 220, 255), 2, cv2.LINE_AA)
    cv2.putText(canvas, "Params: LAND_SPD=25  HIGH=50  ALT_LOW=100  ANGLE_MAX=20", (rx + 14, 492), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (190, 205, 225), 1, cv2.LINE_AA)
    if cutoff_info.get("triggered"):
        cy_mm = cutoff_info["cutoff_delta_y_m"] * 1000.0
        ch_mm = cutoff_info["cutoff_h_m"] * 1000.0
        shift_mm = cy_mm - dy_mm
        cv2.putText(canvas, f"CUTOFF TRIGGERED: h={ch_mm:.1f}mm  dy_at_cut={cy_mm:+.1f}mm", (rx + 14, 528), cv2.FONT_HERSHEY_SIMPLEX, 0.49, (80, 255, 140), 2, cv2.LINE_AA)
        cv2.putText(canvas, f"Pre-cut PWM spread:  {cutoff_info.get('pre_pwm_spread', 0)} us", (rx + 14, 558), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (230, 240, 250), 1, cv2.LINE_AA)
        cv2.putText(canvas, f"Post-cut PWM spread: {pwm_spread} us (no wall-fight!)", (rx + 14, 586), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (80, 255, 140), 1, cv2.LINE_AA)
        cv2.putText(canvas, f"Self-centering shift: {cy_mm:+.1f}mm -> {dy_mm:+.1f}mm (delta {shift_mm:+.1f}mm)", (rx + 14, 622), cv2.FONT_HERSHEY_SIMPLEX, 0.49, (0, 230, 255), 2, cv2.LINE_AA)
        cv2.putText(canvas, f"Final tilt: roll={gt['roll']:+.2f} deg, pitch={gt['pitch']:+.2f} deg", (rx + 14, 650), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (235, 245, 255), 1, cv2.LINE_AA)
    else:
        cv2.putText(canvas, f"Waiting for cutoff at h_floor <= {CUTOFF_H_ABOVE_FLOOR_M*1000:.0f} mm...", (rx + 14, 536), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (210, 220, 235), 1, cv2.LINE_AA)
        cv2.putText(canvas, f"Intentional wing offset: dy = +{OFFSET_Y_TARGET_M*1000:.0f} mm", (rx + 14, 568), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 210, 90), 1, cv2.LINE_AA)
    return canvas


class CameraReceiver:
    def __init__(self, topic: str) -> None:
        self._lock = threading.Lock()
        self._frame: np.ndarray | None = None
        self._count = 0
        self._node = gzt.Node()
        if not self._node.subscribe(Image, topic, self._on_image):
            raise RuntimeError(f"Failed to subscribe to {topic}")

    def _on_image(self, msg: Image) -> None:
        if msg.width <= 0 or msg.height <= 0 or not msg.data:
            return
        ch = len(msg.data) // (msg.width * msg.height)
        if ch not in (3, 4):
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, ch))
        if ch == 4:
            arr = arr[:, :, :3]
        with self._lock:
            self._frame = arr.copy()
            self._count += 1

    def latest(self) -> tuple[int, np.ndarray | None]:
        with self._lock:
            return self._count, (None if self._frame is None else self._frame.copy())

    def wait_fresh(
        self,
        after_count: int,
        timeout_s: float = 35.0,
        gz_proc: subprocess.Popen | None = None,
        stop_fn: Callable[[], bool] | None = None,
    ) -> tuple[int, np.ndarray]:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if stop_fn is not None and stop_fn():
                raise InterruptedError("Interrupted waiting for camera frame")
            if gz_proc is not None and gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo exited early with code {gz_proc.returncode}")
            cnt, frm = self.latest()
            if frm is not None and cnt > after_count:
                return cnt, frm
            time.sleep(0.02)
        raise TimeoutError(f"Timed out waiting for camera frame > {after_count}")


class GroundTruthPoseReceiver:
    def __init__(self, topic: str) -> None:
        self._lock = threading.Lock()
        self._pose = {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        self._node = gzt.Node()
        if not self._node.subscribe(Pose_V, topic, self._on_pose):
            raise RuntimeError(f"Failed to subscribe to {topic}")

    def _on_pose(self, msg: Pose_V) -> None:
        for p in msg.pose:
            if p.name == "xb_drone":
                r, pi, y = quat_to_rpy_deg(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                with self._lock:
                    self._pose = {
                        "x": float(p.position.x), "y": float(p.position.y), "z": float(p.position.z),
                        "roll": float(r), "pitch": float(pi), "yaw": float(y),
                    }
                break

    def get(self) -> dict[str, float]:
        with self._lock:
            return dict(self._pose)


class GroundEffectReceiver:
    def __init__(self, topic: str) -> None:
        self._lock = threading.Lock()
        self._data: list[float] = [0.0] * 14
        self._node = gzt.Node()
        self._ok = bool(self._node.subscribe(Float_V, topic, self._on_msg))

    def _on_msg(self, msg: Float_V) -> None:
        if len(msg.data) >= 14:
            with self._lock:
                self._data = [float(v) for v in msg.data[:14]]

    def get(self) -> dict[str, float]:
        with self._lock:
            d = self._data
        return {
            "ge_sim_t": d[0],
            "ge_enabled": d[1],
            "ge_t_oge_n": d[2],
            "ge_mean_h_rot_m": d[3],
            "ge_boost_frac": d[4],
            "ge_f_ige_z_n": d[5],
            "ge_f_recirc_x_n": d[6],
            "ge_f_recirc_y_n": d[7],
            "ge_tau_recirc_x_nm": d[8],
            "ge_f_turb_x_n": d[9],
            "ge_f_turb_y_n": d[10],
            "ge_f_turb_z_n": d[11],
            "ge_f_tot_z_n": d[12],
            "ge_max_omega": d[13],
        }


def compute_ge_metrics(samples: list[dict[str, Any]], ge_mode: str, rtf: float) -> dict[str, Any]:
    desc = [s for s in samples if s["phase"] == "descent"]
    sub30 = [s for s in desc if s["h_gt_m"] < 0.30]
    hi_ref = [s for s in desc if 0.50 <= s["h_gt_m"] <= 0.80]
    settle = [s for s in samples if s["phase"] == "settle"]
    pre_cut = desc[-1] if desc else {}
    sub30_pwms = [s["pwm_mean"] for s in sub30 if s["pwm_mean"] > 0]
    hi_pwms = [s["pwm_mean"] for s in hi_ref if s["pwm_mean"] > 0]
    mean_sub30_pwm = sum(sub30_pwms) / len(sub30_pwms) if sub30_pwms else 0.0
    mean_hi_pwm = sum(hi_pwms) / len(hi_pwms) if hi_pwms else 0.0
    tail_settle = settle[-5:] if len(settle) >= 5 else settle
    return {
        "ge_mode": ge_mode,
        "rtf": round(rtf, 3),
        "sample_count_descent": len(desc),
        "sample_count_settle": len(settle),
        "sub30cm_mean_vz_m_s": round(sum(s["vz_m_s"] for s in sub30) / len(sub30), 4) if sub30 else 0.0,
        "sub30cm_min_abs_vz_m_s": round(min(abs(s["vz_m_s"]) for s in sub30), 4) if sub30 else 0.0,
        "sub30cm_max_vz_m_s": round(max(s["vz_m_s"] for s in sub30), 4) if sub30 else 0.0,
        "sub30cm_mean_pwm": round(mean_sub30_pwm, 1),
        "high_alt_ref_pwm": round(mean_hi_pwm, 1),
        "pwm_drop_sub30cm_us": round(mean_hi_pwm - mean_sub30_pwm, 1) if (mean_hi_pwm > 0 and mean_sub30_pwm > 0) else 0.0,
        "sub30cm_mean_throttle_pct": round(sum(s["throttle_pct"] for s in sub30) / len(sub30), 1) if sub30 else 0.0,
        "max_ige_boost_pct": round(max((s["ge_boost_frac"] * 100.0 for s in desc), default=0.0), 2),
        "max_f_ige_z_n": round(max((s["ge_f_ige_z_n"] for s in desc), default=0.0), 3),
        "max_abs_f_recirc_y_n": round(max((abs(s["ge_f_recirc_y_n"]) for s in desc), default=0.0), 3),
        "max_abs_tau_recirc_x_nm": round(max((abs(s["ge_tau_recirc_x_nm"]) for s in desc), default=0.0), 4),
        "pre_cutoff_h_m": round(pre_cut.get("h_gt_m", 0.0), 4),
        "pre_cutoff_dx_m": round(pre_cut.get("dx_dock_m", 0.0), 4),
        "pre_cutoff_dy_m": round(pre_cut.get("dy_dock_m", 0.0), 4),
        "pre_cutoff_roll_deg": round(pre_cut.get("roll_deg", 0.0), 3),
        "pre_cutoff_pitch_deg": round(pre_cut.get("pitch_deg", 0.0), 3),
        "pre_cutoff_pwm_spread": int(pre_cut.get("pwm_spread", 0)),
        "max_abs_roll_desc_deg": round(max((abs(s["roll_deg"]) for s in sub30), default=0.0), 3),
        "max_abs_pitch_desc_deg": round(max((abs(s["pitch_deg"]) for s in sub30), default=0.0), 3),
        "post_cutoff_max_roll_deg": round(max((abs(s["roll_deg"]) for s in settle), default=0.0), 3),
        "post_cutoff_max_pitch_deg": round(max((abs(s["pitch_deg"]) for s in settle), default=0.0), 3),
        "post_cutoff_settled_ge_force_n": round(max((abs(s["ge_f_tot_z_n"]) for s in tail_settle), default=0.0), 6),
        "post_cutoff_settled_max_omega": round(max((abs(s["ge_max_omega"]) for s in tail_settle), default=0.0), 3),
    }


class TelemetryState:
    def __init__(self) -> None:
        self.mode = "UNKNOWN"
        self.armed = False
        self.prearm_healthy = False
        self.ekf_flags = 0
        self.gps_fix = 0
        self.rel_alt_m = 0.0
        self.pos_n = 0.0
        self.pos_e = 0.0
        self.pos_d = 0.0
        self.vn = 0.0
        self.ve = 0.0
        self.vd = 0.0
        self.throttle_pct = 0.0
        self.servos = [0, 0, 0, 0]
        self.sim_time_s = 0.0
        self.ekf_using_gps = False

    def ingest(self, msg: Any) -> None:
        mt = msg.get_type()
        if mt == "HEARTBEAT" and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            self.mode = mavutil.mode_string_v10(msg)
        elif mt == "SYS_STATUS":
            self.prearm_healthy = bool(msg.onboard_control_sensors_health & MAV_SYS_STATUS_PREARM_CHECK)
        elif mt == "EKF_STATUS_REPORT":
            self.ekf_flags = int(msg.flags)
        elif mt == "GPS_RAW_INT":
            self.gps_fix = int(msg.fix_type)
        elif mt == "GLOBAL_POSITION_INT":
            self.rel_alt_m = float(msg.relative_alt) / 1000.0
            self.sim_time_s = max(self.sim_time_s, float(msg.time_boot_ms) / 1000.0)
        elif mt == "LOCAL_POSITION_NED":
            self.pos_n, self.pos_e, self.pos_d = float(msg.x), float(msg.y), float(msg.z)
            self.vn, self.ve, self.vd = float(msg.vx), float(msg.vy), float(msg.vz)
        elif mt == "SERVO_OUTPUT_RAW":
            self.servos = [int(msg.servo1_raw), int(msg.servo2_raw), int(msg.servo3_raw), int(msg.servo4_raw)]
        elif mt == "VFR_HUD":
            self.throttle_pct = float(msg.throttle)
        elif mt == "STATUSTEXT":
            txt = msg.text.strip()
            print(f"  [AP] {txt}")
            if "EKF" in txt and "is using GPS" in txt:
                self.ekf_using_gps = True


def drain_mav(mav: Any, state: TelemetryState, limit: int = 100) -> None:
    for _ in range(limit):
        m = mav.recv_match(blocking=False)
        if m is None:
            break
        state.ingest(m)


def send_param(mav: Any, name: str, value: float) -> None:
    mav.mav.param_set_send(
        mav.target_system, mav.target_component,
        name.encode("ascii"), float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
    )


def send_pos_ned(mav: Any, n_m: float, e_m: float, d_m: float, yaw_rad: float = math.pi / 2.0) -> None:
    mav.mav.set_position_target_local_ned_send(
        0, mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000101111111000,
        float(n_m), float(e_m), float(d_m),
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        float(yaw_rad), 0.0,
    )


def send_vel_ned(mav: Any, vn: float, ve: float, vd: float, yaw_rad: float = math.pi / 2.0) -> None:
    mav.mav.set_position_target_local_ned_send(
        0, mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000101111000111,
        0.0, 0.0, 0.0,
        float(vn), float(ve), float(vd),
        0.0, 0.0, 0.0,
        float(yaw_rad), 0.0,
    )


def send_disarm(mav: Any, force: bool = True) -> None:
    mav.mav.command_long_send(
        mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
        0, FORCE_DISARM_MAGIC if force else 0, 0, 0, 0, 0, 0,
    )


def set_mode(mav: Any, state: TelemetryState, mode_name: str, timeout_s: float = 15.0) -> None:
    mode_id = mav.mode_mapping()[mode_name]
    deadline = time.time() + timeout_s
    last_send = 0.0
    while time.time() < deadline:
        if time.time() - last_send > 1.0:
            mav.mav.set_mode_send(mav.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)
            last_send = time.time()
        drain_mav(mav, state)
        if state.mode == mode_name:
            print(f"[INFO] Mode: {mode_name}")
            return
        time.sleep(0.05)
    raise TimeoutError(f"Timed out waiting for mode {mode_name}")


def arm_vehicle(mav: Any, state: TelemetryState, timeout_s: float = 25.0) -> None:
    deadline = time.time() + timeout_s
    last_send = 0.0
    while time.time() < deadline:
        if time.time() - last_send > 1.5:
            mav.mav.command_long_send(
                mav.target_system, mav.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1, 0, 0, 0, 0, 0, 0,
            )
            last_send = time.time()
        drain_mav(mav, state)
        if state.armed:
            print("[INFO] Armed")
            return
        time.sleep(0.05)
    raise TimeoutError("Failed to arm vehicle")


def connect_mavlink(
    timeout_s: float = 40.0,
    gz_proc: subprocess.Popen | None = None,
    sitl_proc: subprocess.Popen | None = None,
    stop_fn: Callable[[], bool] | None = None,
) -> Any:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if stop_fn is not None and stop_fn():
            raise InterruptedError("Interrupted while connecting MAVLink")
        if gz_proc is not None and gz_proc.poll() is not None:
            raise RuntimeError(f"Gazebo exited early with code {gz_proc.returncode}")
        if sitl_proc is not None and sitl_proc.poll() is not None:
            raise RuntimeError(f"ArduPilot SITL exited early with code {sitl_proc.returncode}")
        try:
            mav = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
            if mav.wait_heartbeat(timeout=2.0) is not None:
                print(f"[INFO] MAVLink connected (sys={mav.target_system}, comp={mav.target_component})")
                return mav
            mav.close()
        except Exception:
            pass
        time.sleep(0.3)
    raise TimeoutError("Failed to connect MAVLink on tcp:127.0.0.1:5760")


def terminate_proc_group(proc: subprocess.Popen | None, name: str) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGTERM)
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            os.killpg(pgid, signal.SIGKILL)
            proc.wait(timeout=3.0)
    except Exception as exc:
        print(f"[WARN] Cleanup error for {name}: {exc}")


def run_demo(
    gui: bool = False,
    hud: bool = False,
    dock: str = "optimal",
    friction: str | None = None,
    ge_mode: str = "default",
    report_out: Path | None = None,
) -> int:
    global MAIN_FLOOR_Z
    if friction is None:
        friction = "pla" if dock == "baseline" else "ptfe"
    if dock == "baseline":
        friction = "pla"
        MAIN_FLOOR_Z = 0.00755
    else:
        MAIN_FLOOR_Z = 0.012

    CAPTURES_DIR.mkdir(parents=True, exist_ok=True)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out_report_path = report_out if report_out is not None else REPORT_JSON
    out_report_path.parent.mkdir(parents=True, exist_ok=True)
    if SITL_TMP_DIR.exists():
        shutil.rmtree(SITL_TMP_DIR, ignore_errors=True)
    SITL_TMP_DIR.mkdir(parents=True, exist_ok=True)

    active_world = WORLD_SDF
    env = make_gz_env()
    if ge_mode != "default":
        env["XB_GROUND_EFFECT"] = ge_mode
    if dock == "baseline" or friction == "pla":
        active_world = build_temp_world(dock, friction, SITL_TMP_DIR)
        tmp_models = SITL_TMP_DIR / "models"
        if tmp_models.exists():
            env["GZ_SIM_RESOURCE_PATH"] = f"{tmp_models}:{env['GZ_SIM_RESOURCE_PATH']}"

    gz_cmd = ["gz", "sim", "-r", str(active_world)] if gui else ["gz", "sim", "-s", "-r", "--headless-rendering", str(active_world)]
    sitl_cmd = [
        str(ARDUCOPTER_BIN), "-w", "--model", "JSON", "--speedup", "1", "--slave", "0",
        "--defaults", PARAM_DEFAULTS, "--sim-address=127.0.0.1", "-I0",
    ]
    gz_log_path = SITL_TMP_DIR / "gz.log"
    sitl_log_path = SITL_TMP_DIR / "sitl.log"
    gz_log_f = gz_log_path.open("w", encoding="utf-8")
    sitl_log_f = sitl_log_path.open("w", encoding="utf-8")
    gz_proc: subprocess.Popen | None = None
    sitl_proc: subprocess.Popen | None = None
    mav: Any = None
    stop = False
    sigint_count = 0
    show_hud = bool(hud and ORIG_ENV.get("DISPLAY"))

    def _sig(_s, _f):
        nonlocal stop, sigint_count
        sigint_count += 1
        stop = True
        print("\n[INFO] Stop requested — shutting down cleanly...")
        if sigint_count >= 2:
            raise KeyboardInterrupt("Second interrupt received")

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    cutoff_info: dict[str, Any] = {"triggered": False}
    report: dict[str, Any] = {
        "pass": False,
        "demo": f"output2_{dock}_{friction}_dock_and_flight_envelope",
        "dock": dock,
        "friction": friction,
        "ge_mode": ge_mode,
        "gui_mode": gui,
        "world": str(active_world),
        "optimal_params": {
            "LAND_SPEED": 25, "LAND_SPEED_HIGH": 50, "LAND_ALT_LOW": 100,
            "LAND_REPOSITION": 0, "ATC_ANGLE_MAX": 20, "WPNAV_SPEED_DN": 35,
            "DISARM_DELAY": 2, "h_cut_m": CUTOFF_H_ABOVE_FLOOR_M,
        },
        "target_offset_y_m": OFFSET_Y_TARGET_M,
        "cutoff_delta_y_m": None,
        "cutoff_h_m": None,
        "pre_cutoff_pwm_spread": None,
        "post_cutoff_pwm_spread": None,
        "post_cutoff_servos": [],
        "self_centering_shift_m": None,
        "final_settled_gt": {},
        "final_error_vs_dock_center": {},
        "landed_and_disarmed": False,
        "captures": {},
        "error": None,
    }

    def update_hud(phase: str, gt: dict[str, float], state: TelemetryState) -> np.ndarray:
        nonlocal show_hud
        _, frm = cam.latest()
        dash = render_output2_dashboard(
            frm, phase, gt, -state.vd, math.hypot(state.vn, state.ve),
            state.servos, state.armed, cutoff_info,
        )
        if show_hud:
            try:
                cv2.imshow("OUTPUT 2 - Optimal PTFE Dock & Flight Envelope", dash)
                cv2.waitKey(1)
            except Exception as hud_exc:
                print(f"[WARN] HUD disabled after error: {hud_exc}")
                show_hud = False
        return dash

    try:
        cam = CameraReceiver(CAMERA_TOPIC)
        gt_sub = GroundTruthPoseReceiver(POSE_TOPIC)
        ge_sub = GroundEffectReceiver(GE_TOPIC)

        print(f"[INFO] Starting Gazebo Harmonic ({'GUI' if gui else 'headless'}) for OUTPUT 2 demo...")
        gz_proc = subprocess.Popen(gz_cmd, env=env, stdout=gz_log_f, stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(2.0)

        print(f"[INFO] Starting ArduPilot SITL (cwd={SITL_TMP_DIR})...")
        sitl_proc = subprocess.Popen(sitl_cmd, cwd=str(SITL_TMP_DIR), env=env, stdout=sitl_log_f, stderr=subprocess.STDOUT, start_new_session=True)

        mav = connect_mavlink(40.0, gz_proc=gz_proc, sitl_proc=sitl_proc, stop_fn=lambda: stop)
        mav.mav.request_data_stream_send(mav.target_system, mav.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
        for mid, interval_us in (
            (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50000),
            (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50000),
            (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 100000),
            (mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 50000),
            (mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD, 50000),
            (mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 200000),
            (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 200000),
        ):
            mav.mav.command_long_send(
                mav.target_system, mav.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                mid, interval_us, 0, 0, 0, 0, 0,
            )

        state = TelemetryState()
        cam.wait_fresh(0, timeout_s=35.0, gz_proc=gz_proc, stop_fn=lambda: stop)
        print("[INFO] 2K camera active. Waiting for EKF3 GPS...")

        deadline = time.time() + 90.0
        rtf_t0_sim = 0.0
        rtf_t0_wall = 0.0
        while time.time() < deadline and not stop:
            if gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo exited ({gz_proc.returncode})")
            drain_mav(mav, state)
            if state.prearm_healthy and state.gps_fix >= 3 and (state.ekf_flags & 0x1F) == 0x1F and state.ekf_using_gps and state.sim_time_s > 5.0:
                rtf_t0_sim = state.sim_time_s
                rtf_t0_wall = time.time()
                print(f"[PHASE 0] Ready at sim_t={state.sim_time_s:.1f}s (ge_mode={ge_mode})")
                break
            time.sleep(0.05)
        else:
            raise TimeoutError("Timed out waiting for EKF3/GPS")

        for k, v in (
            ("LAND_SPEED", 25.0), ("LAND_SPEED_HIGH", 50.0), ("LAND_ALT_LOW", 100.0),
            ("LAND_REPOSITION", 0.0), ("ATC_ANGLE_MAX", 20.0), ("WPNAV_SPEED_DN", 35.0),
            ("DISARM_DELAY", 10.0),
        ):
            send_param(mav, k, v)
            time.sleep(0.04)

        # PHASE 1: Takeoff from H-pad (0, 0) to 2.0 m
        set_mode(mav, state, "GUIDED")
        arm_vehicle(mav, state)
        time.sleep(0.4)
        mav.mav.command_long_send(
            mav.target_system, mav.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, 2.0,
        )
        print("[PHASE 1] Taking off from H-pad (0, 0) to 2.0 m...")
        t_dead = time.time() + 45.0
        while time.time() < t_dead and not stop:
            drain_mav(mav, state)
            update_hud("1_TAKEOFF_HPAD_2.0M", gt_sub.get(), state)
            if state.rel_alt_m >= 1.85:
                break
            time.sleep(0.05)
        else:
            raise TimeoutError(f"Takeoff failed (alt={state.rel_alt_m:.2f} m)")

        # PHASE 2: Fly to oblique dock with +40 mm lateral offset in rotated dock frame
        off_e = -math.sin(DOCK_YAW_ENU_RAD) * OFFSET_Y_TARGET_M
        off_n = math.cos(DOCK_YAW_ENU_RAD) * OFFSET_Y_TARGET_M
        target_e = float(DOCK_WORLD_XYZ[0]) + off_e
        target_n = float(DOCK_WORLD_XYZ[1]) + off_n
        print(f"[PHASE 2] Positioning at oblique dock offset x={target_e:.3f}m, y={target_n:+.3f}m (dock dy=+40mm, yaw=60deg NED), z=1.20m...")
        t_dead = time.time() + 40.0
        settled_since: float | None = None
        last_cmd = 0.0
        last_hud = 0.0
        while time.time() < t_dead and not stop:
            drain_mav(mav, state)
            gt = gt_sub.get()
            if time.time() - last_cmd >= 0.08:
                send_pos_ned(mav, target_n, target_e, -1.20, DOCK_YAW_NED_RAD)
                last_cmd = time.time()
            if time.time() - last_hud >= 0.08:
                update_hud("2_POSITION_OFFSET_40MM", gt, state)
                last_hud = time.time()
            xy_err = math.hypot(gt["x"] - target_e, gt["y"] - target_n)
            if xy_err < 0.015 and abs(gt["z"] - 1.20) < 0.12:
                if settled_since is None:
                    settled_since = time.time()
                elif time.time() - settled_since > 1.0:
                    print(f"[PHASE 2] Stabilized at GT=({gt['x']:.3f}, {gt['y']:+.4f}, {gt['z']:.3f})m yaw={gt['yaw']:+.1f}deg")
                    break
            else:
                settled_since = None
            time.sleep(0.02)

        # PHASE 3: Vertical descent at optimal v_z = -0.25 m/s holding dy_dock = +40 mm
        send_param(mav, "DISARM_DELAY", 2.0)
        print(f"[PHASE 3] Descending at v_z = -0.25 m/s on {dock}/{friction} holding dock dy = +40 mm...")
        t_dead = time.time() + 35.0
        cap1_done = False
        last_cmd = 0.0
        last_hud = 0.0
        last_log = 0.0
        ge_samples: list[dict[str, Any]] = []
        last_ge_sample = 0.0

        def _append_ge_sample(phase_label: str) -> None:
            gt_s = gt_sub.get()
            dx_s, dy_s, dyaw_s = world_to_dock_frame(gt_s)
            ge_s = ge_sub.get()
            valid_sv = [v for v in state.servos if v > 0]
            pwm_mean = sum(valid_sv) / len(valid_sv) if valid_sv else 0.0
            pwm_spread = (max(valid_sv) - min(valid_sv)) if valid_sv else 0
            rec = {
                "t_sim": round(state.sim_time_s, 3),
                "phase": phase_label,
                "h_gt_m": round(gt_s["z"] - MAIN_FLOOR_Z, 4),
                "dx_dock_m": round(dx_s, 4),
                "dy_dock_m": round(dy_s, 4),
                "dyaw_dock_deg": round(dyaw_s, 2),
                "vz_m_s": round(-state.vd, 4),
                "roll_deg": round(gt_s["roll"], 3),
                "pitch_deg": round(gt_s["pitch"], 3),
                "pwm_mean": round(pwm_mean, 1),
                "pwm_spread": int(pwm_spread),
                "throttle_pct": round(state.throttle_pct, 1),
            }
            rec.update({k: round(v, 5) for k, v in ge_s.items()})
            ge_samples.append(rec)

        while time.time() < t_dead and not stop:
            drain_mav(mav, state)
            gt = gt_sub.get()
            dx_d, dy_d, _ = world_to_dock_frame(gt)
            h_floor = gt["z"] - MAIN_FLOOR_Z
            if h_floor <= 0.80 and time.time() - last_ge_sample >= 0.05:
                _append_ge_sample("descent")
                last_ge_sample = time.time()

            if time.time() - last_cmd >= 0.05:
                last_cmd = time.time()
                ve = max(-0.25, min(0.25, 1.4 * (target_e - gt["x"])))
                vn = max(-0.25, min(0.25, 1.4 * (target_n - gt["y"])))
                send_vel_ned(mav, vn, ve, 0.25, DOCK_YAW_NED_RAD)

            if time.time() - last_hud >= 0.06:
                dash = update_hud("3_OPTIMAL_DESCENT_VZ_-0.25", gt, state)
                last_hud = time.time()
                if not cap1_done and 0.26 <= h_floor <= 0.34:
                    out_p = CAPTURES_DIR / "output2_stage1_offset_descent.png"
                    cv2.imwrite(str(out_p), dash)
                    report["captures"]["offset_descent"] = str(out_p)
                    cap1_done = True
                    print(f"  [CAPTURE] output2_stage1_offset_descent.png | h={h_floor:.3f}m dy_dock={dy_d*1000:+.1f}mm")

            if time.time() - last_log > 0.6:
                print(f"  [DESC] z={gt['z']:.3f}m (h={h_floor*1000:.0f}mm) dy_dock={dy_d*1000:+.1f}mm vz={-state.vd:+.2f}m/s pwm={state.servos}")
                last_log = time.time()

            if h_floor <= CUTOFF_H_ABOVE_FLOOR_M:
                pre_spread = (max(state.servos) - min(state.servos)) if state.servos and min(state.servos) > 0 else 0
                cutoff_info.update({
                    "triggered": True,
                    "cutoff_h_m": h_floor,
                    "cutoff_delta_y_m": dy_d,
                    "pre_pwm_spread": pre_spread,
                })
                print(f"[PHASE 4] CUTOFF! h_floor={h_floor*1000:.1f}mm dy_dock={dy_d*1000:+.1f}mm pre_spread={pre_spread}us -> FORCE DISARM ({FORCE_DISARM_MAGIC})")
                break
            time.sleep(0.01)

        if not cutoff_info.get("triggered"):
            raise TimeoutError("Did not reach cutoff altitude h_cut <= 0.042 m")

        # PHASE 4: Force disarm cutoff
        t_dis = time.time() + 3.0
        while time.time() < t_dis and not stop:
            send_disarm(mav, force=True)
            drain_mav(mav, state)
            if not state.armed:
                break
            time.sleep(0.05)

        # PHASE 5: Passive self-centering settle on 42 deg PTFE wing (2.5 s)
        print("[PHASE 5] Settling 2.5 s on 42 deg PTFE wing (passive self-centering)...")
        t_settle = time.time() + 2.5
        last_ge_settle = 0.0
        while time.time() < t_settle and not stop:
            drain_mav(mav, state)
            if time.time() - last_ge_settle >= 0.05:
                _append_ge_sample("settle")
                last_ge_settle = time.time()
            if time.time() - last_hud >= 0.08:
                update_hud("5_PASSIVE_SELF_CENTERED", gt_sub.get(), state)
                last_hud = time.time()
            time.sleep(0.02)

        wall_elapsed = max(0.1, time.time() - rtf_t0_wall)
        sim_elapsed = max(0.0, state.sim_time_s - rtf_t0_sim)
        rtf = sim_elapsed / wall_elapsed
        report["ground_effect_metrics"] = compute_ge_metrics(ge_samples, ge_mode, rtf)
        report["ge_descent_samples"] = ge_samples

        gt_f = gt_sub.get()
        dash_final = update_hud("5_PASSIVE_SELF_CENTERED", gt_f, state)
        out_p2 = CAPTURES_DIR / "output2_stage2_settled_dock.png"
        cv2.imwrite(str(out_p2), dash_final)
        report["captures"]["settled_dock"] = str(out_p2)

        post_spread = (max(state.servos) - min(state.servos)) if state.servos else 0
        err_x, err_y, err_yaw_deg = world_to_dock_frame(gt_f)
        err_z = gt_f["z"] - MAIN_FLOOR_Z
        shift_m = cutoff_info["cutoff_delta_y_m"] - err_y

        report["cutoff_delta_y_m"] = round(cutoff_info["cutoff_delta_y_m"], 4)
        report["cutoff_h_m"] = round(cutoff_info["cutoff_h_m"], 4)
        report["pre_cutoff_pwm_spread"] = int(cutoff_info["pre_pwm_spread"])
        report["post_cutoff_pwm_spread"] = int(post_spread)
        report["post_cutoff_servos"] = list(state.servos)
        report["self_centering_shift_m"] = round(shift_m, 4)
        report["landed_and_disarmed"] = bool(not state.armed)
        report["final_settled_gt"] = {k: round(v, 4) for k, v in gt_f.items()}
        report["final_error_vs_dock_center"] = {
            "err_x_m": round(err_x, 4),
            "err_y_m": round(err_y, 4),
            "err_yaw_deg": round(err_yaw_deg, 3),
            "err_z_above_main_floor_m": round(err_z, 4),
        }

        passed = (
            0.030 <= cutoff_info["cutoff_delta_y_m"] <= 0.055
            and cutoff_info["cutoff_h_m"] <= 0.055
            and (post_spread == 0 or max(state.servos) <= 1100)
            and abs(err_y) <= 0.008
            and abs(err_x) <= 0.040
            and abs(err_z) <= 0.005
            and abs(gt_f["roll"]) <= 1.5
            and abs(gt_f["pitch"]) <= 1.5
            and not state.armed
        )
        report["pass"] = bool(passed)

        print("\n=== OUTPUT 2 (Optimal PTFE Dock & Flight Envelope) DEMO SUMMARY ===")
        print(json.dumps({k: v for k, v in report.items() if k != "ge_descent_samples"}, indent=2))

        if gui and not stop:
            print("\n[INFO] OUTPUT 2 demo complete! Close Gazebo window or press Ctrl+C to exit.")
            while gz_proc.poll() is None and not stop:
                time.sleep(0.2)
        return 0 if report["pass"] else 1

    except (Exception, KeyboardInterrupt) as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
        print(f"[FAIL] {report['error']}")
        if gz_proc is not None and gz_proc.poll() is not None:
            print_log_tail(gz_log_path, 25)
        return 1

    finally:
        if show_hud:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        out_report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"[INFO] Saved report: {out_report_path}")
        if mav is not None:
            try:
                mav.close()
            except Exception:
                pass
        terminate_proc_group(sitl_proc, "arducopter")
        terminate_proc_group(gz_proc, "gz sim")
        gz_log_f.close()
        sitl_log_f.close()


def main() -> int:
    parser = argparse.ArgumentParser(description="OUTPUT 2 Live Demo: Dock Funnel, Flight Envelope & Cutoff.")
    parser.add_argument("--gui", action="store_true", help="Launch Gazebo Harmonic GUI.")
    parser.add_argument("--hud", action="store_true", help="Open live OpenCV Dashboard HUD.")
    parser.add_argument("--headless", action="store_true", help="Run headless without GUI/HUD.")
    parser.add_argument("--dock", choices=("optimal", "baseline"), default="optimal", help="Dock geometry to test.")
    parser.add_argument("--friction", choices=("pla", "ptfe"), default=None, help="Wing friction override (baseline is always pla).")
    parser.add_argument("--ge-mode", choices=("default", "off", "nominal", "strong"), default="default", help="Ground effect preset override (XB_GROUND_EFFECT).")
    parser.add_argument("--report-out", type=Path, default=None, help="Optional custom JSON report output path.")
    args = parser.parse_args()
    gui = False if args.headless else args.gui
    hud = False if args.headless else args.hud
    return run_demo(gui=gui, hud=hud, dock=args.dock, friction=args.friction, ge_mode=args.ge_mode, report_out=args.report_out)


if __name__ == "__main__":
    raise SystemExit(main())

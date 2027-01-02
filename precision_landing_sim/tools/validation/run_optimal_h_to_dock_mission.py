#!/usr/bin/env python3
"""Closed-loop Autonomous Precision Landing Mission: H-Pad -> Unified Optimal Dock.

Combines BOTH optimization outputs live in Gazebo Harmonic 8.15.0 + ArduPilot SITL:
  - Output 1 (Vision & ArUco 2K):
      7-tag 3-tier DICT_ARUCO_MIP_36h12 (IDs 0..6, 80% black ratio),
      CORNER_REFINE_SUBPIX (minMarkerPerimeterRate=0.006),
      3D non-coplanar multi-tag SOLVEPNP_SQPNP (with single-tag IPPE_SQUARE fallback).
      Uses ONLY live /xb_drone/camera/image frames for closed-loop visual guidance.
  - Output 2 (Dock & Flight Setpoints):
      landing_dock_optimal (86.0 mm slot, 42 deg PTFE wings mu=0.22, floor mu=0.45,
      7 mm gimbal relief, 150x150 mm lowered corner decks), ArduPilot params
      (LAND_SPEED=25, LAND_SPEED_HIGH=50, LAND_ALT_LOW=100, LAND_REPOSITION=0,
      ATC_ANGLE_MAX=20, WPNAV_SPEED_DN=35, DISARM_DELAY=2), terminal speeds
      v_z=-0.25 m/s, v_xy<=0.25 m/s, active motor cutoff at h_cut=0.04 m
      (MAVLink force-disarm magic 21196).

Note: /world/precision_landing/dynamic_pose/info is subscribed strictly for
ground-truth logging and post-run evaluation, never for control.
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
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

# Snapshot clean shell environment BEFORE importing cv2, because OpenCV wheels
# inject QT_QPA_PLATFORM_PLUGIN_PATH / QT_QPA_FONTDIR pointing at cv2/qt/plugins,
# which crashes Gazebo Harmonic's system Qt5 (SIGABRT on xcb).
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
SITL_TMP_DIR = Path("/tmp/xb_optimal_mission")
OUT_DIR = SIM_ROOT / "tests/mission"
CAPTURES_DIR = OUT_DIR / "captures"
REPORT_JSON = OUT_DIR / "optimal_mission_report.json"

CAMERA_TOPIC = "/xb_drone/camera/image"
POSE_TOPIC = "/world/precision_landing/dynamic_pose/info"
GE_TOPIC = "/xb_drone/ground_effect/state"
WORLD_NAME = "precision_landing"

# Ground-truth oblique dock world pose (FLU/ENU, m; yaw = +30 deg CCW -> NED yaw = +60 deg)
DOCK_WORLD_XYZ = np.array([3.20, 1.40, 0.0], dtype=np.float64)
DOCK_YAW_ENU_RAD = math.radians(30.0)
DOCK_YAW_NED_RAD = math.pi / 2.0 - DOCK_YAW_ENU_RAD
MAIN_FLOOR_Z = 0.012
FORCE_DISARM_MAGIC = 21196
MAV_SYS_STATUS_PREARM_CHECK = 0x10000000

# Exact CAM_2K parameters from models/xb_drone/model.sdf (HFOV = 80 deg, 2560x1440)
IMG_W = 2560
IMG_H = 1440
HFOV_RAD = 1.3962634
FX = (IMG_W / 2.0) / math.tan(HFOV_RAD / 2.0)  # 1525.442 px
FY = FX
CX = IMG_W / 2.0
CY = IMG_H / 2.0
K_MAT = np.array([[FX, 0.0, CX], [0.0, FY, CY], [0.0, 0.0, 1.0]], dtype=np.float64)
DIST_COEFFS = np.zeros((5, 1), dtype=np.float64)

# CAM_2K extrinsics in xb_drone base_link (FLU, m)
P_CAM_IN_BODY = np.array([0.12261, 0.00090, 0.01128], dtype=np.float64)
# Rotation mapping base_link FLU -> OpenCV optical frame (+x_c right = -Y_flu, +y_c down = -X_flu, +z_c optical = -Z_flu)
R_BODY_TO_CAM = np.array(
    [
        [0.0, -1.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
    ],
    dtype=np.float64,
)

# Output 1: Unified 7-tag 3-tier DICT_ARUCO_MIP_36h12 layout on landing_dock_optimal (dock_base FLU, m)
# Keys: tag_id -> (name, tier, (cx, cy, cz), black_marker_side_m)
TAG_SPECS: dict[int, tuple[str, str, tuple[float, float, float], float]] = {
    0: ("SLOT_MICRO", "tier3_micro", (0.12261, 0.00000, 0.00520), 0.012),
    1: ("FL", "tier1_corner", (0.13500, 0.25700, 0.08056), 0.120),
    2: ("FR", "tier1_corner", (0.13500, -0.25700, 0.08056), 0.120),
    3: ("RL", "tier1_corner", (-0.13500, 0.25700, 0.08056), 0.120),
    4: ("RR", "tier1_corner", (-0.13500, -0.25700, 0.08056), 0.120),
    5: ("SLOT_MED_FWD", "tier2_slot_med", (0.16800, 0.00000, 0.00520), 0.042),
    6: ("SLOT_MED_AFT", "tier2_slot_med", (0.09800, 0.00000, 0.00520), 0.024),
}


def make_gz_env() -> dict[str, str]:
    """Return a clean environment for Gazebo Harmonic & ArduPilot SITL without cv2 Qt pollution."""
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
        txt = log_path.read_text(errors="ignore").splitlines()
        print("\n".join(txt[-lines:]))


def tag_corners_dock(tag_id: int) -> np.ndarray:
    """Return 4x3 float64 corner coords (TL, TR, BR, BL) in dock_base FLU (m)."""
    _, _, (cx, cy, cz), s = TAG_SPECS[tag_id]
    h = s / 2.0
    # Image top -> +X_dock, image left -> +Y_dock
    return np.array(
        [
            [cx + h, cy + h, cz],
            [cx + h, cy - h, cz],
            [cx - h, cy - h, cz],
            [cx - h, cy + h, cz],
        ],
        dtype=np.float64,
    )


def quat_to_rpy_deg(qw: float, qx: float, qy: float, qz: float) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def world_to_dock_err(gt: dict[str, float]) -> tuple[float, float, float]:
    """Return (dx_dock_m, dy_dock_m, dyaw_dock_deg) in dock_base FLU frame."""
    dx_w = gt["x"] - DOCK_WORLD_XYZ[0]
    dy_w = gt["y"] - DOCK_WORLD_XYZ[1]
    c = math.cos(DOCK_YAW_ENU_RAD)
    s = math.sin(DOCK_YAW_ENU_RAD)
    dx_d = c * dx_w + s * dy_w
    dy_d = -s * dx_w + c * dy_w
    dyaw = (gt["yaw"] - math.degrees(DOCK_YAW_ENU_RAD) + 180.0) % 360.0 - 180.0
    return dx_d, dy_d, dyaw


def wrap_rad(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class VisionEstimate:
    frame_idx: int
    timestamp: float
    detected_ids: list[int]
    false_ids: list[int]
    method: str
    err_e_m: float          # Target velocity direction: dock_center - drone (ENU East / +X)
    err_n_m: float          # Target velocity direction: dock_center - drone (ENU North / +Y)
    h_above_floor_m: float  # Drone base_link Z above main floor (Z=0.012 m)
    psi_rel_rad: float      # Drone yaw relative to dock in FLU (CCW+)
    target_yaw_ned_rad: float
    reproj_err_px: float
    annotated_bgr: np.ndarray | None = None


class ArucoPoseEstimator:
    """Output 1: 7-tag 3-tier DICT_ARUCO_MIP_36h12 + SQPNP / IPPE_SQUARE pose estimator."""

    def __init__(self) -> None:
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_MIP_36h12)
        self.params = cv2.aruco.DetectorParameters()
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.params.minMarkerPerimeterRate = 0.006
        self.params.cornerRefinementWinSize = 5
        self.params.cornerRefinementMaxIterations = 30
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.params)

    def estimate(self, rgb: np.ndarray, frame_idx: int, draw: bool = False, drone_yaw_ned_rad: float = math.pi / 2.0) -> VisionEstimate | None:
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None or len(ids) == 0:
            return None

        raw_ids = [int(i) for i in ids.ravel()]
        valid_pairs = [(c.reshape(4, 2).astype(np.float64), tid) for c, tid in zip(corners, raw_ids) if tid in TAG_SPECS]
        false_ids = [tid for tid in raw_ids if tid not in TAG_SPECS]
        if not valid_pairs:
            return VisionEstimate(
                frame_idx=frame_idx,
                timestamp=time.time(),
                detected_ids=[],
                false_ids=false_ids,
                method="none",
                err_e_m=0.0,
                err_n_m=0.0,
                h_above_floor_m=99.0,
                psi_rel_rad=0.0,
                target_yaw_ned_rad=drone_yaw_ned_rad,
                reproj_err_px=999.0,
                annotated_bgr=None,
            )

        # Collect all detected corners for multi-tag non-coplanar SOLVEPNP_SQPNP
        obj_list = []
        img_list = []
        det_ids = []
        for img_c, tid in valid_pairs:
            obj_list.append(tag_corners_dock(tid))
            img_list.append(img_c)
            det_ids.append(tid)

        obj_pts = np.vstack(obj_list).astype(np.float64)
        img_pts = np.vstack(img_list).astype(np.float64)

        rvec = None
        tvec = None
        method = ""
        # SOLVEPNP_SQPNP works accurately for both multi-tag (2..7) and single-tag (1) planar/non-coplanar views
        ok, r_cand, t_cand = cv2.solvePnP(
            obj_pts, img_pts, K_MAT, DIST_COEFFS, flags=cv2.SOLVEPNP_SQPNP
        )
        if ok and t_cand[2, 0] > 0.0:
            rvec, tvec = r_cand, t_cand
            method = "SQPNP" if len(valid_pairs) >= 2 else f"SQPNP(id={det_ids[0]})"

        if rvec is None:
            # Emergency fallback: iterative PnP on the largest marker
            best_c, best_id = max(valid_pairs, key=lambda p: cv2.arcLength(p[0].astype(np.float32), True))
            ok, r_cand, t_cand = cv2.solvePnP(
                tag_corners_dock(best_id), best_c, K_MAT, DIST_COEFFS, flags=cv2.SOLVEPNP_ITERATIVE
            )
            if not ok or t_cand[2, 0] <= 0.0:
                return None
            rvec, tvec = r_cand, t_cand
            method = f"ITERATIVE(id={best_id})"

        R_cd, _ = cv2.Rodrigues(rvec)
        # Reprojection error across all valid corners
        proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K_MAT, DIST_COEFFS)
        reproj_err = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img_pts, axis=1)))

        # Exact roll/pitch-invariant pose in dock_base FLU, rotated into World ENU using pure-vision yaw
        R_dock_to_body = R_BODY_TO_CAM.T @ R_cd
        R_body_to_dock = R_dock_to_body.T
        p_dock_in_body = P_CAM_IN_BODY + (R_BODY_TO_CAM.T @ tvec.reshape(3))
        p_body_in_dock = -(R_body_to_dock @ p_dock_in_body)

        psi_rel = math.atan2(R_body_to_dock[1, 0], R_body_to_dock[0, 0])
        yaw_dock_enu = wrap_rad((math.pi / 2.0 - drone_yaw_ned_rad) - psi_rel)
        target_yaw_ned = wrap_rad(drone_yaw_ned_rad + psi_rel)

        ex_d = float(-p_body_in_dock[0])
        ey_d = float(-p_body_in_dock[1])
        cd, sd = math.cos(yaw_dock_enu), math.sin(yaw_dock_enu)
        err_e_m = cd * ex_d - sd * ey_d
        err_n_m = sd * ex_d + cd * ey_d
        h_above_floor_m = float(p_body_in_dock[2] - MAIN_FLOOR_Z)

        # Reject gross PnP flips
        if not (-1.0 <= h_above_floor_m <= 10.0) or abs(err_e_m) > 5.0 or abs(err_n_m) > 5.0:
            return None

        annotated = None
        if draw:
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            draw_corners = [c.reshape(1, 4, 2).astype(np.float32) for c, _ in valid_pairs]
            cv2.aruco.drawDetectedMarkers(bgr, draw_corners, np.array(det_ids, dtype=np.int32).reshape(-1, 1))
            # Draw dock center crosshair projected onto Z=0.012
            center_3d = np.array([[0.0, 0.0, MAIN_FLOOR_Z]], dtype=np.float64)
            c_img, _ = cv2.projectPoints(center_3d, rvec, tvec, K_MAT, DIST_COEFFS)
            cu, cv_p = int(round(c_img[0, 0, 0])), int(round(c_img[0, 0, 1]))
            if 0 <= cu < IMG_W and 0 <= cv_p < IMG_H:
                cv2.drawMarker(bgr, (cu, cv_p), (0, 255, 255), cv2.MARKER_CROSS, 70, 5)
            # Draw image center (CAM_2K axis)
            cv2.drawMarker(bgr, (IMG_W // 2, IMG_H // 2), (255, 160, 0), cv2.MARKER_TILTED_CROSS, 40, 3)
            # Resize HUD to 1280x720 for compact PNG & fast GUI display
            annotated = cv2.resize(bgr, (1280, 720), interpolation=cv2.INTER_AREA)

        return VisionEstimate(
            frame_idx=frame_idx,
            timestamp=time.time(),
            detected_ids=sorted(set(det_ids)),
            false_ids=false_ids,
            method=method,
            err_e_m=err_e_m,
            err_n_m=err_n_m,
            h_above_floor_m=h_above_floor_m,
            psi_rel_rad=psi_rel,
            target_yaw_ned_rad=target_yaw_ned,
            reproj_err_px=reproj_err,
            annotated_bgr=annotated,
        )


def overlay_hud(bgr_1280: np.ndarray, phase: str, est: VisionEstimate | None, gt: dict[str, float]) -> np.ndarray:
    img = bgr_1280.copy()
    cv2.rectangle(img, (12, 12), (760, 148), (15, 20, 28), -1)
    cv2.rectangle(img, (12, 12), (760, 148), (0, 210, 255), 2)
    lines = [f"PHASE: {phase}"]
    if est is not None:
        lines.append(f"ArUco MIP_36h12 [{est.method}] IDs={est.detected_ids} FP={len(est.false_ids)} reproj={est.reproj_err_px:.2f}px")
        lines.append(f"PnP err(E,N)=({est.err_e_m:+.3f}, {est.err_n_m:+.3f})m  h_floor={est.h_above_floor_m:.3f}m")
    else:
        lines.append("ArUco MIP_36h12: searching...")
    lines.append(
        f"GT drone=({gt['x']:+.3f}, {gt['y']:+.3f}, {gt['z']:+.3f})m  "
        f"r/p/y=({gt['roll']:+.1f}, {gt['pitch']:+.1f}, {gt['yaw']:+.1f})deg"
    )
    for i, txt in enumerate(lines):
        cv2.putText(img, txt, (24, 42 + i * 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (235, 245, 255), 2, cv2.LINE_AA)
    return img


class CameraReceiver:
    def __init__(self, topic: str) -> None:
        self._lock = threading.Lock()
        self._frame: np.ndarray | None = None
        self._count: int = 0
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
        timeout_s: float = 20.0,
        gz_proc: subprocess.Popen | None = None,
        stop_fn: Callable[[], bool] | None = None,
    ) -> tuple[int, np.ndarray]:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if stop_fn is not None and stop_fn():
                raise InterruptedError("Interrupted while waiting for camera frame")
            if gz_proc is not None and gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo exited early with code {gz_proc.returncode}")
            cnt, frm = self.latest()
            if frm is not None and cnt > after_count:
                return cnt, frm
            time.sleep(0.02)
        raise TimeoutError(f"Timed out waiting for camera frame > {after_count}")


class GroundTruthPoseReceiver:
    """Logging/evaluation ONLY — never fed into the control loop."""

    def __init__(self, topic: str) -> None:
        self._lock = threading.Lock()
        self._pose = {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "seq": 0}
        self._node = gzt.Node()
        if not self._node.subscribe(Pose_V, topic, self._on_pose):
            raise RuntimeError(f"Failed to subscribe to {topic}")

    def _on_pose(self, msg: Pose_V) -> None:
        for p in msg.pose:
            if p.name == "xb_drone":
                r, pi, y = quat_to_rpy_deg(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                with self._lock:
                    self._pose = {
                        "x": float(p.position.x),
                        "y": float(p.position.y),
                        "z": float(p.position.z),
                        "roll": float(r),
                        "pitch": float(pi),
                        "yaw": float(y),
                        "seq": self._pose["seq"] + 1,
                    }
                break

    def get(self) -> dict[str, float]:
        with self._lock:
            return dict(self._pose)


class GroundEffectReceiver:
    """Subscribes to 50 Hz telemetry from libRotorGroundEffectPlugin.so (logging only)."""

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
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.yaw_rad = 0.0
        self.sim_time_s = 0.0
        self.servos = [0, 0, 0, 0]
        self.ekf_using_gps = False

    def ingest(self, msg: Any) -> None:
        mt = msg.get_type()
        if mt == "HEARTBEAT":
            if msg.type != mavutil.mavlink.MAV_TYPE_GCS:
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
            self.pos_n = float(msg.x)
            self.pos_e = float(msg.y)
            self.pos_d = float(msg.z)
            self.vn = float(msg.vx)
            self.ve = float(msg.vy)
            self.vd = float(msg.vz)
        elif mt == "VFR_HUD":
            self.throttle_pct = float(msg.throttle)
        elif mt == "ATTITUDE":
            self.roll_deg = math.degrees(float(msg.roll))
            self.pitch_deg = math.degrees(float(msg.pitch))
            self.yaw_rad = float(msg.yaw)
            self.sim_time_s = max(self.sim_time_s, float(msg.time_boot_ms) / 1000.0)
        elif mt == "SERVO_OUTPUT_RAW":
            self.servos = [int(msg.servo1_raw), int(msg.servo2_raw), int(msg.servo3_raw), int(msg.servo4_raw)]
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
        mav.target_system,
        mav.target_component,
        name.encode("ascii"),
        float(value),
        mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
    )


def send_pos_ned(mav: Any, n_m: float, e_m: float, d_m: float, yaw_rad: float = math.pi / 2.0) -> None:
    # Position + yaw (ignore vel, acc, yaw_rate)
    mask = 0b0000101111111000
    mav.mav.set_position_target_local_ned_send(
        0, mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
        float(n_m), float(e_m), float(d_m),
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        float(yaw_rad), 0.0,
    )


def send_vel_ned(mav: Any, vn: float, ve: float, vd: float, yaw_rad: float = math.pi / 2.0) -> None:
    # Velocity + yaw (ignore pos, acc, yaw_rate)
    mask = 0b0000101111000111
    mav.mav.set_position_target_local_ned_send(
        0, mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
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
    raise TimeoutError(f"Timed out waiting for mode {mode_name} (current={state.mode})")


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
    raise TimeoutError(f"Failed to arm (mode={state.mode}, prearm={state.prearm_healthy})")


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


def save_capture(img_bgr: np.ndarray, path: Path) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), img_bgr)
    return str(path)


def capture_external_camera(
    cam_name: str,
    pose_xyzrpy: tuple[float, float, float, float, float, float],
    out_path: Path,
    width: int = 1280,
    height: int = 720,
    hfov: float = 1.05,
    timeout_s: float = 15.0,
) -> bool:
    """Spawn a temporary static Gazebo camera, grab 1 frame, save PNG, and remove it."""
    topic = f"/tmp_cam/{cam_name}"
    x, y, z, rr, pp, yy = pose_xyzrpy
    sdf = (
        f'<sdf version="1.9"><model name="{cam_name}"><static>true</static>'
        f'<pose>{x} {y} {z} {rr} {pp} {yy}</pose>'
        f'<link name="link"><sensor name="cam" type="camera">'
        f'<always_on>true</always_on><update_rate>10</update_rate><topic>{topic}</topic>'
        f'<camera><horizontal_fov>{hfov}</horizontal_fov>'
        f'<image><width>{width}</width><height>{height}</height><format>R8G8B8</format></image>'
        f'<clip><near>0.05</near><far>100</far></clip>'
        f'</camera></sensor></link></model></sdf>'
    )
    try:
        rx = CameraReceiver(topic)
        subprocess.run(
            [
                "gz", "service", "-s", f"/world/{WORLD_NAME}/create",
                "--reqtype", "gz.msgs.EntityFactory",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000",
                "--req", f'sdf: "{sdf.replace(chr(34), chr(92) + chr(34))}"',
            ],
            check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        _, frm = rx.wait_fresh(0, timeout_s=timeout_s)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out_path), cv2.cvtColor(frm, cv2.COLOR_RGB2BGR))
        subprocess.run(
            [
                "gz", "service", "-s", f"/world/{WORLD_NAME}/remove",
                "--reqtype", "gz.msgs.Entity",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000",
                "--req", f'name: "{cam_name}" type: MODEL',
            ],
            check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        return True
    except Exception as exc:
        print(f"[WARN] External capture {cam_name} failed: {exc}")
        return False


def run_mission(
    gui: bool = False,
    hud: bool = False,
    capture_overview: bool = False,
    ge_mode: str = "default",
    report_out: Path | None = None,
    h_cut_m: float = 0.045,
    vz_term_mps: float = 0.25,
) -> int:
    CAPTURES_DIR.mkdir(parents=True, exist_ok=True)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out_report_path = report_out if report_out is not None else REPORT_JSON
    out_report_path.parent.mkdir(parents=True, exist_ok=True)

    if SITL_TMP_DIR.exists():
        shutil.rmtree(SITL_TMP_DIR, ignore_errors=True)
    SITL_TMP_DIR.mkdir(parents=True, exist_ok=True)

    env = make_gz_env()
    if ge_mode != "default":
        env["XB_GROUND_EFFECT"] = ge_mode

    gz_cmd = ["gz", "sim", "-r", str(WORLD_SDF)] if gui else ["gz", "sim", "-s", "-r", "--headless-rendering", str(WORLD_SDF)]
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

    report: dict[str, Any] = {
        "mission_pass": False,
        "gui_mode": gui,
        "ge_mode": ge_mode,
        "world": str(WORLD_SDF),
        "optimal_params": {
            "LAND_SPEED": 25,
            "LAND_SPEED_HIGH": 50,
            "LAND_ALT_LOW": 100,
            "LAND_REPOSITION": 0,
            "ATC_ANGLE_MAX": 20,
            "WPNAV_SPEED_DN": 35,
            "DISARM_DELAY": 2,
            "h_cut_m": round(h_cut_m, 4),
            "terminal_v_xy_max_mps": 0.25,
            "terminal_v_z_mps": round(vz_term_mps, 3),
        },
        "hover_alt_m": 0.0,
        "transit_approach_gt_xyz": [],
        "tiers_seen": [],
        "tag_id_counts": {},
        "total_aruco_frames": 0,
        "false_positive_count": 0,
        "cutoff_trigger": {},
        "landed_and_disarmed": False,
        "final_settled_gt": {},
        "final_error_vs_dock_center": {},
        "captures": {},
        "error": None,
    }

    tier_seen: set[str] = set()
    id_counts: dict[int, int] = {}
    fp_total = 0
    aruco_frames = 0

    def record_est(est: VisionEstimate) -> None:
        nonlocal fp_total, aruco_frames
        aruco_frames += 1
        fp_total += len(est.false_ids)
        for tid in est.detected_ids:
            id_counts[tid] = id_counts.get(tid, 0) + 1
            tier_seen.add(TAG_SPECS[tid][1])

    try:
        cam = CameraReceiver(CAMERA_TOPIC)
        gt_sub = GroundTruthPoseReceiver(POSE_TOPIC)
        ge_sub = GroundEffectReceiver(GE_TOPIC)
        est_engine = ArucoPoseEstimator()

        print(f"[INFO] Starting Gazebo Harmonic ({'GUI' if gui else 'headless'})...")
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
        # Wait for first camera frame so renderer is warm
        cam.wait_fresh(0, timeout_s=35.0, gz_proc=gz_proc, stop_fn=lambda: stop)
        print("[INFO] 2K camera stream active.")

        if capture_overview:
            # Frame both H-pad + xb_drone (0,0) and oblique landing_dock_optimal (3.20, 1.40, +30 deg)
            ok_ov = capture_external_camera(
                "tmp_overview_cam",
                (-1.20, -2.50, 2.00, 0.0, 0.440, 0.852),
                SIM_ROOT / "tests/world_overview.png",
                width=1280, height=720, hfov=1.08,
            )
            if ok_ov:
                report["captures"]["world_overview"] = str(SIM_ROOT / "tests/world_overview.png")
                print(f"[CAPTURE] Refreshed {SIM_ROOT / 'tests/world_overview.png'}")

        # PHASE 0: Wait for EKF/GPS/pre-arm healthy & apply Output 2 optimal parameters
        print("[PHASE 0] Waiting for EKF/GPS pre-arm readiness...")
        deadline = time.time() + 90.0
        last_print = 0.0
        rtf_t0_sim = 0.0
        rtf_t0_wall = 0.0
        while time.time() < deadline and not stop:
            if gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo exited ({gz_proc.returncode})")
            if sitl_proc.poll() is not None:
                raise RuntimeError(f"SITL exited ({sitl_proc.returncode})")
            drain_mav(mav, state)
            ekf_ok = (state.ekf_flags & 0x1F) == 0x1F
            if state.prearm_healthy and state.gps_fix >= 3 and ekf_ok and state.ekf_using_gps and state.sim_time_s > 5.0:
                rtf_t0_sim = state.sim_time_s
                rtf_t0_wall = time.time()
                print(f"[PHASE 0] Ready at sim_t={state.sim_time_s:.1f}s (gps={state.gps_fix}, ekf=0x{state.ekf_flags:02x}, ekf_gps=OK, ge_mode={ge_mode})")
                break
            if time.time() - last_print > 5.0:
                print(
                    f"  [WAIT] sim_t={state.sim_time_s:.1f}s gps={state.gps_fix} "
                    f"ekf=0x{state.ekf_flags:02x} prearm={state.prearm_healthy} ekf_gps={state.ekf_using_gps}"
                )
                last_print = time.time()
            time.sleep(0.05)
        else:
            raise TimeoutError("Timed out waiting for EKF/prearm ready")

        # Send Output 2 optimal ArduPilot parameters (keep DISARM_DELAY=10 during takeoff, set to 2 for landing)
        for k, v in (
            ("LAND_SPEED", 25.0),
            ("LAND_SPEED_HIGH", 50.0),
            ("LAND_ALT_LOW", 100.0),
            ("LAND_REPOSITION", 0.0),
            ("ATC_ANGLE_MAX", 20.0),
            ("WPNAV_SPEED_DN", 35.0),
            ("DISARM_DELAY", 10.0),
        ):
            send_param(mav, k, v)
            time.sleep(0.05)
        print("[PHASE 0] Optimal ArduPilot parameters sent (DISARM_DELAY=10 for takeoff -> 2 on descent).")

        # PHASE 1: Take off from H-pad (0, 0) to 2.50 m
        set_mode(mav, state, "GUIDED")
        arm_vehicle(mav, state)
        time.sleep(0.4)
        drain_mav(mav, state)
        mav.mav.command_long_send(
            mav.target_system, mav.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, 2.5,
        )
        print("[PHASE 1] Taking off from H-pad (0, 0) to 2.50 m...")
        t_dead = time.time() + 45.0
        t_takeoff_start = time.time()
        retried_takeoff = False
        while time.time() < t_dead and not stop:
            drain_mav(mav, state)
            if not state.armed and state.rel_alt_m < 0.2:
                arm_vehicle(mav, state)
                mav.mav.command_long_send(
                    mav.target_system, mav.target_component,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
                    0, 0, 0, 0, 0, 0, 2.5,
                )
            elif not retried_takeoff and time.time() - t_takeoff_start > 3.0 and state.rel_alt_m < 0.25:
                mav.mav.command_long_send(
                    mav.target_system, mav.target_component,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
                    0, 0, 0, 0, 0, 0, 2.5,
                )
                retried_takeoff = True
                print("[PHASE 1] Retried MAV_CMD_NAV_TAKEOFF (alt still < 0.25 m)")
            if state.rel_alt_m >= 2.30:
                break
            time.sleep(0.05)
        else:
            raise TimeoutError(f"Takeoff failed (alt={state.rel_alt_m:.2f} m)")

        # Stabilize 1.5 s at hover
        t_stab = time.time() + 1.5
        while time.time() < t_stab and not stop:
            drain_mav(mav, state)
            time.sleep(0.05)
        report["hover_alt_m"] = round(state.rel_alt_m, 3)
        fc, frm = cam.wait_fresh(cam.latest()[0], timeout_s=10.0)
        gt = gt_sub.get()
        bgr_1 = cv2.resize(cv2.cvtColor(frm, cv2.COLOR_RGB2BGR), (1280, 720), interpolation=cv2.INTER_AREA)
        cap1 = save_capture(overlay_hud(bgr_1, "1_TAKEOFF_HPAD_2.5M", None, gt), CAPTURES_DIR / "mission_01_takeoff_hpad.png")
        report["captures"]["takeoff_hpad"] = cap1
        print(f"[PHASE 1] Hover stabilized at {report['hover_alt_m']:.2f} m (GT z={gt['z']:.2f} m). Saved {cap1}")

        # PHASE 2: Diagonal GPS transit to oblique dock with intentional offset & 30 deg yaw mismatch
        target_e = float(DOCK_WORLD_XYZ[0]) + 0.12
        target_n = float(DOCK_WORLD_XYZ[1]) + 0.15
        target_d = -2.50
        print(f"[PHASE 2] Diagonal GPS transit to N={target_n:+.2f}, E={target_e:+.2f}, D={target_d:+.2f} (yaw=90 deg -> 30 deg misaligned with dock)...")
        t_dead = time.time() + 40.0
        last_cmd = 0.0
        last_log = 0.0
        settled_since = None
        last_fc = -1
        while time.time() < t_dead and not stop:
            drain_mav(mav, state)
            if time.time() - last_cmd >= 0.1:
                send_pos_ned(mav, target_n, target_e, target_d, math.pi / 2.0)
                last_cmd = time.time()
            dist_err = math.hypot(state.pos_n - target_n, state.pos_e - target_e)
            alt_err = abs(-state.pos_d - 2.50)
            if dist_err < 0.20 and alt_err < 0.25:
                if settled_since is None:
                    settled_since = time.time()
                elif time.time() - settled_since > 0.8:
                    fc, frm = cam.latest()
                    if frm is not None and fc != last_fc:
                        last_fc = fc
                        est = est_engine.estimate(frm, fc, draw=True, drone_yaw_ned_rad=state.yaw_rad)
                        if est is not None and len(est.detected_ids) >= 1:
                            record_est(est)
                            gt = gt_sub.get()
                            report["transit_approach_gt_xyz"] = [round(gt["x"], 3), round(gt["y"], 3), round(gt["z"], 3)]
                            cap2 = save_capture(
                                overlay_hud(est.annotated_bgr, "2_ARUCO_ACQUIRE_2.5M", est, gt),
                                CAPTURES_DIR / "mission_02_aruco_acquire_2p5m.png",
                            )
                            report["captures"]["aruco_acquire"] = cap2
                            print(
                                f"[PHASE 2] ArUco LOCKED! ids={est.detected_ids} method={est.method} "
                                f"err(E,N)=({est.err_e_m:+.3f},{est.err_n_m:+.3f})m psi_rel={math.degrees(est.psi_rel_rad):+.1f}deg h={est.h_above_floor_m:.2f}m"
                            )
                            break
            else:
                settled_since = None
            if time.time() - last_log > 1.0:
                gt = gt_sub.get()
                print(
                    f"  [TRANSIT] NED=({state.pos_n:+.2f},{state.pos_e:+.2f},{state.pos_d:+.2f}) "
                    f"GT=({gt['x']:.2f},{gt['y']:.2f},{gt['z']:.2f}) yaw={math.degrees(state.yaw_rad):+.1f}°"
                )
                last_log = time.time()
            time.sleep(0.02)
        else:
            raise TimeoutError("Phase 2 transit/ArUco acquire timed out")

        # PHASE 3: Closed-loop visual servoing descent (Output 1 PnP -> Output 2 speeds)
        send_param(mav, "DISARM_DELAY", 2.0)
        print("[PHASE 3] Closed-loop visual servoing descent (MIP_36h12 SQPNP/IPPE -> SET_POSITION_TARGET_LOCAL_NED)...")
        t_dead = time.time() + 75.0
        last_fc = -1
        last_cmd = 0.0
        last_log = 0.0
        last_est: VisionEstimate | None = None
        last_est_time = 0.0
        cap3_done = False
        cap4_done = False
        cutoff_reason = None
        trace: list[dict[str, Any]] = []
        ge_samples: list[dict[str, Any]] = []
        last_ge_sample = 0.0

        def _append_ge_sample(phase_label: str) -> None:
            gt_s = gt_sub.get()
            dx_s, dy_s, dyaw_s = world_to_dock_err(gt_s)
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
                "aruco_count": len(last_est.detected_ids) if last_est is not None else 0,
                "fp_count": len(last_est.false_ids) if last_est is not None else 0,
            }
            rec.update({k: round(v, 5) for k, v in ge_s.items()})
            ge_samples.append(rec)

        while time.time() < t_dead and not stop:
            drain_mav(mav, state)
            if time.time() - last_ge_sample >= 0.05:
                gt_chk = gt_sub.get()
                if gt_chk["z"] - MAIN_FLOOR_Z <= 0.80:
                    _append_ge_sample("descent")
                    last_ge_sample = time.time()
            fc, frm = cam.latest()
            if frm is not None and fc != last_fc:
                last_fc = fc
                est = est_engine.estimate(frm, fc, draw=(show_hud or not cap3_done or not cap4_done), drone_yaw_ned_rad=state.yaw_rad)
                if est is not None and len(est.detected_ids) > 0:
                    record_est(est)
                    last_est = est
                    last_est_time = time.time()
                    gt = gt_sub.get()
                    if show_hud and est.annotated_bgr is not None:
                        try:
                            cv2.imshow("Optimal Landing Mission HUD", overlay_hud(est.annotated_bgr, "3_VISUAL_SERVO", est, gt))
                            cv2.waitKey(1)
                        except Exception as hud_exc:
                            print(f"[WARN] HUD disabled after error: {hud_exc}")
                            show_hud = False

                    if not cap3_done and 0.32 <= est.h_above_floor_m <= 0.50:
                        cap3 = save_capture(
                            overlay_hud(est.annotated_bgr, "3_TERMINAL_DESCENT_0.40M", est, gt),
                            CAPTURES_DIR / "mission_03_terminal_descent_040m.png",
                        )
                        report["captures"]["terminal_descent"] = cap3
                        cap3_done = True
                        print(f"[CAPTURE] Saved terminal descent at h={est.h_above_floor_m:.3f}m ids={est.detected_ids}")

                    if not cap4_done and 0.035 <= est.h_above_floor_m <= 0.095:
                        cap4 = save_capture(
                            overlay_hud(est.annotated_bgr, "4_MICRO_CUTOFF_0.05M", est, gt),
                            CAPTURES_DIR / "mission_04_micro_cutoff_005m.png",
                        )
                        report["captures"]["micro_cutoff"] = cap4
                        cap4_done = True
                        print(f"[CAPTURE] Saved micro cutoff at h={est.h_above_floor_m:.3f}m ids={est.detected_ids}")

                    # PHASE 4 trigger: active motor cutoff at h_cut (Output 2)
                    err_xy = math.hypot(est.err_e_m, est.err_n_m)
                    if est.h_above_floor_m <= h_cut_m:
                        cutoff_reason = f"h_pnp={est.h_above_floor_m:.4f}m <= {h_cut_m:.3f}m (ids={est.detected_ids})"
                    elif 0 in est.detected_ids and est.h_above_floor_m <= max(0.055, h_cut_m) and err_xy <= 0.05:
                        cutoff_reason = f"micro_id0_lock h_pnp={est.h_above_floor_m:.4f}m err_xy={err_xy:.4f}m"

                    if cutoff_reason is not None:
                        report["cutoff_trigger"] = {
                            "reason": cutoff_reason,
                            "pnp_h_m": round(est.h_above_floor_m, 4),
                            "pnp_err_e_m": round(est.err_e_m, 4),
                            "pnp_err_n_m": round(est.err_n_m, 4),
                            "ids": est.detected_ids,
                            "gt_xyz": [round(gt["x"], 4), round(gt["y"], 4), round(gt["z"], 4)],
                        }
                        if not cap4_done and est.annotated_bgr is not None:
                            cap4 = save_capture(
                                overlay_hud(est.annotated_bgr, "4_MICRO_CUTOFF_0.05M", est, gt),
                                CAPTURES_DIR / "mission_04_micro_cutoff_005m.png",
                            )
                            report["captures"]["micro_cutoff"] = cap4
                            cap4_done = True
                        break

            # Send closed-loop NED velocity command at 20 Hz using latest ArUco estimate
            if time.time() - last_cmd >= 0.05:
                last_cmd = time.time()
                if last_est is not None and (time.time() - last_est_time) < 0.8:
                    err_xy = math.hypot(last_est.err_e_m, last_est.err_n_m)
                    if last_est.h_above_floor_m > 0.70:
                        kp = 0.85
                        v_max = 0.45
                        vd = 0.0 if (err_xy > 0.12 or abs(math.degrees(last_est.psi_rel_rad)) > 8.0) else 0.40
                    else:
                        kp = 1.10
                        v_max = 0.25
                        vd = vz_term_mps
                    ve = kp * last_est.err_e_m
                    vn = kp * last_est.err_n_m
                    v_norm = math.hypot(vn, ve)
                    if v_norm > v_max:
                        scale = v_max / v_norm
                        vn *= scale
                        ve *= scale
                    send_vel_ned(mav, vn, ve, vd, last_est.target_yaw_ned_rad)
                else:
                    # Brief visual dropout: hold position / gentle hover
                    send_vel_ned(mav, 0.0, 0.0, 0.0, state.yaw_rad)

            # Safety fallback: if ArduPilot already touched down & auto-disarmed during final dropout
            if not state.armed and last_est is not None and last_est.h_above_floor_m <= 0.12:
                cutoff_reason = f"ardupilot_auto_disarm_after_dropout last_h_pnp={last_est.h_above_floor_m:.4f}m"
                report["cutoff_trigger"] = {
                    "reason": cutoff_reason,
                    "pnp_h_m": round(last_est.h_above_floor_m, 4),
                    "pnp_err_e_m": round(last_est.err_e_m, 4),
                    "pnp_err_n_m": round(last_est.err_n_m, 4),
                    "ids": last_est.detected_ids,
                    "gt_xyz": [round(gt_sub.get()["x"], 4), round(gt_sub.get()["y"], 4), round(gt_sub.get()["z"], 4)],
                }
                break

            if time.time() - last_log > 0.7:
                gt = gt_sub.get()
                if last_est is not None:
                    print(
                        f"  [SERVO] h_pnp={last_est.h_above_floor_m:+.3f}m err(E,N)=({last_est.err_e_m:+.3f},{last_est.err_n_m:+.3f})m "
                        f"ids={last_est.detected_ids} [{last_est.method}] | GT=({gt['x']:.3f},{gt['y']:.3f},{gt['z']:.3f})"
                    )
                    trace.append(
                        {
                            "t": round(state.sim_time_s, 2),
                            "h_pnp": round(last_est.h_above_floor_m, 3),
                            "err_e": round(last_est.err_e_m, 3),
                            "err_n": round(last_est.err_n_m, 3),
                            "ids": last_est.detected_ids,
                            "gt_x": round(gt["x"], 3),
                            "gt_y": round(gt["y"], 3),
                            "gt_z": round(gt["z"], 3),
                        }
                    )
                last_log = time.time()
            time.sleep(0.01)

        if cutoff_reason is None:
            raise TimeoutError("Phase 3 did not reach h_cut cutoff condition")

        # PHASE 4: Force-disarm cutoff at h_cut = 0.04 m (Output 2) & settle inside PTFE dock
        print(f"[PHASE 4] Active motor cutoff! {cutoff_reason} -> FORCE DISARM ({FORCE_DISARM_MAGIC})")
        t_dis = time.time() + 4.0
        while time.time() < t_dis and not stop:
            send_disarm(mav, force=True)
            drain_mav(mav, state)
            if not state.armed:
                break
            time.sleep(0.1)

        print("[PHASE 4] Settling 2.5 s inside 86 mm / 42 deg PTFE dock...")
        t_settle = time.time() + 2.5
        last_ge_settle = 0.0
        while time.time() < t_settle and not stop:
            drain_mav(mav, state)
            if time.time() - last_ge_settle >= 0.05:
                _append_ge_sample("settle")
                last_ge_settle = time.time()
            time.sleep(0.02)

        wall_elapsed = max(0.1, time.time() - rtf_t0_wall)
        sim_elapsed = max(0.0, state.sim_time_s - rtf_t0_sim)
        rtf = sim_elapsed / wall_elapsed
        report["ground_effect_metrics"] = compute_ge_metrics(ge_samples, ge_mode, rtf)
        report["ge_descent_samples"] = ge_samples

        gt_final = gt_sub.get()
        if capture_overview:
            ok_d = capture_external_camera(
                "tmp_docked_cam",
                (DOCK_WORLD_XYZ[0] - 0.55, DOCK_WORLD_XYZ[1] - 0.90, 0.48, 0.0, 0.42, 1.05),
                CAPTURES_DIR / "mission_05_docked_3rdperson.png",
                width=1280, height=720, hfov=0.95,
            )
            if ok_d:
                report["captures"]["docked_3rdperson"] = str(CAPTURES_DIR / "mission_05_docked_3rdperson.png")
                print(f"[CAPTURE] Saved {CAPTURES_DIR / 'mission_05_docked_3rdperson.png'}")
        err_x, err_y, err_yaw_deg = world_to_dock_err(gt_final)
        err_z = gt_final["z"] - MAIN_FLOOR_Z
        report["landed_and_disarmed"] = bool(not state.armed)
        report["final_settled_gt"] = {k: round(v, 4) for k, v in gt_final.items() if k != "seq"}
        report["final_error_vs_dock_center"] = {
            "err_x_m": round(err_x, 4),
            "err_y_m": round(err_y, 4),
            "err_yaw_deg": round(err_yaw_deg, 3),
            "err_z_above_main_floor_m": round(err_z, 4),
        }
        report["tiers_seen"] = sorted(tier_seen)
        report["tag_id_counts"] = {str(k): int(v) for k, v in sorted(id_counts.items())}
        report["total_aruco_frames"] = int(aruco_frames)
        report["false_positive_count"] = int(fp_total)
        report["descent_trace"] = trace

        # Verification gates
        all_3_tiers = {"tier1_corner", "tier2_slot_med", "tier3_micro"}.issubset(tier_seen)
        passed = (
            report["hover_alt_m"] >= 2.30
            and all_3_tiers
            and fp_total == 0
            and report["landed_and_disarmed"]
            and abs(err_x) <= 0.040
            and abs(err_y) <= 0.008
            and abs(err_z) <= 0.015
            and abs(gt_final["roll"]) <= 1.5
            and abs(gt_final["pitch"]) <= 1.5
        )
        report["mission_pass"] = bool(passed)

        print("\n=== OPTIMAL H-TO-DOCK MISSION SUMMARY ===")
        print(json.dumps({k: v for k, v in report.items() if k not in ("descent_trace", "ge_descent_samples")}, indent=2))

        if gui and not stop:
            print("\n[INFO] Mission complete! Gazebo GUI stays open for inspection (close window or Ctrl+C to exit).")
            while gz_proc.poll() is None and not stop:
                time.sleep(0.2)

        return 0 if report["mission_pass"] else 1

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
    parser = argparse.ArgumentParser(description="Autonomous H-pad -> Optimal Dock mission.")
    parser.add_argument("--gui", action="store_true", help="Launch Gazebo Harmonic GUI.")
    parser.add_argument("--hud", action="store_true", help="Show OpenCV annotated ArUco HUD window.")
    parser.add_argument("--capture-overview", action="store_true", help="Refresh world_overview.png and docked 3rd-person capture.")
    parser.add_argument("--ge-mode", choices=("default", "off", "nominal", "strong"), default="default", help="Ground effect preset override (XB_GROUND_EFFECT).")
    parser.add_argument("--report-out", type=Path, default=None, help="Optional custom JSON report output path.")
    parser.add_argument("--h-cut", type=float, default=0.045, help="Active cutoff height above floor (m, default 0.045).")
    parser.add_argument("--vz-term", type=float, default=0.25, help="Terminal descent speed magnitude (m/s, default 0.25).")
    args = parser.parse_args()
    return run_mission(
        gui=args.gui,
        hud=args.hud,
        capture_overview=args.capture_overview,
        ge_mode=args.ge_mode,
        report_out=args.report_out,
        h_cut_m=args.h_cut,
        vz_term_mps=args.vz_term,
    )


if __name__ == "__main__":
    raise SystemExit(main())

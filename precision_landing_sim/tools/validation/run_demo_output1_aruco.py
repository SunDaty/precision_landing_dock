#!/usr/bin/env python3
"""Separate Live Demo — OUTPUT 1: 7-Tag 3-Tier ArUco (DICT_ARUCO_MIP_36h12) & 2K Vision.

Showcases ONLY Output 1 (vision & pose estimation) starting from the H pad (0, 0)
in worlds/precision_landing.sdf with staged altitude holds:
  - Stage 1 (h ~ 2.8 m): Tier 1 corner tags (ID 1..4) acquisition & visual centering
  - Stage 2 (h ~ 1.1 m): Tier 1 + Tier 2 simultaneous non-coplanar SQPNP lock (ID 1..6)
  - Stage 3 (h ~ 0.40 m): Tier 2 + Tier 3 inner-slot handoff (ID 5, 6, 0)
  - Stage 4 (h ~ 0.08 m -> <=0.05 m): Tier 3 micro tag ID 0 (12 mm) & gentle disarm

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
from dataclasses import dataclass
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
SITL_TMP_DIR = Path("/tmp/xb_demo_output1")
OUT_DIR = SIM_ROOT / "tests/mission"
CAPTURES_DIR = OUT_DIR / "captures"
REPORT_JSON = OUT_DIR / "output1_aruco_demo_report.json"

CAMERA_TOPIC = "/xb_drone/camera/image"
POSE_TOPIC = "/world/precision_landing/dynamic_pose/info"
DOCK_WORLD_XYZ = np.array([3.20, 1.40, 0.0], dtype=np.float64)
DOCK_YAW_ENU_RAD = math.radians(30.0)
DOCK_YAW_NED_RAD = math.pi / 2.0 - DOCK_YAW_ENU_RAD
MAIN_FLOOR_Z = 0.012
FORCE_DISARM_MAGIC = 21196
MAV_SYS_STATUS_PREARM_CHECK = 0x10000000

# CAM_2K intrinsics matching xb_drone/model.sdf (HFOV=80 deg, 2560x1440)
IMG_W = 2560
IMG_H = 1440
HFOV_RAD = 1.3962634
FX = (IMG_W / 2.0) / math.tan(HFOV_RAD / 2.0)
FY = FX
CX = IMG_W / 2.0
CY = IMG_H / 2.0
K_MAT = np.array([[FX, 0.0, CX], [0.0, FY, CY], [0.0, 0.0, 1.0]], dtype=np.float64)
DIST_COEFFS = np.zeros((5, 1), dtype=np.float64)

P_CAM_IN_BODY = np.array([0.12261, 0.00090, 0.01128], dtype=np.float64)
R_BODY_TO_CAM = np.array(
    [
        [0.0, -1.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
    ],
    dtype=np.float64,
)

# Output 1: 7-tag 3-tier DICT_ARUCO_MIP_36h12 (dock_base FLU, m; black marker side = 80% of quad)
TAG_SPECS: dict[int, tuple[str, str, tuple[float, float, float], float]] = {
    0: ("SLOT_MICRO", "tier3_micro", (0.12261, 0.00000, 0.00520), 0.012),
    1: ("FL", "tier1_corner", (0.13500, 0.25700, 0.08056), 0.120),
    2: ("FR", "tier1_corner", (0.13500, -0.25700, 0.08056), 0.120),
    3: ("RL", "tier1_corner", (-0.13500, 0.25700, 0.08056), 0.120),
    4: ("RR", "tier1_corner", (-0.13500, -0.25700, 0.08056), 0.120),
    5: ("SLOT_MED_FWD", "tier2_slot_med", (0.16800, 0.00000, 0.00520), 0.042),
    6: ("SLOT_MED_AFT", "tier2_slot_med", (0.09800, 0.00000, 0.00520), 0.024),
}

# BGR colors per tier for HUD
TIER_COLORS: dict[str, tuple[int, int, int]] = {
    "tier1_corner": (255, 220, 0),    # Cyan
    "tier2_slot_med": (0, 200, 255),  # Amber / Yellow
    "tier3_micro": (0, 255, 80),      # Bright Green
}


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


def tag_corners_dock(tag_id: int) -> np.ndarray:
    _, _, (cx, cy, cz), s = TAG_SPECS[tag_id]
    h = s / 2.0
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
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def wrap_rad(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class VisionEstimate:
    frame_idx: int
    detected_ids: list[int]
    false_ids: list[int]
    method: str
    err_e_m: float
    err_n_m: float
    h_above_floor_m: float
    psi_rel_rad: float
    target_yaw_ned_rad: float
    reproj_err_px: float
    corners_by_id: dict[int, np.ndarray]
    dock_center_px: tuple[int, int] | None


class ArucoVisionEngine:
    def __init__(self) -> None:
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_MIP_36h12)
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.minMarkerPerimeterRate = 0.006
        params.cornerRefinementWinSize = 5
        params.cornerRefinementMaxIterations = 30
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, params)

    def estimate(self, rgb: np.ndarray, frame_idx: int, drone_yaw_ned_rad: float = math.pi / 2.0) -> VisionEstimate | None:
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None or len(ids) == 0:
            return None

        raw_ids = [int(i) for i in ids.ravel()]
        valid_pairs = [(c.reshape(4, 2).astype(np.float64), tid) for c, tid in zip(corners, raw_ids) if tid in TAG_SPECS]
        false_ids = [tid for tid in raw_ids if tid not in TAG_SPECS]
        if not valid_pairs:
            return VisionEstimate(frame_idx, [], false_ids, "none", 0.0, 0.0, 99.0, 0.0, drone_yaw_ned_rad, 999.0, {}, None)

        obj_pts = np.vstack([tag_corners_dock(tid) for _, tid in valid_pairs]).astype(np.float64)
        img_pts = np.vstack([c for c, _ in valid_pairs]).astype(np.float64)
        det_ids = [tid for _, tid in valid_pairs]
        corners_by_id = {tid: c for c, tid in valid_pairs}

        ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K_MAT, DIST_COEFFS, flags=cv2.SOLVEPNP_SQPNP)
        method = "SQPNP" if len(valid_pairs) >= 2 else f"SQPNP(id={det_ids[0]})"
        if not ok or tvec[2, 0] <= 0.0:
            best_c, best_id = max(valid_pairs, key=lambda p: cv2.arcLength(p[0].astype(np.float32), True))
            ok, rvec, tvec = cv2.solvePnP(tag_corners_dock(best_id), best_c, K_MAT, DIST_COEFFS, flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok or tvec[2, 0] <= 0.0:
                return None
            method = f"ITERATIVE(id={best_id})"

        proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K_MAT, DIST_COEFFS)
        reproj_err = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img_pts, axis=1)))

        R_cd, _ = cv2.Rodrigues(rvec)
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
        err_e = cd * ex_d - sd * ey_d
        err_n = sd * ex_d + cd * ey_d
        h_floor = float(p_body_in_dock[2] - MAIN_FLOOR_Z)
        if not (-1.0 <= h_floor <= 10.0) or abs(err_e) > 6.0 or abs(err_n) > 6.0:
            return None

        c_img, _ = cv2.projectPoints(np.array([[0.0, 0.0, MAIN_FLOOR_Z]], dtype=np.float64), rvec, tvec, K_MAT, DIST_COEFFS)
        center_px = (int(round(c_img[0, 0, 0])), int(round(c_img[0, 0, 1])))
        return VisionEstimate(
            frame_idx=frame_idx,
            detected_ids=sorted(set(det_ids)),
            false_ids=false_ids,
            method=method,
            err_e_m=err_e,
            err_n_m=err_n,
            h_above_floor_m=h_floor,
            psi_rel_rad=psi_rel,
            target_yaw_ned_rad=target_yaw_ned,
            reproj_err_px=reproj_err,
            corners_by_id=corners_by_id,
            dock_center_px=center_px,
        )


def render_output1_hud(
    rgb: np.ndarray,
    stage_label: str,
    est: VisionEstimate | None,
    gt: dict[str, float],
    id_counts: dict[int, int],
    fp_total: int,
) -> np.ndarray:
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    sx = 1280.0 / IMG_W
    sy = 720.0 / IMG_H
    canvas = cv2.resize(bgr, (1280, 720), interpolation=cv2.INTER_AREA)

    # Optical axis crosshair (CAM_2K center)
    cv2.drawMarker(canvas, (640, 360), (255, 160, 0), cv2.MARKER_TILTED_CROSS, 26, 2)

    active_tiers: set[str] = set()
    if est is not None:
        for tid, pts in est.corners_by_id.items():
            name, tier, _, black_m = TAG_SPECS[tid]
            active_tiers.add(tier)
            color = TIER_COLORS[tier]
            scaled = np.column_stack([pts[:, 0] * sx, pts[:, 1] * sy]).astype(np.int32)
            cv2.polylines(canvas, [scaled], True, color, 3, cv2.LINE_AA)
            cx_p = int(np.mean(scaled[:, 0]))
            cy_p = int(np.min(scaled[:, 1])) - 8
            cy_p = max(20, min(705, cy_p))
            label = f"ID{tid} ({int(round(black_m*1000))}mm)"
            cv2.putText(canvas, label, (max(8, cx_p - 46), cy_p), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(canvas, label, (max(8, cx_p - 46), cy_p), cv2.FONT_HERSHEY_SIMPLEX, 0.50, color, 2, cv2.LINE_AA)

        if est.dock_center_px is not None:
            du = int(round(est.dock_center_px[0] * sx))
            dv = int(round(est.dock_center_px[1] * sy))
            if 0 <= du < 1280 and 0 <= dv < 720:
                cv2.drawMarker(canvas, (du, dv), (0, 255, 255), cv2.MARKER_CROSS, 40, 3)

    # Top-left HUD status panel
    cv2.rectangle(canvas, (12, 12), (760, 178), (15, 20, 28), -1)
    cv2.rectangle(canvas, (12, 12), (760, 178), (255, 220, 0), 2)
    cv2.putText(canvas, "OUTPUT 1: 7-TAG 3-TIER DICT_ARUCO_MIP_36h12 + SQPNP", (24, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (255, 225, 100), 2, cv2.LINE_AA)
    cv2.putText(canvas, f"STAGE: {stage_label}", (24, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (240, 245, 255), 2, cv2.LINE_AA)

    gt_err_e = DOCK_WORLD_XYZ[0] - gt["x"]
    gt_err_n = DOCK_WORLD_XYZ[1] - gt["y"]
    if est is not None and est.detected_ids:
        pnp_vs_gt_mm = math.hypot(est.err_e_m - gt_err_e, est.err_n_m - gt_err_n) * 1000.0
        cv2.putText(
            canvas,
            f"[{est.method}] IDs={est.detected_ids}  FP={fp_total}  reproj={est.reproj_err_px:.2f}px",
            (24, 93), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 255, 200), 2, cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            f"PnP err(E,N)=({est.err_e_m:+.3f},{est.err_n_m:+.3f})m  h_floor={est.h_above_floor_m:.3f}m  |PnP-GT|={pnp_vs_gt_mm:.1f}mm",
            (24, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (230, 240, 255), 2, cv2.LINE_AA,
        )
    else:
        cv2.putText(canvas, f"Searching markers...  FP={fp_total}", (24, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (160, 180, 200), 2, cv2.LINE_AA)

    counts_str = "  ".join([f"{i}:{id_counts.get(i, 0)}" for i in range(7)])
    cv2.putText(canvas, f"Tag hits: {counts_str}", (24, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (200, 215, 230), 1, cv2.LINE_AA)

    # Bottom-right tier legend
    cv2.rectangle(canvas, (945, 12), (1268, 114), (15, 20, 28), -1)
    cv2.rectangle(canvas, (945, 12), (1268, 114), (90, 110, 130), 1)
    legend = [
        ("T1 Corner ID1-4 (120mm)", TIER_COLORS["tier1_corner"], "tier1_corner" in active_tiers),
        ("T2 Slot   ID5-6 (42/24)", TIER_COLORS["tier2_slot_med"], "tier2_slot_med" in active_tiers),
        ("T3 Micro  ID0   (12mm)", TIER_COLORS["tier3_micro"], "tier3_micro" in active_tiers),
    ]
    for idx, (txt, col, on) in enumerate(legend):
        y = 38 + idx * 28
        cv2.circle(canvas, (965, y - 5), 7, col if on else (70, 75, 85), -1)
        cv2.putText(canvas, txt, (980, y), cv2.FONT_HERSHEY_SIMPLEX, 0.48, col if on else (130, 140, 150), 1, cv2.LINE_AA)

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
        self.yaw_rad = 0.0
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
        elif mt == "ATTITUDE":
            self.yaw_rad = float(msg.yaw)
            self.sim_time_s = max(self.sim_time_s, float(msg.time_boot_ms) / 1000.0)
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


def run_demo(gui: bool = False, hud: bool = False) -> int:
    CAPTURES_DIR.mkdir(parents=True, exist_ok=True)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    if SITL_TMP_DIR.exists():
        shutil.rmtree(SITL_TMP_DIR, ignore_errors=True)
    SITL_TMP_DIR.mkdir(parents=True, exist_ok=True)

    env = make_gz_env()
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
        "pass": False,
        "demo": "output1_aruco_7tag_3tier",
        "gui_mode": gui,
        "world": str(WORLD_SDF),
        "tiers_seen": [],
        "all_3_tiers_seen": False,
        "all_7_tags_detected": False,
        "tag_id_counts": {},
        "total_aruco_frames": 0,
        "false_positive_count": 0,
        "mean_pnp_xy_err_m": None,
        "max_pnp_xy_err_m": None,
        "mean_reproj_err_px": None,
        "stages": {},
        "landed_and_disarmed": False,
        "final_gt": {},
        "captures": {},
        "error": None,
    }

    tiers_seen: set[str] = set()
    id_counts: dict[int, int] = {}
    fp_total = 0
    aruco_frames = 0
    xy_errors: list[float] = []
    reproj_errors: list[float] = []

    def update_hud(rgb: np.ndarray | None, label: str, est: VisionEstimate | None, gt: dict[str, float]) -> np.ndarray | None:
        nonlocal show_hud
        if rgb is None:
            return None
        vis = render_output1_hud(rgb, label, est, gt, id_counts, fp_total)
        if show_hud:
            try:
                cv2.imshow("OUTPUT 1 - ArUco 7-Tag 3-Tier Vision HUD", vis)
                cv2.waitKey(1)
            except Exception as hud_exc:
                print(f"[WARN] HUD disabled after error: {hud_exc}")
                show_hud = False
        return vis

    def record_est(est: VisionEstimate, gt: dict[str, float]) -> None:
        nonlocal fp_total, aruco_frames
        aruco_frames += 1
        fp_total += len(est.false_ids)
        if est.detected_ids:
            for tid in est.detected_ids:
                id_counts[tid] = id_counts.get(tid, 0) + 1
                tiers_seen.add(TAG_SPECS[tid][1])
            gt_err_e = DOCK_WORLD_XYZ[0] - gt["x"]
            gt_err_n = DOCK_WORLD_XYZ[1] - gt["y"]
            xy_errors.append(math.hypot(est.err_e_m - gt_err_e, est.err_n_m - gt_err_n))
            reproj_errors.append(est.reproj_err_px)

    try:
        cam = CameraReceiver(CAMERA_TOPIC)
        gt_sub = GroundTruthPoseReceiver(POSE_TOPIC)
        vision = ArucoVisionEngine()

        print(f"[INFO] Starting Gazebo Harmonic ({'GUI' if gui else 'headless'}) for OUTPUT 1 demo...")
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
        while time.time() < deadline and not stop:
            if gz_proc.poll() is not None:
                raise RuntimeError(f"Gazebo exited ({gz_proc.returncode})")
            drain_mav(mav, state)
            if state.prearm_healthy and state.gps_fix >= 3 and (state.ekf_flags & 0x1F) == 0x1F and state.ekf_using_gps and state.sim_time_s > 5.0:
                print(f"[PHASE 0] Ready at sim_t={state.sim_time_s:.1f}s")
                break
            time.sleep(0.05)
        else:
            raise TimeoutError("Timed out waiting for EKF3/GPS")

        for k, v in (("DISARM_DELAY", 10.0), ("ATC_ANGLE_MAX", 20.0), ("LAND_SPEED", 25.0)):
            send_param(mav, k, v)
            time.sleep(0.04)

        # PHASE 1: Takeoff from H pad (0, 0) to 3.0 m
        set_mode(mav, state, "GUIDED")
        arm_vehicle(mav, state)
        time.sleep(0.4)
        mav.mav.command_long_send(
            mav.target_system, mav.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, 3.0,
        )
        print("[PHASE 1] Taking off from H-pad (0, 0) to 3.0 m...")
        t_dead = time.time() + 45.0
        while time.time() < t_dead and not stop:
            drain_mav(mav, state)
            if state.rel_alt_m >= 2.75:
                break
            time.sleep(0.05)
        else:
            raise TimeoutError(f"Takeoff failed (alt={state.rel_alt_m:.2f} m)")

        # PHASE 2: Diagonal transit to oblique dock with offset & 30 deg yaw mismatch
        target_e = float(DOCK_WORLD_XYZ[0]) + 0.12
        target_n = float(DOCK_WORLD_XYZ[1]) + 0.16
        target_d = -3.00
        print(f"[PHASE 2] Diagonal transit to N={target_n:+.2f}, E={target_e:+.2f}, D={target_d:+.2f} (30 deg yaw mismatch)...")
        t_dead = time.time() + 40.0
        last_cmd = 0.0
        last_fc = -1
        while time.time() < t_dead and not stop:
            drain_mav(mav, state)
            if time.time() - last_cmd >= 0.1:
                send_pos_ned(mav, target_n, target_e, target_d, math.pi / 2.0)
                last_cmd = time.time()
            fc, frm = cam.latest()
            if frm is not None and fc != last_fc:
                last_fc = fc
                gt = gt_sub.get()
                est = vision.estimate(frm, fc, drone_yaw_ned_rad=state.yaw_rad)
                if est is not None and est.detected_ids:
                    record_est(est, gt)
                update_hud(frm, "2_TRANSIT_TO_DOCK", est, gt)
            if math.hypot(state.pos_n - target_n, state.pos_e - target_e) < 0.22 and abs(-state.pos_d - 3.0) < 0.30:
                break
            time.sleep(0.02)

        # PHASE 3: Staged 3-tier ArUco inspection & live SQPNP visual servoing
        # Stage definitions: (key, label, target_h_m, hold_s, capture_name)
        stages = [
            ("stage1_tier1", "STAGE 1: TIER 1 ACQUIRE (h~2.8m)", 2.80, 1.5, "output1_stage1_tier1_2p8m.png"),
            ("stage2_overlap", "STAGE 2: T1+T2 OVERLAP (h~1.1m)", 1.10, 1.5, "output1_stage2_overlap_1p1m.png"),
            ("stage3_slot", "STAGE 3: T2+T3 SLOT HANDOFF (h~0.40m)", 0.40, 1.5, "output1_stage3_slot_040m.png"),
        ]
        last_est: VisionEstimate | None = None
        last_est_t = 0.0
        last_cmd = 0.0
        last_log = 0.0
        last_fc = -1

        for skey, slabel, target_h, hold_s, cap_name in stages:
            print(f"[PHASE 3] {slabel}")
            hold_start: float | None = None
            captured = False
            t_dead = time.time() + 45.0
            while time.time() < t_dead and not stop:
                drain_mav(mav, state)
                fc, frm = cam.latest()
                if frm is not None and fc != last_fc:
                    last_fc = fc
                    gt = gt_sub.get()
                    est = vision.estimate(frm, fc, drone_yaw_ned_rad=state.yaw_rad)
                    if est is not None and est.detected_ids:
                        record_est(est, gt)
                        last_est = est
                        last_est_t = time.time()
                    vis = update_hud(frm, slabel, est, gt)
                    if hold_start is not None and not captured and (time.time() - hold_start) >= 0.7 and est is not None and est.detected_ids and vis is not None:
                        out_p = CAPTURES_DIR / cap_name
                        cv2.imwrite(str(out_p), vis)
                        report["captures"][skey] = str(out_p)
                        report["stages"][skey] = {
                            "pnp_h_m": round(est.h_above_floor_m, 3),
                            "ids": est.detected_ids,
                            "method": est.method,
                            "reproj_px": round(est.reproj_err_px, 2),
                            "gt_xyz": [round(gt["x"], 3), round(gt["y"], 3), round(gt["z"], 3)],
                        }
                        captured = True
                        print(f"  [CAPTURE] {cap_name} | h={est.h_above_floor_m:.2f}m ids={est.detected_ids} reproj={est.reproj_err_px:.2f}px")

                if time.time() - last_cmd >= 0.05:
                    last_cmd = time.time()
                    if last_est is not None and (time.time() - last_est_t) < 0.8:
                        err_xy = math.hypot(last_est.err_e_m, last_est.err_n_m)
                        h_err = last_est.h_above_floor_m - target_h
                        kp_xy = 0.90 if target_h > 0.8 else 1.15
                        v_max = 0.45 if target_h > 0.8 else 0.25
                        ve = kp_xy * last_est.err_e_m
                        vn = kp_xy * last_est.err_n_m
                        vnorm = math.hypot(vn, ve)
                        if vnorm > v_max:
                            vn *= v_max / vnorm
                            ve *= v_max / vnorm
                        vd = max(-0.35, min(0.45, 0.75 * h_err))
                        send_vel_ned(mav, vn, ve, vd, last_est.target_yaw_ned_rad)

                        if abs(h_err) <= 0.14 and err_xy <= 0.06:
                            if hold_start is None:
                                hold_start = time.time()
                        elif hold_start is not None and (abs(h_err) > 0.25 or err_xy > 0.12):
                            hold_start = None
                    else:
                        send_vel_ned(mav, 0.0, 0.0, 0.0, state.yaw_rad)

                if hold_start is not None and captured and (time.time() - hold_start) >= hold_s:
                    break
                if time.time() - last_log > 1.0 and last_est is not None:
                    gt = gt_sub.get()
                    print(f"  [VIS] h_pnp={last_est.h_above_floor_m:.2f}m err=({last_est.err_e_m:+.3f},{last_est.err_n_m:+.3f})m ids={last_est.detected_ids} GT_z={gt['z']:.2f}m")
                    last_log = time.time()
                time.sleep(0.01)

        # Stage 4: Final micro tag ID 0 descent (h ~ 0.08 m capture -> <=0.05 m disarm)
        print("[PHASE 3] STAGE 4: TIER 3 MICRO ID0 DESCENT (h ~ 0.08 m -> <= 0.05 m)")
        send_param(mav, "DISARM_DELAY", 2.0)
        cap4_done = False
        t_dead = time.time() + 45.0
        while time.time() < t_dead and not stop:
            drain_mav(mav, state)
            fc, frm = cam.latest()
            if frm is not None and fc != last_fc:
                last_fc = fc
                gt = gt_sub.get()
                est = vision.estimate(frm, fc, drone_yaw_ned_rad=state.yaw_rad)
                if est is not None and est.detected_ids:
                    record_est(est, gt)
                    last_est = est
                    last_est_t = time.time()
                vis = update_hud(frm, "STAGE 4: TIER 3 MICRO ID0 (12mm)", est, gt)
                if not cap4_done and est is not None and 0 in est.detected_ids and 0.060 <= est.h_above_floor_m <= 0.105 and vis is not None:
                    out_p = CAPTURES_DIR / "output1_stage4_micro_008m.png"
                    cv2.imwrite(str(out_p), vis)
                    report["captures"]["stage4_micro"] = str(out_p)
                    report["stages"]["stage4_micro"] = {
                        "pnp_h_m": round(est.h_above_floor_m, 4),
                        "ids": est.detected_ids,
                        "method": est.method,
                        "reproj_px": round(est.reproj_err_px, 2),
                        "gt_xyz": [round(gt["x"], 4), round(gt["y"], 4), round(gt["z"], 4)],
                    }
                    cap4_done = True
                    print(f"  [CAPTURE] output1_stage4_micro_008m.png | h={est.h_above_floor_m:.3f}m ids={est.detected_ids}")

                if est is not None and est.h_above_floor_m <= 0.050 and 0 in est.detected_ids:
                    print(f"[PHASE 4] Micro ID 0 lock at h={est.h_above_floor_m:.4f}m -> Disarming!")
                    break

            if time.time() - last_cmd >= 0.05:
                last_cmd = time.time()
                if last_est is not None and (time.time() - last_est_t) < 0.8:
                    ve = max(-0.20, min(0.20, 1.1 * last_est.err_e_m))
                    vn = max(-0.20, min(0.20, 1.1 * last_est.err_n_m))
                    send_vel_ned(mav, vn, ve, 0.18, last_est.target_yaw_ned_rad)
                else:
                    send_vel_ned(mav, 0.0, 0.0, 0.0, state.yaw_rad)
            time.sleep(0.01)

        # Gentle force disarm & settle
        t_dis = time.time() + 3.0
        while time.time() < t_dis and not stop:
            send_disarm(mav, force=True)
            drain_mav(mav, state)
            if not state.armed:
                break
            time.sleep(0.1)
        time.sleep(2.0)
        drain_mav(mav, state)

        gt_f = gt_sub.get()
        all_3_tiers = {"tier1_corner", "tier2_slot_med", "tier3_micro"}.issubset(tiers_seen)
        all_7_tags = all(id_counts.get(i, 0) > 0 for i in range(7))
        mean_xy = float(np.mean(xy_errors)) if xy_errors else 99.0
        max_xy = float(np.max(xy_errors)) if xy_errors else 99.0
        mean_rp = float(np.mean(reproj_errors)) if reproj_errors else 99.0

        report["tiers_seen"] = sorted(tiers_seen)
        report["all_3_tiers_seen"] = all_3_tiers
        report["all_7_tags_detected"] = all_7_tags
        report["tag_id_counts"] = {str(k): int(v) for k, v in sorted(id_counts.items())}
        report["total_aruco_frames"] = int(aruco_frames)
        report["false_positive_count"] = int(fp_total)
        report["mean_pnp_xy_err_m"] = round(mean_xy, 4)
        report["max_pnp_xy_err_m"] = round(max_xy, 4)
        report["mean_reproj_err_px"] = round(mean_rp, 3)
        report["landed_and_disarmed"] = bool(not state.armed)
        report["final_gt"] = {k: round(v, 4) for k, v in gt_f.items()}
        report["pass"] = bool(
            all_3_tiers and all_7_tags and fp_total == 0 and mean_xy <= 0.025 and not state.armed
        )

        print("\n=== OUTPUT 1 (ArUco 7-Tag 3-Tier) DEMO SUMMARY ===")
        print(json.dumps(report, indent=2))

        if gui and not stop:
            print("\n[INFO] OUTPUT 1 demo complete! Close Gazebo window or press Ctrl+C to exit.")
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
        REPORT_JSON.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"[INFO] Saved report: {REPORT_JSON}")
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
    parser = argparse.ArgumentParser(description="OUTPUT 1 Live Demo: 7-tag 3-tier ArUco MIP_36h12 + 2K Vision.")
    parser.add_argument("--gui", action="store_true", help="Launch Gazebo Harmonic GUI.")
    parser.add_argument("--hud", action="store_true", help="Open live OpenCV Vision HUD.")
    parser.add_argument("--headless", action="store_true", help="Run headless without GUI/HUD.")
    args = parser.parse_args()
    gui = False if args.headless else args.gui
    hud = False if args.headless else args.hud
    return run_demo(gui=gui, hud=hud)


if __name__ == "__main__":
    raise SystemExit(main())

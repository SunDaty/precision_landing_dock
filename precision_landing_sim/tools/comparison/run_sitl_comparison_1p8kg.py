#!/usr/bin/env python3
"""Tier B — Head-to-Head ArduPilot SITL + Gazebo Harmonic Comparison @ mass = 1.800 kg.

Compares ONLY the two PLA docks on the non-ideal oblique dock pose:
  H-pad + xb_drone (1.800 kg): (0.00, 0.00, 0.002, 0, 0, 0 deg)
  Dock (baseline_pla / optimal_pla): (3.20, 1.40, 0.0, 0, 0, +30.0 deg ENU = 60.0 deg NED)

Scenarios run identically on BOTH docks (8 flights total):
  1. oblique_aruco_mission : H-pad -> diagonal transit (30 deg yaw mismatch)
                             -> pure-vision 7-tag MIP_36h12 SQPNP -> h_cut = 0.04 m
  2. dy40_cut004           : dy_dock = +40 mm, v_z = -0.25 m/s, h_cut = 0.04 m
                             (captures 3rd-person settled screenshots)
  3. dy40_yaw10_cut004     : dy_dock = +40 mm, d_yaw = +10 deg, v_z = -0.25 m/s, h_cut = 0.04 m
  4. dy40_nocut            : dy_dock = +40 mm, v_z = -0.25 m/s, NO active cutoff (measure wall-fight PWM)
"""

from __future__ import annotations

import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

# Snapshot clean environment BEFORE importing cv2 / matplotlib Qt hooks
ORIG_ENV = os.environ.copy()

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pymavlink import mavutil

import gz.transport13 as gzt
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_v_pb2 import Pose_V


SIM_ROOT = Path("/home/nxd/precision_landing_project_docs/precision_landing_sim")
WORLD_SDF = SIM_ROOT / "worlds/precision_landing.sdf"
MODELS_DIR = SIM_ROOT / "models"
PLUGIN_DIR = Path("/home/nxd/ardupilot_gazebo/build")
ARDUCOPTER_BIN = Path("/home/nxd/ardupilot/build/sitl/bin/arducopter")
PARAM_DEFAULTS = (
    "/home/nxd/ardupilot/Tools/autotest/default_params/copter.parm,"
    "/home/nxd/ardupilot/Tools/autotest/default_params/gazebo-iris.parm"
)
TMP_ROOT = Path("/tmp/xb_sitl_cmp_1p8kg")
OUT_DIR = SIM_ROOT / "tests/comparison_1p8kg"
CAP_DIR = OUT_DIR / "captures"
FIG_DIR = SIM_ROOT / "docs/figures"
REPORT_JSON = OUT_DIR / "sitl_comparison_1p8kg.json"

CAMERA_TOPIC = "/xb_drone/camera/image"
WORLD_NAME = "precision_landing"
POSE_TOPIC = f"/world/{WORLD_NAME}/dynamic_pose/info"

DOCK_XYZ = np.array([3.20, 1.40, 0.0], dtype=np.float64)
DOCK_YAW_ENU_RAD = math.radians(30.0)
DOCK_YAW_NED_RAD = math.pi / 2.0 - DOCK_YAW_ENU_RAD
FORCE_DISARM_MAGIC = 21196
MAV_SYS_STATUS_PREARM_CHECK = 0x10000000

IMG_W, IMG_H = 2560, 1440
HFOV_RAD = 1.3962634
FX = (IMG_W / 2.0) / math.tan(HFOV_RAD / 2.0)
K_MAT = np.array([[FX, 0.0, IMG_W / 2.0], [0.0, FX, IMG_H / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)
DIST_COEFFS = np.zeros((5, 1), dtype=np.float64)
P_CAM_IN_BODY = np.array([0.12261, 0.00090, 0.01128], dtype=np.float64)
R_BODY_TO_CAM = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)

TAG_SPECS_MAP = {
    "baseline_pla": {
        0: ((0.12261, 0.0, 0.00775), 0.012),
        1: ((0.115, 0.233, 0.09920), 0.120),
        2: ((0.115, -0.233, 0.09920), 0.120),
        3: ((-0.115, 0.233, 0.09920), 0.120),
        4: ((-0.115, -0.233, 0.09920), 0.120),
        5: ((0.162, 0.0, 0.00775), 0.039),
        6: ((0.089, 0.0, 0.00775), 0.030),
    },
    "optimal_pla": {
        0: ((0.12261, 0.0, 0.00520), 0.012),
        1: ((0.135, 0.257, 0.08056), 0.120),
        2: ((0.135, -0.257, 0.08056), 0.120),
        3: ((-0.135, 0.257, 0.08056), 0.120),
        4: ((-0.135, -0.257, 0.08056), 0.120),
        5: ((0.168, 0.0, 0.00520), 0.042),
        6: ((0.098, 0.0, 0.00520), 0.024),
    },
}

FLOOR_Z_MAP = {
    "baseline_pla": 0.00755,
    "optimal_pla": 0.01200,
}


def make_gz_env(extra_models_dir: Path | None = None) -> dict[str, str]:
    env = ORIG_ENV.copy()
    env.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
    env.pop("QT_QPA_FONTDIR", None)
    qt_pp = env.get("QT_PLUGIN_PATH", "")
    if qt_pp:
        cleaned = [p for p in qt_pp.split(":") if p and "cv2" not in p]
        if cleaned:
            env["QT_PLUGIN_PATH"] = ":".join(cleaned)
        else:
            env.pop("QT_PLUGIN_PATH", None)
    res_paths = []
    if extra_models_dir is not None:
        res_paths.append(str(extra_models_dir))
    res_paths.append(str(MODELS_DIR))
    if env.get("GZ_SIM_RESOURCE_PATH"):
        res_paths.append(env["GZ_SIM_RESOURCE_PATH"])
    env["GZ_SIM_RESOURCE_PATH"] = ":".join(res_paths)
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = f"{PLUGIN_DIR}:{env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}"
    return env


def wrap_rad(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_rpy_deg(qw: float, qx: float, qy: float, qz: float) -> tuple[float, float, float]:
    r = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    sp = 2.0 * (qw * qy - qz * qx)
    p = math.copysign(math.pi / 2.0, sp) if abs(sp) >= 1.0 else math.asin(sp)
    y = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return math.degrees(r), math.degrees(p), math.degrees(y)


def world_to_dock_frame(gt: dict[str, float]) -> tuple[float, float, float]:
    dx_w = gt["x"] - DOCK_XYZ[0]
    dy_w = gt["y"] - DOCK_XYZ[1]
    c, s = math.cos(DOCK_YAW_ENU_RAD), math.sin(DOCK_YAW_ENU_RAD)
    dx_d = c * dx_w + s * dy_w
    dy_d = -s * dx_w + c * dy_w
    dyaw = (gt["yaw"] - math.degrees(DOCK_YAW_ENU_RAD) + 180.0) % 360.0 - 180.0
    return dx_d, dy_d, dyaw


def dock_to_world_xy(dx_d: float, dy_d: float) -> tuple[float, float]:
    c, s = math.cos(DOCK_YAW_ENU_RAD), math.sin(DOCK_YAW_ENU_RAD)
    return float(DOCK_XYZ[0]) + c * dx_d - s * dy_d, float(DOCK_XYZ[1]) + s * dx_d + c * dy_d


def prepare_temp_world(dock_key: str, run_dir: Path) -> tuple[Path, Path | None]:
    txt = WORLD_SDF.read_text(encoding="utf-8")
    extra_models = None
    if dock_key == "baseline_pla":
        txt = txt.replace("model://landing_dock_optimal", "model://landing_dock_baseline")
    else:
        extra_models = run_dir / "models"
        dst = extra_models / "landing_dock_optimal_pla"
        shutil.copytree(MODELS_DIR / "landing_dock_optimal", dst)
        sdf_p = dst / "model.sdf"
        msdf = sdf_p.read_text(encoding="utf-8")
        msdf = msdf.replace('name="landing_dock_optimal"', 'name="landing_dock_optimal_pla"')
        msdf = msdf.replace("model://landing_dock_optimal/", "model://landing_dock_optimal_pla/")
        msdf = msdf.replace("<mu>0.220</mu><mu2>0.220</mu2>", "<mu>0.400</mu><mu2>0.400</mu2>")
        sdf_p.write_text(msdf, encoding="utf-8")
        txt = txt.replace("model://landing_dock_optimal", "model://landing_dock_optimal_pla")
    world_p = run_dir / "world.sdf"
    world_p.write_text(txt, encoding="utf-8")
    return world_p, extra_models


class CamSub:
    def __init__(self, topic: str) -> None:
        self._lock = threading.Lock()
        self._frame: np.ndarray | None = None
        self._count = 0
        self._node = gzt.Node()
        self._node.subscribe(Image, topic, self._cb)

    def _cb(self, msg: Image) -> None:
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

    def wait_fresh(self, after: int = 0, timeout_s: float = 35.0) -> np.ndarray:
        dl = time.time() + timeout_s
        while time.time() < dl:
            c, f = self.latest()
            if f is not None and c > after:
                return f
            time.sleep(0.02)
        raise TimeoutError(f"Timed out waiting for image > {after}")


class PoseSub:
    def __init__(self, topic: str) -> None:
        self._lock = threading.Lock()
        self._pose = {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        self._node = gzt.Node()
        self._node.subscribe(Pose_V, topic, self._cb)

    def _cb(self, msg: Pose_V) -> None:
        for p in msg.pose:
            if p.name == "xb_drone":
                r, pi, y = quat_to_rpy_deg(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                with self._lock:
                    self._pose = {"x": float(p.position.x), "y": float(p.position.y), "z": float(p.position.z), "roll": r, "pitch": pi, "yaw": y}
                break

    def get(self) -> dict[str, float]:
        with self._lock:
            return dict(self._pose)


class TelState:
    def __init__(self) -> None:
        self.mode = "UNKNOWN"
        self.armed = False
        self.prearm = False
        self.ekf_flags = 0
        self.gps_fix = 0
        self.ekf_gps = False
        self.rel_alt = 0.0
        self.pos_n = self.pos_e = self.pos_d = 0.0
        self.yaw_rad = 0.0
        self.throttle_pct = 0.0
        self.servos = [0, 0, 0, 0]
        self.sim_t = 0.0

    def ingest(self, msg: Any) -> None:
        mt = msg.get_type()
        if mt == "HEARTBEAT" and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            self.mode = mavutil.mode_string_v10(msg)
        elif mt == "SYS_STATUS":
            self.prearm = bool(msg.onboard_control_sensors_health & MAV_SYS_STATUS_PREARM_CHECK)
        elif mt == "EKF_STATUS_REPORT":
            self.ekf_flags = int(msg.flags)
        elif mt == "GPS_RAW_INT":
            self.gps_fix = int(msg.fix_type)
        elif mt == "GLOBAL_POSITION_INT":
            self.rel_alt = float(msg.relative_alt) / 1000.0
            self.sim_t = max(self.sim_t, float(msg.time_boot_ms) / 1000.0)
        elif mt == "LOCAL_POSITION_NED":
            self.pos_n, self.pos_e, self.pos_d = float(msg.x), float(msg.y), float(msg.z)
        elif mt == "ATTITUDE":
            self.yaw_rad = float(msg.yaw)
            self.sim_t = max(self.sim_t, float(msg.time_boot_ms) / 1000.0)
        elif mt == "VFR_HUD":
            self.throttle_pct = float(msg.throttle)
        elif mt == "SERVO_OUTPUT_RAW":
            self.servos = [int(msg.servo1_raw), int(msg.servo2_raw), int(msg.servo3_raw), int(msg.servo4_raw)]
        elif mt == "STATUSTEXT":
            txt = msg.text.strip()
            if "EKF" in txt and "is using GPS" in txt:
                self.ekf_gps = True


def drain(mav: Any, st: TelState) -> None:
    for _ in range(120):
        m = mav.recv_match(blocking=False)
        if m is None:
            break
        st.ingest(m)


def send_param(mav: Any, k: str, v: float) -> None:
    mav.mav.param_set_send(mav.target_system, mav.target_component, k.encode("ascii"), float(v), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)


def send_pos(mav: Any, n: float, e: float, d: float, yaw_ned: float) -> None:
    mav.mav.set_position_target_local_ned_send(
        0, mav.target_system, mav.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0b0000101111111000, float(n), float(e), float(d), 0, 0, 0, 0, 0, 0, float(yaw_ned), 0.0,
    )


def send_vel(mav: Any, vn: float, ve: float, vd: float, yaw_ned: float) -> None:
    mav.mav.set_position_target_local_ned_send(
        0, mav.target_system, mav.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0b0000101111000111, 0, 0, 0, float(vn), float(ve), float(vd), 0, 0, 0, float(yaw_ned), 0.0,
    )


def kill_pg(p: subprocess.Popen | None) -> None:
    if p is None or p.poll() is not None:
        return
    try:
        pg = os.getpgid(p.pid)
        os.killpg(pg, signal.SIGTERM)
        try:
            p.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            os.killpg(pg, signal.SIGKILL)
            p.wait(timeout=3.0)
    except Exception:
        pass


def capture_ext_cam(name: str, pose: tuple[float, float, float, float, float, float], out_path: Path, hfov: float = 0.98) -> bool:
    topic = f"/tmp_cmp_cam/{name}"
    x, y, z, rr, pp, yy = pose
    sdf = (
        f'<sdf version="1.9"><model name="{name}"><static>true</static>'
        f'<pose>{x} {y} {z} {rr} {pp} {yy}</pose>'
        f'<link name="l"><sensor name="c" type="camera"><always_on>true</always_on><update_rate>10</update_rate>'
        f'<topic>{topic}</topic><camera><horizontal_fov>{hfov}</horizontal_fov>'
        f'<image><width>1280</width><height>720</height><format>R8G8B8</format></image>'
        f'<clip><near>0.05</near><far>100</far></clip></camera></sensor></link></model></sdf>'
    )
    try:
        rx = CamSub(topic)
        subprocess.run(
            ["gz", "service", "-s", f"/world/{WORLD_NAME}/create",
             "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
             "--timeout", "5000", "--req", f'sdf: "{sdf.replace(chr(34), chr(92)+chr(34))}"'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
        )
        frm = rx.wait_fresh(0, timeout_s=12.0)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out_path), cv2.cvtColor(frm, cv2.COLOR_RGB2BGR))
        subprocess.run(
            ["gz", "service", "-s", f"/world/{WORLD_NAME}/remove",
             "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
             "--timeout", "5000", "--req", f'name: "{name}" type: MODEL'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
        )
        return True
    except Exception:
        return False


def estimate_aruco(detector: cv2.aruco.ArucoDetector, dock_key: str, rgb: np.ndarray, yaw_ned: float) -> dict[str, Any] | None:
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None or len(ids) == 0:
        return None
    specs = TAG_SPECS_MAP[dock_key]
    raw_ids = [int(i) for i in ids.ravel()]
    pairs = [(c.reshape(4, 2).astype(np.float64), tid) for c, tid in zip(corners, raw_ids) if tid in specs]
    fps = [tid for tid in raw_ids if tid not in specs]
    if not pairs:
        return {"ids": [], "fp": len(fps)}
    obj_l, img_l, d_ids = [], [], []
    for ic, tid in pairs:
        (cx, cy, cz), s = specs[tid]
        h = s / 2.0
        obj_l.append(np.array([[cx + h, cy + h, cz], [cx + h, cy - h, cz], [cx - h, cy - h, cz], [cx - h, cy + h, cz]], dtype=np.float64))
        img_l.append(ic)
        d_ids.append(tid)
    ok, rvec, tvec = cv2.solvePnP(np.vstack(obj_l), np.vstack(img_l), K_MAT, DIST_COEFFS, flags=cv2.SOLVEPNP_SQPNP)
    if not ok or tvec[2, 0] <= 0.0:
        return None
    R_cd, _ = cv2.Rodrigues(rvec)
    R_d2b = R_BODY_TO_CAM.T @ R_cd
    R_b2d = R_d2b.T
    p_bd = -(R_b2d @ (P_CAM_IN_BODY + R_BODY_TO_CAM.T @ tvec.reshape(3)))
    psi_rel = math.atan2(R_b2d[1, 0], R_b2d[0, 0])
    yaw_dock_enu = wrap_rad((math.pi / 2.0 - yaw_ned) - psi_rel)
    target_yaw_ned = wrap_rad(yaw_ned + psi_rel)
    ex_d, ey_d = float(-p_bd[0]), float(-p_bd[1])
    cd, sd = math.cos(yaw_dock_enu), math.sin(yaw_dock_enu)
    return {
        "ids": sorted(set(d_ids)), "fp": len(fps),
        "err_e": cd * ex_d - sd * ey_d, "err_n": sd * ex_d + cd * ey_d,
        "h": float(p_bd[2] - FLOOR_Z_MAP[dock_key]),
        "psi_rel_deg": math.degrees(psi_rel),
        "target_yaw_ned": target_yaw_ned,
    }


def run_single_flight(dock_key: str, scenario: str, capture_overview: bool = False) -> dict[str, Any]:
    run_dir = TMP_ROOT / f"{dock_key}_{scenario}"
    if run_dir.exists():
        shutil.rmtree(run_dir, ignore_errors=True)
    run_dir.mkdir(parents=True, exist_ok=True)
    world_p, extra_models = prepare_temp_world(dock_key, run_dir)
    floor_z = FLOOR_Z_MAP[dock_key]
    env = make_gz_env(extra_models)
    gz_log = (run_dir / "gz.log").open("w", encoding="utf-8")
    sitl_log = (run_dir / "sitl.log").open("w", encoding="utf-8")
    gz_proc = sitl_proc = mav = None

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_MIP_36h12)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.minMarkerPerimeterRate = 0.006
    detector = cv2.aruco.ArucoDetector(aruco_dict, params)

    res: dict[str, Any] = {
        "dock": dock_key, "scenario": scenario, "ok": False, "error": None,
        "hover_throttle_pct": None, "max_pwm_spread_after_contact": 0,
        "pre_cutoff_pwm_spread": 0, "post_cutoff_pwm_spread": 0,
        "cutoff_h_m": None, "cutoff_dy_m": None,
        "aruco_frames": 0, "aruco_fp": 0, "tags_seen": [],
        "final_dock_err": {}, "final_gt": {}, "status": "ERROR", "trace": [],
    }
    try:
        cam = CamSub(CAMERA_TOPIC)
        pose = PoseSub(POSE_TOPIC)
        gz_proc = subprocess.Popen(
            ["gz", "sim", "-s", "-r", "--headless-rendering", str(world_p)],
            env=env, stdout=gz_log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        time.sleep(2.0)
        sitl_proc = subprocess.Popen(
            [str(ARDUCOPTER_BIN), "-w", "--model", "JSON", "--speedup", "1", "--slave", "0",
             "--defaults", PARAM_DEFAULTS, "--sim-address=127.0.0.1", "-I0"],
            cwd=str(run_dir), env=env, stdout=sitl_log, stderr=subprocess.STDOUT, start_new_session=True,
        )

        # Connect MAVLink
        dl = time.time() + 40.0
        while time.time() < dl:
            try:
                m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
                if m.wait_heartbeat(timeout=2.0) is not None:
                    mav = m
                    break
                m.close()
            except Exception:
                pass
            time.sleep(0.3)
        if mav is None:
            raise TimeoutError("MAVLink connect timeout")

        mav.mav.request_data_stream_send(mav.target_system, mav.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
        for mid, us in (
            (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50000),
            (mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50000),
            (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 100000),
            (mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD, 100000),
            (mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 50000),
            (mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 200000),
            (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 200000),
        ):
            mav.mav.command_long_send(mav.target_system, mav.target_component, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, us, 0, 0, 0, 0, 0)

        st = TelState()
        cam.wait_fresh(0, timeout_s=35.0)
        if capture_overview:
            capture_ext_cam("ov_cam", (-1.20, -2.50, 2.00, 0.0, 0.440, 0.852), SIM_ROOT / "tests/world_overview.png", hfov=1.08)
            print("[CAPTURE] Refreshed oblique tests/world_overview.png")

        # Wait EKF3 GPS
        dl = time.time() + 90.0
        while time.time() < dl:
            drain(mav, st)
            if st.prearm and st.gps_fix >= 3 and (st.ekf_flags & 0x1F) == 0x1F and st.ekf_gps and st.sim_t > 5.0:
                break
            time.sleep(0.05)
        else:
            raise TimeoutError("EKF3 GPS wait timeout")

        for k, v in (("LAND_SPEED", 25.0), ("LAND_SPEED_HIGH", 50.0), ("LAND_ALT_LOW", 100.0), ("LAND_REPOSITION", 0.0), ("ATC_ANGLE_MAX", 20.0), ("WPNAV_SPEED_DN", 35.0), ("DISARM_DELAY", 10.0)):
            send_param(mav, k, v)
            time.sleep(0.03)

        # GUIDED + ARM + TAKEOFF
        mid_guided = mav.mode_mapping()["GUIDED"]
        for _ in range(30):
            mav.mav.set_mode_send(mav.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mid_guided)
            drain(mav, st)
            if st.mode == "GUIDED":
                break
            time.sleep(0.2)
        for _ in range(30):
            mav.mav.command_long_send(mav.target_system, mav.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
            drain(mav, st)
            if st.armed:
                break
            time.sleep(0.3)
        time.sleep(0.3)
        alt_tk = 2.5 if scenario == "oblique_aruco_mission" else 1.6
        mav.mav.command_long_send(mav.target_system, mav.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt_tk)
        dl = time.time() + 45.0
        while time.time() < dl:
            drain(mav, st)
            if st.rel_alt >= alt_tk - 0.25:
                break
            time.sleep(0.05)
        thrs = []
        t_h = time.time() + 1.2
        while time.time() < t_h:
            drain(mav, st)
            thrs.append(st.throttle_pct)
            time.sleep(0.05)
        res["hover_throttle_pct"] = round(float(np.mean(thrs)), 2)

        if scenario == "oblique_aruco_mission":
            # Fly diagonally with 18 cm offset and 30 deg yaw mismatch (yaw_ned = +90 deg)
            te, tn = float(DOCK_XYZ[0]) + 0.12, float(DOCK_XYZ[1]) + 0.15
            dl = time.time() + 40.0
            last_c = 0.0
            settled_t = None
            while time.time() < dl:
                drain(mav, st)
                if time.time() - last_c >= 0.08:
                    send_pos(mav, tn, te, -2.50, math.pi / 2.0)
                    last_c = time.time()
                if math.hypot(st.pos_n - tn, st.pos_e - te) < 0.20 and abs(-st.pos_d - 2.50) < 0.25:
                    if settled_t is None:
                        settled_t = time.time()
                    elif time.time() - settled_t > 0.7:
                        break
                else:
                    settled_t = None
                time.sleep(0.02)

            send_param(mav, "DISARM_DELAY", 2.0)
            tags_seen: set[int] = set()
            last_fc = -1
            last_c = 0.0
            last_est = None
            last_est_t = 0.0
            t0 = time.time()
            dl = time.time() + 75.0
            while time.time() < dl:
                drain(mav, st)
                gt = pose.get()
                fc, frm = cam.latest()
                if frm is not None and fc != last_fc:
                    last_fc = fc
                    est = estimate_aruco(detector, dock_key, frm, st.yaw_rad)
                    if est is not None:
                        res["aruco_fp"] += est["fp"]
                        if est["ids"]:
                            res["aruco_frames"] += 1
                            tags_seen.update(est["ids"])
                            last_est = est
                            last_est_t = time.time()
                            if est["h"] <= 0.045 or (0 in est["ids"] and est["h"] <= 0.055 and math.hypot(est["err_e"], est["err_n"]) <= 0.05):
                                res["cutoff_h_m"] = round(gt["z"] - floor_z, 4)
                                _, dy_d, _ = world_to_dock_frame(gt)
                                res["cutoff_dy_m"] = round(dy_d, 4)
                                res["pre_cutoff_pwm_spread"] = (max(st.servos) - min(st.servos)) if min(st.servos) > 0 else 0
                                break
                if time.time() - last_c >= 0.05:
                    last_c = time.time()
                    if last_est is not None and (time.time() - last_est_t) < 0.8:
                        exy = math.hypot(last_est["err_e"], last_est["err_n"])
                        if last_est["h"] > 0.70:
                            kp, vm = 0.85, 0.45
                            vd = 0.0 if (exy > 0.12 or abs(last_est["psi_rel_deg"]) > 8.0) else 0.40
                        else:
                            kp, vm, vd = 1.10, 0.25, 0.25
                        ve, vn = kp * last_est["err_e"], kp * last_est["err_n"]
                        vn_mag = math.hypot(vn, ve)
                        if vn_mag > vm:
                            vn *= vm / vn_mag
                            ve *= vm / vn_mag
                        send_vel(mav, vn, ve, vd, last_est["target_yaw_ned"])
                    else:
                        send_vel(mav, 0.0, 0.0, 0.0, st.yaw_rad)
                if len(res["trace"]) == 0 or (time.time() - t0 - res["trace"][-1]["t"]) >= 0.25:
                    _, dy_d, dyaw_d = world_to_dock_frame(gt)
                    res["trace"].append({"t": round(time.time() - t0, 2), "h": round(gt["z"] - floor_z, 4), "dy": round(dy_d, 4), "dyaw": round(dyaw_d, 2), "roll": round(gt["roll"], 2), "pitch": round(gt["pitch"], 2), "spread": (max(st.servos) - min(st.servos)) if min(st.servos) > 0 else 0})
                time.sleep(0.01)
            res["tags_seen"] = sorted(tags_seen)
        else:
            # Controlled offset drops in rotated dock frame
            dy_off = 0.040
            dyaw_off_deg = 10.0 if scenario == "dy40_yaw10_cut004" else 0.0
            use_cutoff = (scenario != "dy40_nocut")
            target_yaw_ned = DOCK_YAW_NED_RAD - math.radians(dyaw_off_deg)
            te, tn = dock_to_world_xy(0.0, dy_off)
            dl = time.time() + 40.0
            settled_t = None
            last_c = 0.0
            while time.time() < dl:
                drain(mav, st)
                gt = pose.get()
                if time.time() - last_c >= 0.08:
                    send_pos(mav, tn, te, -1.00, target_yaw_ned)
                    last_c = time.time()
                if math.hypot(gt["x"] - te, gt["y"] - tn) < 0.015 and abs(gt["z"] - 1.00) < 0.12:
                    if settled_t is None:
                        settled_t = time.time()
                    elif time.time() - settled_t > 1.0:
                        break
                else:
                    settled_t = None
                time.sleep(0.02)

            send_param(mav, "DISARM_DELAY", 2.0)
            t0 = time.time()
            dl = time.time() + 30.0
            touched_t = None
            last_c = 0.0
            while time.time() < dl:
                drain(mav, st)
                gt = pose.get()
                h = gt["z"] - floor_z
                _, dy_d, dyaw_d = world_to_dock_frame(gt)
                spread = (max(st.servos) - min(st.servos)) if min(st.servos) > 0 else 0
                if h <= 0.055 and spread > res["max_pwm_spread_after_contact"]:
                    res["max_pwm_spread_after_contact"] = spread
                if time.time() - last_c >= 0.05:
                    last_c = time.time()
                    ve = max(-0.25, min(0.25, 1.4 * (te - gt["x"])))
                    vn = max(-0.25, min(0.25, 1.4 * (tn - gt["y"])))
                    send_vel(mav, vn, ve, 0.25, target_yaw_ned)
                if len(res["trace"]) == 0 or (time.time() - t0 - res["trace"][-1]["t"]) >= 0.15:
                    res["trace"].append({"t": round(time.time() - t0, 2), "h": round(h, 4), "dy": round(dy_d, 4), "dyaw": round(dyaw_d, 2), "roll": round(gt["roll"], 2), "pitch": round(gt["pitch"], 2), "spread": spread})

                if use_cutoff and h <= 0.042:
                    res["cutoff_h_m"] = round(h, 4)
                    res["cutoff_dy_m"] = round(dy_d, 4)
                    res["pre_cutoff_pwm_spread"] = spread
                    break
                if (not use_cutoff) and h <= 0.045:
                    if touched_t is None:
                        touched_t = time.time()
                        res["cutoff_h_m"] = round(h, 4)
                        res["cutoff_dy_m"] = round(dy_d, 4)
                    elif time.time() - touched_t > 2.2:
                        break
                time.sleep(0.01)

        # Force disarm (for cutoff scenarios) or wait/disarm after no-cut observation
        if scenario != "dy40_nocut":
            t_d = time.time() + 3.0
            while time.time() < t_d:
                mav.mav.command_long_send(mav.target_system, mav.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, FORCE_DISARM_MAGIC, 0, 0, 0, 0, 0)
                drain(mav, st)
                if not st.armed:
                    break
                time.sleep(0.05)
        time.sleep(2.5)
        drain(mav, st)
        gt_f = pose.get()
        if scenario == "dy40_cut004":
            cam_x, cam_y = dock_to_world_xy(-0.78, -0.78)
            capture_ext_cam("d_cam", (cam_x, cam_y, 0.46, 0.0, 0.42, DOCK_YAW_ENU_RAD + 0.78), CAP_DIR / f"sitl_{dock_key}_dy40.png", hfov=0.95)
        # Disarm safely if still armed (no-cut case)
        if st.armed:
            mav.mav.command_long_send(mav.target_system, mav.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, FORCE_DISARM_MAGIC, 0, 0, 0, 0, 0)
            time.sleep(0.5)
            drain(mav, st)

        err_x, err_y, err_yaw = world_to_dock_frame(gt_f)
        err_z = gt_f["z"] - floor_z
        res["post_cutoff_pwm_spread"] = (max(st.servos) - min(st.servos)) if st.servos else 0
        res["final_gt"] = {k: round(v, 4) for k, v in gt_f.items()}
        res["final_dock_err"] = {"err_x_m": round(err_x, 4), "err_y_m": round(err_y, 4), "err_z_m": round(err_z, 4), "err_yaw_deg": round(err_yaw, 2)}

        if abs(gt_f["roll"]) > 5.0 or abs(gt_f["pitch"]) > 5.0 or abs(err_y) > 0.012 or abs(err_x) > 0.070:
            res["status"] = "WEDGED_OR_TILTED" if abs(err_y) < 0.20 else "MISSED"
        else:
            res["status"] = "SUCCESS_CENTERED"
        res["ok"] = True
        print(f"  [DONE] {dock_key} | {scenario}: {res['status']} thr={res['hover_throttle_pct']}% err=({err_x*1000:+.1f},{err_y*1000:+.1f})mm r/p=({gt_f['roll']:+.2f},{gt_f['pitch']:+.2f})° spread_max={res['max_pwm_spread_after_contact']}us")
    except Exception as exc:
        res["error"] = f"{type(exc).__name__}: {exc}"
        print(f"  [FAIL] {dock_key} | {scenario}: {res['error']}")
    finally:
        if mav is not None:
            try:
                mav.close()
            except Exception:
                pass
        kill_pg(sitl_proc)
        kill_pg(gz_proc)
        gz_log.close()
        sitl_log.close()
        shutil.rmtree(run_dir, ignore_errors=True)
    return res


def plot_sitl_side_by_side(results: list[dict[str, Any]], out_path: Path) -> None:
    scenarios = ["dy40_cut004", "dy40_yaw10_cut004", "dy40_nocut"]
    titles = ["dy=+40mm, h_cut=4cm", "dy=+40mm + yaw=+10°, h_cut=4cm", "dy=+40mm, NO cutoff (wall-fight)"]
    fig, axes = plt.subplots(2, 3, figsize=(14, 7.5))
    fig.suptitle("ArduPilot SITL Head-to-Head — Mass = 1.800 kg, Oblique Dock (3.20, 1.40, +30°)", fontsize=13, fontweight="bold")
    for col, (sc, ttl) in enumerate(zip(scenarios, titles)):
        for dock, color, lbl in (("baseline_pla", "#d95f02", "Baseline PLA"), ("optimal_pla", "#1b9e77", "Optimal PLA")):
            r = next((x for x in results if x["dock"] == dock and x["scenario"] == sc and x["trace"]), None)
            if not r:
                continue
            ts = [p["t"] for p in r["trace"]]
            dys = [p["dy"] * 1000.0 for p in r["trace"]]
            sps = [p["spread"] for p in r["trace"]]
            axes[0, col].plot(ts, dys, color=color, lw=2.0, label=lbl)
            axes[1, col].plot(ts, sps, color=color, lw=2.0, label=lbl)
        axes[0, col].axhline(0, color="#666", ls="--", lw=0.8)
        axes[0, col].set_title(ttl, fontsize=10, fontweight="bold")
        axes[0, col].set_ylabel("dy_dock (mm)" if col == 0 else "")
        axes[0, col].grid(alpha=0.25)
        axes[1, col].set_ylabel("PWM spread (µs)" if col == 0 else "")
        axes[1, col].set_xlabel("Time (s)")
        axes[1, col].grid(alpha=0.25)
    axes[0, 0].legend(frameon=False, fontsize=9)
    plt.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    CAP_DIR.mkdir(parents=True, exist_ok=True)
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    if TMP_ROOT.exists():
        shutil.rmtree(TMP_ROOT, ignore_errors=True)
    TMP_ROOT.mkdir(parents=True, exist_ok=True)

    scenarios = ["oblique_aruco_mission", "dy40_cut004", "dy40_yaw10_cut004", "dy40_nocut"]
    results: list[dict[str, Any]] = []
    ov_done = False
    for dock in ("baseline_pla", "optimal_pla"):
        for sc in scenarios:
            print(f"[RUN] dock={dock} scenario={sc}")
            do_ov = (not ov_done) and (dock == "optimal_pla")
            if dock == "baseline_pla" and sc == "oblique_aruco_mission" and not ov_done:
                do_ov = False
            r = run_single_flight(dock, sc, capture_overview=do_ov)
            if do_ov:
                ov_done = True
            results.append(r)

    summary = {"mass_kg": 1.800, "dock_pose_enu": [3.20, 1.40, 0.0, 0, 0, 30.0], "results": results}
    REPORT_JSON.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    plot_sitl_side_by_side(results, FIG_DIR / "fig_1p8kg_sitl_side_by_side.png")
    shutil.rmtree(TMP_ROOT, ignore_errors=True)
    print(f"[PASS] Saved {REPORT_JSON}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

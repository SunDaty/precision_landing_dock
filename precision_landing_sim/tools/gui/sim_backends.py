#!/usr/bin/env python3
"""Isolated Gazebo Harmonic 8.15.0 & OpenCV ArUco Backends for the Verification GUI.

Important Qt5 / OpenCV safety:
  Capture `ORIG_ENV` BEFORE importing `cv2` so neither PyQt5 nor Gazebo GUI
  ever inherits OpenCV's bundled Qt xcb plugin path.
"""

from __future__ import annotations

import copy
import math
import os
import re
import shutil
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import yaml

# Snapshot clean environment BEFORE importing cv2 / precision_landing_core.
ORIG_ENV = os.environ.copy()

import sys

_CORE_SRC = Path(__file__).resolve().parents[3] / "precision_landing_core/src"
if str(_CORE_SRC) not in sys.path:
    sys.path.insert(0, str(_CORE_SRC))

import cv2
import numpy as np
from pymavlink import mavutil

from precision_landing_core.config_loader import (
    ArucoTagConfig,
    CameraConfig,
    DockArucoConfig,
)
from precision_landing_core.transforms import (
    flu_to_landing_target_frd,
    quat_to_rpy_deg,
    rpy_deg_to_quat,
    rpy_to_rot,
)
from precision_landing_core.vision.aruco_estimator import ArucoPoseEstimator
from precision_landing_core.vision.hud import (
    TIER_COLORS_BGR,
    crop_tag_or_center_zoom,
    render_aruco_hud,
)

import gz.transport13 as gzt
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.double_pb2 import Double
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.msgs10.float_v_pb2 import Float_V
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_control_pb2 import WorldControl

from .model_registry import (
    MODELS_DIR,
    SIM_ROOT,
    ModelSpec,
    _is_floor_col,
    _is_wing_or_wall_col,
)
from .skin_manager import apply_dock_logos, apply_drone_skin_and_logos


LOCAL_PLUGIN_DIR = SIM_ROOT / "plugins/build"
ARDUPILOT_PLUGIN_DIR = Path("/home/nxd/ardupilot_gazebo/build")
ARDUCOPTER_BIN = Path("/home/nxd/ardupilot/build/sitl/bin/arducopter")
PARAM_DEFAULTS = (
    "/home/nxd/ardupilot/Tools/autotest/default_params/copter.parm,"
    "/home/nxd/ardupilot/Tools/autotest/default_params/gazebo-iris.parm"
)
GUI_TMP_TAB1 = Path("/tmp/xb_gui_tab1")
GUI_TMP_TAB2 = Path("/tmp/xb_gui_tab2")
SITL_TMP_I2 = Path("/tmp/xb_gui_sitl_I2")
FORCE_DISARM_MAGIC = 21196
MAV_SYS_STATUS_PREARM_CHECK = 0x10000000


def sanitize_qt_env_in_process() -> None:
    """Remove OpenCV's bundled Qt paths from current process before QApplication."""
    os.environ.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
    os.environ.pop("QT_QPA_FONTDIR", None)
    qp = os.environ.get("QT_PLUGIN_PATH", "")
    if qp:
        cleaned = [p for p in qp.split(":") if p and "cv2" not in p]
        if cleaned:
            os.environ["QT_PLUGIN_PATH"] = ":".join(cleaned)
        else:
            os.environ.pop("QT_PLUGIN_PATH", None)


def make_clean_gz_env(
    partition: str,
    extra_model_dirs: list[Path] | None = None,
    ge_flags: dict[str, str] | None = None,
) -> dict[str, str]:
    env = ORIG_ENV.copy()
    env.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
    env.pop("QT_QPA_FONTDIR", None)
    qp = env.get("QT_PLUGIN_PATH", "")
    if qp:
        cleaned = [p for p in qp.split(":") if p and "cv2" not in p]
        if cleaned:
            env["QT_PLUGIN_PATH"] = ":".join(cleaned)
        else:
            env.pop("QT_PLUGIN_PATH", None)

    res_parts = [str(p) for p in (extra_model_dirs or [])] + [str(MODELS_DIR)]
    if env.get("GZ_SIM_RESOURCE_PATH"):
        res_parts.append(env["GZ_SIM_RESOURCE_PATH"])
    env["GZ_SIM_RESOURCE_PATH"] = ":".join(res_parts)

    plug_parts = [str(LOCAL_PLUGIN_DIR), str(ARDUPILOT_PLUGIN_DIR)]
    if env.get("GZ_SIM_SYSTEM_PLUGIN_PATH"):
        plug_parts.append(env["GZ_SIM_SYSTEM_PLUGIN_PATH"])
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = ":".join(plug_parts)
    env["GZ_PARTITION"] = partition

    if ge_flags:
        for k, v in ge_flags.items():
            env[k] = str(v)
    return env


def kill_proc_group(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGTERM)
        try:
            proc.wait(timeout=3.5)
        except subprocess.TimeoutExpired:
            os.killpg(pgid, signal.SIGKILL)
            proc.wait(timeout=2.5)
    except Exception:
        pass


# =============================================================================
# Tab 1: Dock Contact Mechanics + Rotor Ground Effect Backend
# =============================================================================

@dataclass
class DockTrialConfig:
    drone: ModelSpec
    dock: ModelSpec
    mode: str = "passive_drop"  # "passive_drop" | "rotor_spin_ge" | "sitl_closed_loop"
    dy_mm: float = 45.0
    dx_mm: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    mu_wing: float = 0.22
    mu_floor: float = 0.22
    restitution: float = 0.05
    h_drop_m: float = 1.00
    vz_mps: float = -0.25
    h_cut_m: float = 0.04
    ge_enabled: bool = True
    ge_preset: str = "nominal"  # "off" | "nominal" | "strong"
    ge_ige: bool = True
    ge_recirc: bool = True
    ge_turb: bool = True
    ge_seed: int = 42
    sim_duration_s: float = 4.0
    open_gz_gui: bool = False
    skin_id: str = "default"
    show_logos: bool = True
    enable_hud_preview: bool = True


@dataclass
class DockTrialResult:
    outcome: str
    sim_time_s: float
    x_f_m: float
    y_f_m: float
    z_f_m: float
    roll_f_deg: float
    pitch_f_deg: float
    yaw_f_deg: float
    shift_y_mm: float
    min_gimbal_clr_mm: float
    min_prop_clr_mm: float
    peak_fz_ige_n: float = 0.0
    peak_tau_rec_nm: float = 0.0
    max_omega_rad_s: float = 0.0
    pre_cut_pwm_spread: int = 0
    post_cut_pwm_spread: int = 0
    error_msg: str = ""
    trajectory: list[tuple[float, float, float, float, float, float, float]] = field(default_factory=list)


def _patch_dock_sdf(
    dock: ModelSpec,
    out_dir: Path,
    mu_wing: float,
    mu_floor: float,
    restitution: float,
    model_name: str = "gui_dock",
    show_logos: bool = True,
) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(dock.sdf_path)
    root = tree.getroot()
    m_el = root.find("model")
    if m_el is None:
        raise RuntimeError(f"Invalid dock SDF: {dock.sdf_path}")
    m_el.attrib["name"] = model_name

    for col in m_el.findall(".//collision"):
        cname = col.attrib.get("name", "")
        surf = col.find("surface")
        if surf is None:
            surf = ET.SubElement(col, "surface")
        bounce = surf.find("bounce")
        if bounce is None:
            bounce = ET.SubElement(surf, "bounce")
        rc = bounce.find("restitution_coefficient")
        if rc is None:
            rc = ET.SubElement(bounce, "restitution_coefficient")
        rc.text = f"{restitution:.3f}"

        target_mu = mu_wing if _is_wing_or_wall_col(cname) else mu_floor
        fric = surf.find("friction")
        if fric is None:
            fric = ET.SubElement(surf, "friction")
        ode = fric.find("ode")
        if ode is None:
            ode = ET.SubElement(fric, "ode")
        for tag in ("mu", "mu2"):
            el = ode.find(tag)
            if el is None:
                el = ET.SubElement(ode, tag)
            el.text = f"{target_mu:.3f}"

    apply_dock_logos(m_el, dock, show_logos=show_logos)

    sdf_out = out_dir / "model.sdf"
    tree.write(sdf_out, encoding="utf-8", xml_declaration=True)
    (out_dir / "model.config").write_text(
        f'<?xml version="1.0"?><model><name>{model_name}</name><version>1.0</version>'
        f'<sdf version="1.9">model.sdf</sdf></model>\n',
        encoding="utf-8",
    )
    return sdf_out


def _patch_drone_sdf_for_tab1(
    drone: ModelSpec,
    out_dir: Path,
    mode: str,
    dock_model_name: str,
    ge_cfg: dict[str, Any],
    model_name: str = "gui_drone",
    sitl_port: int = 9022,
    enable_camera: bool = False,
    skin_id: str = "default",
    show_logos: bool = True,
) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(drone.sdf_path)
    root = tree.getroot()
    m_el = root.find("model")
    if m_el is None:
        raise RuntimeError(f"Invalid drone SDF: {drone.sdf_path}")
    m_el.attrib["name"] = model_name

    # Disable camera/navsat sensors in Tab 1 for crisp speed unless user wants GUI
    for s in m_el.findall(".//sensor"):
        stype = s.attrib.get("type", "").lower()
        if stype == "camera":
            ao = s.find("always_on")
            if ao is None:
                ao = ET.SubElement(s, "always_on")
            if enable_camera:
                ao.text = "true"
                ur = s.find("update_rate")
                if ur is None:
                    ur = ET.SubElement(s, "update_rate")
                ur.text = "8"
            else:
                ao.text = "false"
        if mode != "sitl_closed_loop" and stype in ("imu", "navsat"):
            ao = s.find("always_on")
            if ao is not None:
                ao.text = "false"

    # Configure plugins by mode
    for pl in list(m_el.findall("plugin")):
        fn = (pl.attrib.get("filename") or "").lower()
        nm = (pl.attrib.get("name") or "").lower()
        is_ap = "ardupilot" in fn or "ardupilot" in nm
        is_ge = "rotorgroundeffect" in fn or "rotorgroundeffect" in nm
        is_ld = "lift-drag" in fn or "liftdrag" in nm
        is_ajf = "apply-joint-force" in fn or "applyjointforce" in nm

        if mode == "passive_drop":
            if is_ap or is_ge or is_ld or is_ajf:
                m_el.remove(pl)
        elif mode == "rotor_spin_ge":
            if is_ap or is_ajf:
                m_el.remove(pl)
            elif is_ge:
                _retarget_ge_plugin(pl, dock_model_name, ge_cfg)
        elif mode == "sitl_closed_loop":
            if is_ap:
                port_el = pl.find("fdm_port_in")
                if port_el is not None:
                    port_el.text = str(sitl_port)
            elif is_ge:
                _retarget_ge_plugin(pl, dock_model_name, ge_cfg)

    # Lock rotor joints in passive_drop so they don't flop loosely
    if mode == "passive_drop":
        for j in m_el.findall("joint"):
            if j.attrib.get("type") == "revolute" and "rotor" in j.attrib.get("name", "").lower():
                lim = j.find("axis/limit")
                if lim is not None:
                    lo, hi = lim.find("lower"), lim.find("upper")
                    if lo is not None:
                        lo.text = "0"
                    if hi is not None:
                        hi.text = "0"

    # Add JointController velocity drivers for rotor_spin_ge mode
    if mode == "rotor_spin_ge":
        for idx, jname in enumerate(drone.rotor_joints or ["rotor_0_joint", "rotor_1_joint", "rotor_2_joint", "rotor_3_joint"]):
            spin_sign = 1.0 if idx in (0, 1) else -1.0
            jc = ET.SubElement(
                m_el,
                "plugin",
                {"filename": "gz-sim-joint-controller-system", "name": "gz::sim::systems::JointController"},
            )
            ET.SubElement(jc, "joint_name").text = jname
            ET.SubElement(jc, "use_force_commands").text = "true"
            ET.SubElement(jc, "initial_velocity").text = f"{spin_sign * 340.0:.1f}"
            ET.SubElement(jc, "topic").text = f"/gui/rotor/{idx}/cmd_vel"
            ET.SubElement(jc, "p_gain").text = "0.02"
            ET.SubElement(jc, "i_gain").text = "0.005"
            ET.SubElement(jc, "cmd_max").text = "4.0"
            ET.SubElement(jc, "cmd_min").text = "-4.0"

    apply_drone_skin_and_logos(m_el, drone, skin_id=skin_id, show_logos=show_logos)

    sdf_out = out_dir / "model.sdf"
    tree.write(sdf_out, encoding="utf-8", xml_declaration=True)
    (out_dir / "model.config").write_text(
        f'<?xml version="1.0"?><model><name>{model_name}</name><version>1.0</version>'
        f'<sdf version="1.9">model.sdf</sdf></model>\n',
        encoding="utf-8",
    )
    return sdf_out


def _retarget_ge_plugin(pl: ET.Element, dock_model_name: str, ge_cfg: dict[str, Any]) -> None:
    def _set(tag: str, val: str) -> None:
        el = pl.find(tag)
        if el is None:
            el = ET.SubElement(pl, tag)
        el.text = val

    _set("dock_model_name", dock_model_name)
    _set("dock_pose", "0 0 0 0 0 0")
    _set("enabled", "true" if ge_cfg.get("enabled", True) else "false")
    _set("preset", str(ge_cfg.get("preset", "nominal")))
    _set("enable_ige", "true" if ge_cfg.get("ige", True) else "false")
    _set("enable_recirc", "true" if ge_cfg.get("recirc", True) else "false")
    _set("enable_turb", "true" if ge_cfg.get("turb", True) else "false")
    _set("seed", str(int(ge_cfg.get("seed", 42))))


def _make_gui_block(
    camera_pose: str,
    start_paused: bool,
    include_stats: bool = True,
    camera_topic: str | None = None,
    camera_title: str = "Drone 2K Camera",
    topic_picker: bool = False,
) -> str:
    paused_str = "true" if start_paused else "false"
    stats_block = ""
    if include_stats:
        stats_block = """      <plugin filename="WorldStats" name="World stats">
        <gz-gui><title>World stats</title><property type="bool" key="showTitleBar">false</property>
        <property type="bool" key="resizable">false</property>
        <property type="double" key="height">110</property><property type="double" key="width">290</property>
        <property type="double" key="z">1</property>
        <property type="string" key="state">floating</property>
        <anchors target="3D View"><line own="right" target="right"/><line own="bottom" target="bottom"/></anchors>
        </gz-gui>
        <sim_time>true</sim_time><real_time>true</real_time><real_time_factor>true</real_time_factor>
        <iterations>true</iterations>
      </plugin>
"""
    cam_block = ""
    if camera_topic:
        picker_str = "true" if topic_picker else "false"
        cam_block = f"""      <plugin filename="ImageDisplay" name="Image Display">
        <gz-gui>
          <title>{camera_title}</title>
          <property key="state" type="string">docked</property>
        </gz-gui>
        <topic>{camera_topic}</topic>
        <topic_picker>{picker_str}</topic_picker>
      </plugin>
"""
    return f"""    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property>
        <property type="string" key="state">docked</property></gz-gui>
        <engine>ogre2</engine><scene>scene</scene>
        <ambient_light>0.5 0.5 0.5</ambient_light>
        <background_color>0.88 0.90 0.93</background_color>
        <camera_pose>{camera_pose}</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager">
        <gz-gui><property key="resizable" type="bool">false</property>
        <property key="width" type="double">5</property><property key="height" type="double">5</property>
        <property key="state" type="string">floating</property>
        <property key="showTitleBar" type="bool">false</property></gz-gui>
      </plugin>
      <plugin filename="InteractiveViewControl" name="Interactive view control">
        <gz-gui><property key="resizable" type="bool">false</property>
        <property key="width" type="double">5</property><property key="height" type="double">5</property>
        <property key="state" type="string">floating</property>
        <property key="showTitleBar" type="bool">false</property></gz-gui>
      </plugin>
      <plugin filename="CameraTracking" name="Camera Tracking">
        <gz-gui><property key="resizable" type="bool">false</property>
        <property key="width" type="double">5</property><property key="height" type="double">5</property>
        <property key="state" type="string">floating</property>
        <property key="showTitleBar" type="bool">false</property></gz-gui>
      </plugin>
      <plugin filename="WorldControl" name="World control">
        <gz-gui><title>World control</title><property type="bool" key="showTitleBar">false</property>
        <property type="bool" key="resizable">false</property>
        <property type="double" key="height">72</property><property type="double" key="z">1</property>
        <property type="string" key="state">floating</property>
        <anchors target="3D View"><line own="left" target="left"/><line own="bottom" target="bottom"/></anchors>
        </gz-gui>
        <play_pause>true</play_pause><step>true</step><start_paused>{paused_str}</start_paused>
      </plugin>
{stats_block}{cam_block}    </gui>
"""


def _is_tcp_port_listening(port: int) -> bool:
    """Check /proc/net/tcp{,6} for TCP_LISTEN without touching the socket (safe for SITL SERIAL0)."""
    hex_suffix = f":{port:04X}"
    for proc_path in ("/proc/net/tcp", "/proc/net/tcp6"):
        p = Path(proc_path)
        if not p.is_file():
            continue
        try:
            for line in p.read_text(encoding="utf-8", errors="ignore").splitlines()[1:]:
                parts = line.split()
                if len(parts) >= 4 and parts[1].endswith(hex_suffix) and parts[3] == "0A":
                    return True
        except Exception:
            continue
    return False


def wait_sim_ports_free(
    tcp_ports: tuple[int, ...] = (5780,),
    udp_ports: tuple[int, ...] = (9022, 14560),
    timeout_s: float = 5.0,
) -> bool:
    """Wait passively until simulation TCP/UDP sockets are released between batch trials."""
    tcp_hex = tuple(f":{p:04X}" for p in tcp_ports)
    udp_hex = tuple(f":{p:04X}" for p in udp_ports)

    def _ports_busy() -> bool:
        for proc_path in ("/proc/net/tcp", "/proc/net/tcp6"):
            p = Path(proc_path)
            if not p.is_file():
                continue
            try:
                for line in p.read_text(encoding="utf-8", errors="ignore").splitlines()[1:]:
                    parts = line.split()
                    # Check LISTEN (0A) or ESTABLISHED (01); ignore TIME_WAIT (06)
                    if len(parts) >= 4 and parts[3] in ("0A", "01") and any(parts[1].endswith(h) for h in tcp_hex):
                        return True
            except Exception:
                continue
        for proc_path in ("/proc/net/udp", "/proc/net/udp6"):
            p = Path(proc_path)
            if not p.is_file():
                continue
            try:
                for line in p.read_text(encoding="utf-8", errors="ignore").splitlines()[1:]:
                    parts = line.split()
                    if len(parts) >= 4 and any(parts[1].endswith(h) for h in udp_hex):
                        return True
            except Exception:
                continue
        return False

    deadline = time.time() + max(0.2, timeout_s)
    while time.time() < deadline:
        if not _ports_busy():
            return True
        time.sleep(0.10)
    return not _ports_busy()


def _is_gazebo_x11_window_viewable(env: dict[str, str]) -> bool:
    """Return True when Gazebo Sim's X11 window is mapped & viewable on DISPLAY."""
    if not shutil.which("xwininfo"):
        return True
    try:
        tree = subprocess.run(
            ["xwininfo", "-root", "-tree"],
            env=env, capture_output=True, text=True, timeout=1.5,
        )
        if tree.returncode != 0:
            return False
        for line in tree.stdout.splitlines():
            low = line.lower()
            if "gz-sim-gui" in low or "gazebo sim" in low:
                wid = line.strip().split()[0]
                if wid.startswith("0x"):
                    info = subprocess.run(
                        ["xwininfo", "-id", wid],
                        env=env, capture_output=True, text=True, timeout=1.5,
                    )
                    if "IsViewable" in info.stdout:
                        return True
    except Exception:
        return False
    return False


def _set_world_paused(
    node: gzt.Node,
    world_name: str,
    paused: bool,
    retries: int = 5,
    env: dict[str, str] | None = None,
) -> bool:
    wc = WorldControl()
    wc.pause = paused
    svc = f"/world/{world_name}/control"
    for attempt in range(min(retries, 2)):
        ok, rep = node.request(svc, wc, WorldControl, Boolean, 1500)
        if ok and rep.data:
            return True
        if attempt + 1 < min(retries, 2):
            time.sleep(0.2)
    if env is not None:
        try:
            cp = subprocess.run(
                [
                    "gz", "service", "-s", svc,
                    "--reqtype", "gz.msgs.WorldControl",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "2500",
                    "--req", f"pause: {'true' if paused else 'false'}",
                ],
                env=env,
                capture_output=True,
                text=True,
                timeout=5,
            )
            return cp.returncode == 0 and "true" in cp.stdout.lower()
        except Exception:
            return False
    return False


def build_tab1_world(cfg: DockTrialConfig, world_name: str = "gui_dock_mechanics") -> tuple[Path, dict[str, str]]:
    if GUI_TMP_TAB1.exists():
        shutil.rmtree(GUI_TMP_TAB1, ignore_errors=True)
    GUI_TMP_TAB1.mkdir(parents=True, exist_ok=True)

    dock_dir = GUI_TMP_TAB1 / "gui_dock"
    drone_dir = GUI_TMP_TAB1 / "gui_drone"
    _patch_dock_sdf(
        cfg.dock, dock_dir, cfg.mu_wing, cfg.mu_floor, cfg.restitution,
        model_name="gui_dock", show_logos=cfg.show_logos,
    )

    ge_preset = cfg.ge_preset if cfg.ge_enabled else "off"
    ge_cfg = {
        "enabled": cfg.ge_enabled and ge_preset != "off",
        "preset": ge_preset,
        "ige": cfg.ge_ige,
        "recirc": cfg.ge_recirc,
        "turb": cfg.ge_turb,
        "seed": cfg.ge_seed,
    }
    _patch_drone_sdf_for_tab1(
        cfg.drone,
        drone_dir,
        mode=cfg.mode,
        dock_model_name="gui_dock",
        ge_cfg=ge_cfg,
        model_name="gui_drone",
        sitl_port=9022,
        enable_camera=cfg.open_gz_gui,
        skin_id=cfg.skin_id,
        show_logos=cfg.show_logos,
    )

    spawn_x = cfg.dx_mm / 1000.0
    spawn_y = cfg.dy_mm / 1000.0
    spawn_z = cfg.dock.floor_z_m + max(0.03, cfg.h_drop_m)
    if cfg.mode == "sitl_closed_loop":
        spawn_x, spawn_y, spawn_z = 0.0, 0.0, cfg.dock.floor_z_m + 0.005

    rr = math.radians(cfg.roll_deg) if cfg.mode != "sitl_closed_loop" else 0.0
    pp = math.radians(cfg.pitch_deg) if cfg.mode != "sitl_closed_loop" else 0.0
    yy = math.radians(cfg.yaw_deg) if cfg.mode != "sitl_closed_loop" else 0.0

    rtf = "1.0" if (cfg.open_gz_gui or cfg.mode == "sitl_closed_loop") else "0"
    extra_plugins = ""
    if cfg.open_gz_gui or cfg.mode == "sitl_closed_loop":
        extra_plugins += (
            '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
            '<render_engine>ogre2</render_engine></plugin>\n'
        )
    if cfg.mode == "sitl_closed_loop":
        extra_plugins += (
            '    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>\n'
            '    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>\n'
        )
    if cfg.mode == "passive_drop":
        extra_plugins += (
            '    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench"/>\n'
        )

    gui_block = ""
    if cfg.open_gz_gui:
        if cfg.mode == "sitl_closed_loop" or cfg.h_drop_m >= 0.45:
            h_ref = max(cfg.h_drop_m, 1.0)
            z_mid = 0.45 * h_ref
            d_xy = max(1.45, 0.95 + 0.55 * h_ref)
            cam_z = max(1.05, 0.55 + 0.55 * h_ref)
            pitch = math.atan2(cam_z - z_mid, math.hypot(d_xy, d_xy))
            cam_pose = f"{d_xy:.2f} {-d_xy:.2f} {cam_z:.2f} 0 {pitch:.3f} 2.356"
        else:
            cam_pose = "0.80 -0.80 0.52 0 0.400 2.356"
        gui_block = _make_gui_block(
            cam_pose,
            start_paused=True,
            include_stats=True,
            camera_topic=cfg.drone.camera_topic,
        )

    world_sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="1ms" type="ignore">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>{rtf}</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
{extra_plugins}    <scene>
      <ambient>0.72 0.74 0.78 1</ambient>
      <background>0.88 0.90 0.93 1</background>
      <shadows>true</shadows>
    </scene>
    <spherical_coordinates>
      <latitude_deg>-35.363262</latitude_deg>
      <longitude_deg>149.165237</longitude_deg>
      <elevation>584</elevation>
      <heading_deg>0</heading_deg>
      <surface_model>EARTH_WGS84</surface_model>
    </spherical_coordinates>
{gui_block}    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.92 0.92 0.90 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.45 0.25 -0.86</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material>
            <ambient>0.78 0.80 0.82 1</ambient>
            <diffuse>0.82 0.84 0.86 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
    <include><uri>model://gui_dock</uri><pose>0 0 0 0 0 0</pose></include>
    <include><uri>model://gui_drone</uri><pose>{spawn_x:.5f} {spawn_y:.5f} {spawn_z:.5f} {rr:.6f} {pp:.6f} {yy:.6f}</pose></include>
  </world>
</sdf>
"""
    world_path = GUI_TMP_TAB1 / f"{world_name}.sdf"
    world_path.write_text(world_sdf, encoding="utf-8")

    ge_env = {
        "XB_GROUND_EFFECT": ge_preset,
        "XB_GE_IGE": "1" if cfg.ge_ige else "0",
        "XB_GE_RECIRC": "1" if cfg.ge_recirc else "0",
        "XB_GE_TURB": "1" if cfg.ge_turb else "0",
        "XB_GE_SEED": str(int(cfg.ge_seed)),
    }
    return world_path, ge_env


def evaluate_clearances(
    drone: ModelSpec,
    dock: ModelSpec,
    x: float,
    y: float,
    z: float,
    roll_deg: float,
    pitch_deg: float,
    yaw_deg: float,
) -> tuple[float, float]:
    """Return (min_gimbal_clr_mm, min_prop_clr_mm) relative to dock floor/corner decks."""
    R = rpy_to_rot(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg))
    t = np.array([x, y, z], dtype=np.float64)

    # Gimbal bottom front/rear corners
    gx_f, gz_b = drone.gimbal_front_x_m, drone.gimbal_bottom_z_m
    gx_r = max(0.0, gx_f - 0.053)
    gimbal_pts = [
        np.array([gx_f, 0.032, gz_b]),
        np.array([gx_f, -0.032, gz_b]),
        np.array([gx_r, 0.032, gz_b]),
        np.array([gx_r, -0.032, gz_b]),
    ]
    # Check against dock floor (or relief tray ~0.005 if optimal & x>=0.082)
    min_g = 999.0
    for p in gimbal_pts:
        pw = t + R @ p
        ref_z = 0.005 if ("optimal" in dock.name.lower() and pw[0] >= 0.082 and abs(pw[1]) <= 0.043) else dock.floor_z_m
        min_g = min(min_g, (pw[2] - ref_z) * 1000.0)

    # 12" prop outer tips vs ground (Z=0) and dock corner decks (|Y|>=0.158, Z=dock_top_z_m or deck Z)
    deck_z = 0.08036 if "optimal" in dock.name.lower() else 0.099
    min_p = 999.0
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            hc = np.array([sx * drone.prop_y_m, sy * drone.prop_y_m, drone.prop_z_m])
            for ang in (0.0, math.pi * 0.25, math.pi * 0.5, math.pi * 0.75, math.pi, math.pi * 1.25, math.pi * 1.5, math.pi * 1.75):
                pt = hc + np.array([drone.prop_radius_m * math.cos(ang), drone.prop_radius_m * math.sin(ang), 0.0])
                pw = t + R @ pt
                ref_z = deck_z if (abs(pw[1]) >= 0.165 and abs(pw[0]) <= 0.22) else 0.0
                min_p = min(min_p, (pw[2] - ref_z) * 1000.0)
    return float(min_g), float(min_p)


def classify_outcome(
    dock: ModelSpec,
    x_f: float,
    y_f: float,
    z_f: float,
    roll_f: float,
    pitch_f: float,
    yaw_f: float,
    min_gimbal_clr_mm: float,
    min_prop_clr_mm: float,
) -> str:
    if abs(y_f) > dock.dock_bbox_y_half_m or abs(x_f) > 0.265:
        return "MISSED_OR_BOUNCED_OUT"
    if abs(roll_f) > 25.0 or abs(pitch_f) > 25.0 or min_prop_clr_mm < 0.0:
        return "TIPPED_OR_PROP_STRIKE"
    if min_gimbal_clr_mm < 0.0:
        return "GIMBAL_STRIKE_RISK"
    tol_y = 0.014 if dock.slot_width_m >= 0.084 else 0.008
    if abs(y_f) <= tol_y and abs(x_f) <= 0.060 and abs(roll_f) <= 3.5 and abs(pitch_f) <= 3.5 and abs(yaw_f) <= 10.0 and z_f <= dock.floor_z_m + 0.008:
        return "SUCCESS_CENTERED"
    return "WEDGED_WALL"


class DockMechanicsRunner:
    """Runs one isolated Tab 1 trial and streams pose + ground-effect callbacks."""

    def __init__(self) -> None:
        self._stop_evt = threading.Event()
        self._release_evt = threading.Event()
        self._proc_lock = threading.Lock()
        self._gz_proc: subprocess.Popen | None = None
        self._sitl_proc: subprocess.Popen | None = None

    def release_now(self) -> None:
        self._release_evt.set()

    def has_active_gz(self) -> bool:
        with self._proc_lock:
            return self._gz_proc is not None and self._gz_proc.poll() is None

    def stop(self) -> None:
        self._stop_evt.set()
        with self._proc_lock:
            sitl_proc = self._sitl_proc
            gz_proc = self._gz_proc
            self._sitl_proc = None
            self._gz_proc = None
        kill_proc_group(sitl_proc)
        kill_proc_group(gz_proc)

    def run(
        self,
        cfg: DockTrialConfig,
        on_sample: Callable[[dict[str, Any]], None] | None = None,
        on_status: Callable[[str], None] | None = None,
        on_ready_to_release: Callable[[bool], None] | None = None,
    ) -> DockTrialResult:
        t_run_start = time.time()
        # Close any leftover kept-open Gazebo / SITL window from a prior run.
        self.stop()
        self._stop_evt.clear()
        self._release_evt.clear()
        world_name = "gui_dock_mechanics"
        partition = f"xb_gui_t1_{os.getpid()}_{int(time.time() * 1000) % 1000000}"

        if on_status:
            on_status(f"Đang tạo SDF ({cfg.mode}, {cfg.dock.name}, μ_wing={cfg.mu_wing:.2f})...")
        world_path, ge_env = build_tab1_world(cfg, world_name=world_name)
        env = make_clean_gz_env(partition=partition, extra_model_dirs=[GUI_TMP_TAB1], ge_flags=ge_env)

        gz_log = Path("/tmp/xb_gui_t1_gz.log")
        sitl_log = Path("/tmp/xb_gui_t1_sitl.log")
        # Start paused (no -r) when 3D GUI is enabled so physics waits until the window opens.
        gz_cmd = ["gz", "sim", str(world_path)] if cfg.open_gz_gui else ["gz", "sim", "-s", "-r", str(world_path)]

        lock = threading.Lock()
        pose_samples: list[tuple[float, float, float, float, float, float, float]] = []
        latest_ge: list[float] = []
        gui_cam_seen = [False]
        peak_fz_ige = 0.0
        peak_tau_rec = 0.0
        max_omega = 0.0
        pre_cut_spread = 0
        post_cut_spread = 0

        # Ensure gz.transport binds the isolated partition via NodeOptions.
        opts = gzt.NodeOptions()
        opts.partition = partition
        node = gzt.Node(opts)

        def _on_pose(msg: Pose_V) -> None:
            t_s = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            for p in msg.pose:
                if p.name == "gui_drone":
                    r, pch, yw = quat_to_rpy_deg(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                    with lock:
                        pose_samples.append((t_s, p.position.x, p.position.y, p.position.z, r, pch, yw))

        def _on_ge(msg: Float_V) -> None:
            nonlocal peak_fz_ige, peak_tau_rec, max_omega
            vals = [float(v) for v in msg.data]
            if len(vals) >= 14:
                with lock:
                    latest_ge[:] = vals
                    peak_fz_ige = max(peak_fz_ige, abs(vals[5]))
                    peak_tau_rec = max(peak_tau_rec, abs(vals[8]))
                    max_omega = max(max_omega, abs(vals[13]))

        def _on_gui_cam(_msg: Pose) -> None:
            gui_cam_seen[0] = True

        node.subscribe(Pose_V, f"/world/{world_name}/dynamic_pose/info", _on_pose)
        node.subscribe(Float_V, cfg.drone.ge_telemetry_topic, _on_ge)
        if cfg.open_gz_gui:
            node.subscribe(Pose, "/gui/camera/pose", _on_gui_cam)

        rotor_pubs = [node.advertise(f"/gui/rotor/{i}/cmd_vel", Double) for i in range(4)]
        wrench_pub = node.advertise(f"/world/{world_name}/wrench", EntityWrench)

        mav = None
        trial_succeeded = False
        try:
            if on_status:
                if cfg.open_gz_gui:
                    on_status("Đang mở cửa sổ Gazebo 3D — đợi hiển thị cảnh trước khi chạy...")
                else:
                    on_status(f"Khởi chạy Gazebo ({partition})...")
            with gz_log.open("w", encoding="utf-8") as gz_f:
                gz_proc = subprocess.Popen(
                    gz_cmd, env=env, stdout=gz_f, stderr=subprocess.STDOUT, start_new_session=True
                )
            with self._proc_lock:
                self._gz_proc = gz_proc

            if cfg.open_gz_gui:
                ctrl_svc = f"/world/{world_name}/control"
                scene_svc = f"/world/{world_name}/scene/info"
                t_wait = time.time() + 25.0
                gui_ready = False
                while time.time() < t_wait and not self._stop_evt.is_set():
                    if gz_proc.poll() is not None:
                        raise RuntimeError(f"Gazebo thoát sớm (rc={gz_proc.returncode}). Xem {gz_log}")
                    svcs = node.service_list()
                    tops = node.topic_list()
                    if (
                        ctrl_svc in svcs
                        and scene_svc in svcs
                        and "/gui/camera/view_control" in svcs
                        and "/gui/follow" in svcs
                        and (gui_cam_seen[0] or "/gui/camera/pose" in tops)
                    ):
                        gui_ready = True
                        break
                    time.sleep(0.05)

                if self._stop_evt.is_set():
                    return DockTrialResult("STOPPED", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg="Đã dừng bởi người dùng.")
                if not gui_ready:
                    raise TimeoutError(f"Hết thời gian chờ cửa sổ Gazebo 3D mở. Xem {gz_log}")

                if on_ready_to_release:
                    on_ready_to_release(True)

                # Stage B: Wait until Gazebo's X11 window is actually mapped & viewable on screen.
                if on_status:
                    on_status("Đang chờ cửa sổ Gazebo 3D hiển thị trên màn hình...")
                manual_gz_play = False
                x11_deadline = time.time() + 10.0
                while time.time() < x11_deadline and not self._stop_evt.is_set() and not self._release_evt.is_set():
                    if gz_proc.poll() is not None:
                        raise RuntimeError(f"Gazebo đã đóng trước khi bắt đầu (rc={gz_proc.returncode}). Xem {gz_log}")
                    with lock:
                        if any(s[0] > 0.0 for s in pose_samples):
                            manual_gz_play = True
                            break
                    if _is_gazebo_x11_window_viewable(env):
                        break
                    time.sleep(0.15)
                if self._stop_evt.is_set():
                    return DockTrialResult("STOPPED", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg="Đã dừng bởi người dùng.")

                # Stage C: Guarantee >=16 s from Start and >=10 s after X11 mapping (capped at 22 s)
                # so WSLg finishes painting the 3D window (~13 s) before releasing the drone.
                countdown_end = min(t_run_start + 22.0, max(t_run_start + 16.0, time.time() + 10.0))
                last_sec = -1
                while (
                    (not manual_gz_play)
                    and time.time() < countdown_end
                    and not self._stop_evt.is_set()
                    and not self._release_evt.is_set()
                ):
                    if gz_proc.poll() is not None:
                        raise RuntimeError(f"Gazebo đã đóng trước khi bắt đầu (rc={gz_proc.returncode}). Xem {gz_log}")
                    with lock:
                        if any(s[0] > 0.0 for s in pose_samples):
                            manual_gz_play = True
                            break
                    rem_sec = max(1, int(math.ceil(countdown_end - time.time())))
                    if rem_sec != last_sec:
                        last_sec = rem_sec
                        if on_status:
                            on_status(f"Đợi hiển thị Gazebo 3D — tự động thả sau {rem_sec} s (hoặc bấm 'Thả ngay')...")
                    time.sleep(0.05)
                if on_ready_to_release:
                    on_ready_to_release(False)
                if self._stop_evt.is_set():
                    return DockTrialResult("STOPPED", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg="Đã dừng bởi người dùng.")

                if manual_gz_play:
                    if on_status:
                        on_status("Phát hiện nhấn Play trong Gazebo — đang ghi nhận mô phỏng...")
                else:
                    # SceneBroadcaster emits t=0.0 poses while paused — clear before unpausing.
                    with lock:
                        pose_samples.clear()

                    if on_status:
                        on_status("Bắt đầu thả mô phỏng...")
                    if not _set_world_paused(node, world_name, paused=False, env=env):
                        raise RuntimeError("Không gửi được lệnh Play tới Gazebo (/world/.../control).")

                    # In non-SITL modes wait until physics actually advances past t=0.0.
                    # (In sitl_closed_loop, ArduPilotPlugin lockstep holds t=0.0 until SITL connects on UDP 9022.)
                    if cfg.mode != "sitl_closed_loop":
                        t_adv = time.time() + 6.0
                        while time.time() < t_adv and not self._stop_evt.is_set():
                            if gz_proc.poll() is not None:
                                raise RuntimeError(f"Gazebo thoát sớm (rc={gz_proc.returncode}). Xem {gz_log}")
                            with lock:
                                if any(s[0] > 0.0 for s in pose_samples):
                                    break
                            time.sleep(0.03)
            else:
                # Wait for first pose sample (headless fast path)
                t_wait = time.time() + 18.0
                while time.time() < t_wait and not self._stop_evt.is_set():
                    if gz_proc.poll() is not None:
                        raise RuntimeError(f"Gazebo thoát sớm (rc={gz_proc.returncode}). Xem {gz_log}")
                    with lock:
                        if pose_samples:
                            break
                    time.sleep(0.05)

            if self._stop_evt.is_set():
                return DockTrialResult("STOPPED", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg="Đã dừng bởi người dùng.")

            # Mode-specific execution
            if cfg.mode == "passive_drop":
                # Optional downward velocity kick using single calibrated impulse
                if abs(cfg.vz_mps) > 0.05:
                    dt_imp = 0.001
                    ew = EntityWrench()
                    ew.entity.name = "gui_drone::base_link"
                    ew.entity.type = ew.entity.LINK
                    ew.wrench.force.z = cfg.drone.total_mass_kg * (cfg.vz_mps / dt_imp) * 0.015
                    for _ in range(3):
                        wrench_pub.publish(ew)
                        time.sleep(0.005)
                sim_target = max(cfg.sim_duration_s, 3.2 + 0.8 * cfg.h_drop_m)
                t_start_wall = time.time()
                last_emit = 0.0
                while not self._stop_evt.is_set() and (time.time() - t_start_wall) < 25.0:
                    with lock:
                        last_p = pose_samples[-1] if pose_samples else None
                        ge_copy = list(latest_ge)
                    if last_p is not None and on_sample and (time.time() - last_emit) >= 0.04:
                        last_emit = time.time()
                        on_sample({"pose": last_p, "ge": ge_copy, "armed": False})
                    if last_p is not None and last_p[0] >= sim_target:
                        break
                    time.sleep(0.03)

            elif cfg.mode == "rotor_spin_ge":
                # Explicitly publish initial rotor velocities so JointController spins up reliably after paused start.
                for idx, pub in enumerate(rotor_pubs):
                    spin_sign = 1.0 if idx in (0, 1) else -1.0
                    d = Double()
                    d.data = spin_sign * 340.0
                    pub.publish(d)
                cut_sent = False
                if on_status:
                    on_status("Đang quay rotor + kích hoạt gió phản lực (cắt tại h_cut)...")
                t_start_wall = time.time()
                last_emit = 0.0
                while not self._stop_evt.is_set() and (time.time() - t_start_wall) < 28.0:
                    with lock:
                        last_p = pose_samples[-1] if pose_samples else None
                        ge_copy = list(latest_ge)
                    if last_p is not None:
                        h_above = last_p[3] - cfg.dock.floor_z_m
                        if (not cut_sent) and h_above <= cfg.h_cut_m:
                            cut_sent = True
                            for pub in rotor_pubs:
                                d = Double()
                                d.data = 0.0
                                pub.publish(d)
                            if on_status:
                                on_status(f"Đã cắt motor tại h = {h_above*1000:.1f} mm — đang ổn định...")
                        if on_sample and (time.time() - last_emit) >= 0.04:
                            last_emit = time.time()
                            on_sample({"pose": last_p, "ge": ge_copy, "armed": not cut_sent})
                        if last_p[0] >= max(cfg.sim_duration_s, 3.5):
                            break
                    time.sleep(0.02)

            elif cfg.mode == "sitl_closed_loop":
                if not ARDUCOPTER_BIN.is_file():
                    raise RuntimeError(f"Không tìm thấy ArduPilot SITL: {ARDUCOPTER_BIN}")
                if SITL_TMP_I2.exists():
                    shutil.rmtree(SITL_TMP_I2, ignore_errors=True)
                SITL_TMP_I2.mkdir(parents=True, exist_ok=True)
                sitl_cmd = [
                    str(ARDUCOPTER_BIN), "-w", "--model", "JSON", "--speedup", "1",
                    "--slave", "0", "--defaults", PARAM_DEFAULTS,
                    "--sim-address=127.0.0.1", "-I2",
                ]
                if on_status:
                    on_status("Khởi chạy ArduPilot SITL -I 2 (cổng 9022/5780)...")
                with sitl_log.open("w", encoding="utf-8") as sitl_f:
                    sitl_proc = subprocess.Popen(
                        sitl_cmd, cwd=str(SITL_TMP_I2), env=ORIG_ENV.copy(),
                        stdout=sitl_f, stderr=subprocess.STDOUT, start_new_session=True,
                    )
                with self._proc_lock:
                    self._sitl_proc = sitl_proc
                # Wait via /proc/net/tcp (no dummy socket connect, which would make SITL exit).
                t_port = time.time() + 25.0
                port_ready = False
                while time.time() < t_port and not self._stop_evt.is_set():
                    if sitl_proc.poll() is not None:
                        raise RuntimeError(f"ArduPilot SITL thoát sớm (rc={sitl_proc.returncode}). Xem {sitl_log}")
                    if _is_tcp_port_listening(5780):
                        port_ready = True
                        break
                    time.sleep(0.10)
                if self._stop_evt.is_set():
                    return DockTrialResult("STOPPED", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg="Đã dừng bởi người dùng.")
                if not port_ready:
                    raise TimeoutError(f"Hết thời gian chờ ArduPilot SITL mở cổng 5780. Xem {sitl_log}")
                time.sleep(0.05)
                mav = mavutil.mavlink_connection("tcp:127.0.0.1:5780", source_system=255)
                mav.wait_heartbeat(timeout=25)
                st = {"mode": "", "armed": False, "servos": [0, 0, 0, 0], "rel_alt": 0.0, "prearm": False}

                def _drain() -> None:
                    while True:
                        m = mav.recv_match(blocking=False)
                        if m is None:
                            break
                        mt = m.get_type()
                        if mt == "HEARTBEAT":
                            st["armed"] = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                            st["mode"] = mavutil.mode_string_v10(m)
                        elif mt == "SYS_STATUS":
                            pres = bool(m.onboard_control_sensors_present & MAV_SYS_STATUS_PREARM_CHECK)
                            hlth = bool(m.onboard_control_sensors_health & MAV_SYS_STATUS_PREARM_CHECK)
                            st["prearm"] = pres and hlth
                        elif mt == "SERVO_OUTPUT_RAW":
                            st["servos"] = [int(m.servo1_raw), int(m.servo2_raw), int(m.servo3_raw), int(m.servo4_raw)]
                        elif mt == "GLOBAL_POSITION_INT":
                            st["rel_alt"] = float(m.relative_alt) / 1000.0

                def _param(k: str, v: float) -> None:
                    mav.mav.param_set_send(
                        mav.target_system, mav.target_component, k.encode("ascii"), float(v),
                        mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                    )

                def _vel_ned(vn: float, ve: float, vd: float, yaw_rad: float) -> None:
                    mav.mav.set_position_target_local_ned_send(
                        0, mav.target_system, mav.target_component,
                        mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000_1011_1100_0111,
                        0, 0, 0, vn, ve, vd, 0, 0, 0, yaw_rad, 0,
                    )

                def _pos_ned(n: float, e: float, d: float, yaw_rad: float) -> None:
                    mav.mav.set_position_target_local_ned_send(
                        0, mav.target_system, mav.target_component,
                        mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000_1011_1111_1000,
                        n, e, d, 0, 0, 0, 0, 0, 0, yaw_rad, 0,
                    )

                mav.mav.request_data_stream_send(
                    mav.target_system, mav.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1
                )
                t_pre = time.time() + 45.0
                while time.time() < t_pre and not self._stop_evt.is_set():
                    _drain()
                    if st["prearm"]:
                        break
                    time.sleep(0.1)

                for k, v in (
                    ("LAND_SPEED", 25.0), ("LAND_SPEED_HIGH", 50.0), ("LAND_ALT_LOW", 100.0),
                    ("LAND_REPOSITION", 0.0), ("ATC_ANGLE_MAX", 20.0), ("WPNAV_SPEED_DN", 35.0),
                    ("DISARM_DELAY", 10.0),
                ):
                    _param(k, v)
                    time.sleep(0.03)

                guided_id = mav.mode_mapping()["GUIDED"]
                mav.mav.set_mode_send(mav.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, guided_id)
                time.sleep(0.5)
                mav.mav.command_long_send(
                    mav.target_system, mav.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0
                )
                t_arm = time.time() + 10.0
                while time.time() < t_arm and not self._stop_evt.is_set():
                    _drain()
                    if st["armed"]:
                        break
                    time.sleep(0.1)

                if on_status:
                    on_status("SITL -I 2 đã arm — đang cất cánh & tiếp cận lệch ngang...")
                mav.mav.command_long_send(
                    mav.target_system, mav.target_component,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 1.2
                )
                target_n = cfg.dy_mm / 1000.0
                target_e = cfg.dx_mm / 1000.0
                target_yaw = math.radians(90.0 - cfg.yaw_deg)

                t_to = time.time() + 25.0
                while time.time() < t_to and not self._stop_evt.is_set():
                    _drain()
                    if st["rel_alt"] >= 1.05:
                        break
                    time.sleep(0.05)

                t_pos = time.time() + 15.0
                while time.time() < t_pos and not self._stop_evt.is_set():
                    _drain()
                    _pos_ned(target_n, target_e, -0.80, target_yaw)
                    with lock:
                        lp = pose_samples[-1] if pose_samples else None
                        ge_copy = list(latest_ge)
                    if lp is not None:
                        if on_sample:
                            on_sample({"pose": lp, "ge": ge_copy, "armed": st["armed"]})
                        if math.hypot(lp[1] - target_e, lp[2] - target_n) < 0.025 and lp[3] <= 0.95:
                            break
                    time.sleep(0.08)

                # Controlled descent at |vz_mps| until h_cut_m
                _param("DISARM_DELAY", 2.0)
                vz_down = max(0.12, abs(cfg.vz_mps))
                t_desc = time.time() + 30.0
                while time.time() < t_desc and not self._stop_evt.is_set():
                    _drain()
                    with lock:
                        lp = pose_samples[-1] if pose_samples else None
                        ge_copy = list(latest_ge)
                    if lp is not None:
                        h_fl = lp[3] - cfg.dock.floor_z_m
                        _vel_ned(
                            max(-0.25, min(0.25, 1.3 * (target_n - lp[2]))),
                            max(-0.25, min(0.25, 1.3 * (target_e - lp[1]))),
                            vz_down,
                            target_yaw,
                        )
                        if on_sample:
                            on_sample({"pose": lp, "ge": ge_copy, "armed": st["armed"]})
                        if h_fl <= cfg.h_cut_m:
                            s = st["servos"]
                            pre_cut_spread = (max(s) - min(s)) if s and min(s) > 0 else 0
                            break
                    time.sleep(0.05)

                # Cutoff disarm
                for _ in range(15):
                    if self._stop_evt.is_set():
                        break
                    mav.mav.command_long_send(
                        mav.target_system, mav.target_component,
                        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                        0, FORCE_DISARM_MAGIC, 0, 0, 0, 0, 0,
                    )
                    _drain()
                    if not st["armed"]:
                        break
                    time.sleep(0.06)

                # Settle 2.2 s
                t_set = time.time() + 2.2
                while time.time() < t_set and not self._stop_evt.is_set():
                    _drain()
                    with lock:
                        lp = pose_samples[-1] if pose_samples else None
                        ge_copy = list(latest_ge)
                    if lp is not None and on_sample:
                        on_sample({"pose": lp, "ge": ge_copy, "armed": st["armed"]})
                    time.sleep(0.05)
                s = st["servos"]
                post_cut_spread = (max(s) - min(s)) if s else 0

            # Compute final outcome
            with lock:
                traj = list(pose_samples)
            if not traj:
                raise RuntimeError("Không nhận được dữ liệu pose từ Gazebo.")

            t_f, xf, yf, zf, rf, pf, ywf = traj[-1]
            # Evaluate min gimbal/prop clearance over full trajectory (last 200 samples)
            min_g_all, min_p_all = 999.0, 999.0
            for smp in traj[::max(1, len(traj) // 120)]:
                mg, mp = evaluate_clearances(cfg.drone, cfg.dock, smp[1], smp[2], smp[3], smp[4], smp[5], smp[6])
                min_g_all = min(min_g_all, mg)
                min_p_all = min(min_p_all, mp)

            outcome = classify_outcome(cfg.dock, xf, yf, zf, rf, pf, ywf, min_g_all, min_p_all)
            shift_mm = (cfg.dy_mm) - (yf * 1000.0)
            if not self._stop_evt.is_set():
                trial_succeeded = True
            return DockTrialResult(
                outcome=outcome,
                sim_time_s=round(t_f, 3),
                x_f_m=round(xf, 5),
                y_f_m=round(yf, 5),
                z_f_m=round(zf, 5),
                roll_f_deg=round(rf, 2),
                pitch_f_deg=round(pf, 2),
                yaw_f_deg=round(ywf, 2),
                shift_y_mm=round(shift_mm, 2),
                min_gimbal_clr_mm=round(min_g_all, 2),
                min_prop_clr_mm=round(min_p_all, 2),
                peak_fz_ige_n=round(peak_fz_ige, 3),
                peak_tau_rec_nm=round(peak_tau_rec, 4),
                max_omega_rad_s=round(max_omega, 1),
                pre_cut_pwm_spread=int(pre_cut_spread),
                post_cut_pwm_spread=int(post_cut_spread),
                trajectory=traj,
            )

        except Exception as exc:
            return DockTrialResult("ERROR", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg=str(exc))
        finally:
            if on_ready_to_release:
                on_ready_to_release(False)
            if mav is not None:
                try:
                    mav.close()
                except Exception:
                    pass
            with self._proc_lock:
                sitl_proc = self._sitl_proc
                self._sitl_proc = None
            kill_proc_group(sitl_proc)
            if cfg.open_gz_gui and trial_succeeded and not self._stop_evt.is_set():
                # Freeze physics at final resting pose and keep Gazebo 3D window open for inspection.
                _set_world_paused(node, world_name, paused=True, retries=3, env=env)
            else:
                with self._proc_lock:
                    gz_proc = self._gz_proc
                    self._gz_proc = None
                kill_proc_group(gz_proc)


# =============================================================================
# Tab 2: Persistent Kinematic Camera 2K & ArUco Altitude Verification Backend
# =============================================================================

@dataclass
class VisionNoiseConfig:
    motion_blur: bool = False
    gaussian_noise: bool = False
    exposure_glare: bool = False


def apply_vision_disturbances(rgb: np.ndarray, noise: VisionNoiseConfig) -> np.ndarray:
    out = rgb.copy()
    if noise.exposure_glare:
        # Mild under-exposure + subtle diagonal specular glare band
        out_f = out.astype(np.float32) * 0.62
        h, w = out.shape[:2]
        yy, xx = np.mgrid[0:h:4, 0:w:4]
        glare_small = np.exp(-((xx - w * 0.62 + (yy - h * 0.35) * 0.5) ** 2) / (2.0 * (w * 0.14) ** 2))
        glare = cv2.resize(glare_small.astype(np.float32), (w, h)) * 75.0
        out_f += glare[:, :, None]
        out = np.clip(out_f, 0, 255).astype(np.uint8)
    if noise.motion_blur:
        k = 13
        kernel = np.zeros((k, k), dtype=np.float32)
        kernel[k // 2, :] = 1.0 / k
        out = cv2.filter2D(out, -1, kernel)
    if noise.gaussian_noise:
        rng = np.random.default_rng(12345)
        n = rng.normal(0.0, 14.0, out.shape).astype(np.float32)
        out = np.clip(out.astype(np.float32) + n, 0, 255).astype(np.uint8)
    return out


class DynamicArucoEngine:
    """Thin GUI wrapper delegating pose estimation & HUD to precision_landing_core."""

    def __init__(self, dock: ModelSpec, drone: ModelSpec) -> None:
        self.dock = dock
        self.drone = drone

        self._dock_cfg = DockArucoConfig(
            dock_name=dock.name,
            aruco_dict=dock.aruco_dict,
            floor_z_m=dock.floor_z_m,
            slot_width_m=dock.slot_width_m,
            tags={
                tid: ArucoTagConfig(
                    tag_id=tid,
                    name=f"TAG_{tid}",
                    tier=spec.tier,
                    center_xyz=spec.center_xyz,
                    black_side_m=spec.black_side_m,
                )
                for tid, spec in dock.aruco_tags.items()
            },
        )
        w, h = drone.camera_width, drone.camera_height
        fx = (w / 2.0) / math.tan(drone.camera_hfov_rad / 2.0)
        K = np.array([[fx, 0.0, w / 2.0], [0.0, fx, h / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        self._cam_cfg = CameraConfig(
            profile_name=f"{drone.name}_sim_cam",
            width=w,
            height=h,
            fps=15.0,
            hfov_rad=drone.camera_hfov_rad,
            K=K,
            dist_coeffs=np.zeros((5, 1), dtype=np.float64),
            p_cam_in_body=np.array(drone.camera_pose_body[:3], dtype=np.float64),
            R_body_to_cam=np.array(
                [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64
            ),
        )
        self._estimator = ArucoPoseEstimator(self._dock_cfg, self._cam_cfg)
        self.K = self._cam_cfg.K
        self.dist = self._cam_cfg.dist_coeffs
        self.p_cam_body = self._cam_cfg.p_cam_in_body
        self.R_body_to_cam = self._cam_cfg.R_body_to_cam

    def estimate_and_draw(
        self,
        rgb: np.ndarray,
        gt_xyz: tuple[float, float, float],
        noise: VisionNoiseConfig,
    ) -> dict[str, Any]:
        proc_rgb = apply_vision_disturbances(rgb, noise)
        est = self._estimator.estimate(proc_rgb, timestamp_s=time.time(), input_format="rgb")
        bgr = cv2.cvtColor(proc_rgb, cv2.COLOR_RGB2BGR)
        hud = render_aruco_hud(bgr, est, self._dock_cfg, display_size=(1024, 576))
        zoom_id0 = crop_tag_or_center_zoom(bgr, est, target_id=0, out_size=(220, 220))

        result: dict[str, Any] = {
            "hud_bgr": hud,
            "zoom_id0_bgr": zoom_id0,
            "detected_ids": list(est.detected_ids),
            "false_positives": len(est.false_positive_ids),
            "active_tiers": list(est.active_tiers),
            "pnp_ok": est.pnp_ok,
            "method": est.method,
            "pnp_xyz": None,
            "gt_xyz": gt_xyz,
            "err_xy_mm": None,
            "err_z_mm": None,
            "reproj_px": est.reproj_px,
            "min_side_px": est.min_side_px,
            "max_side_px": est.max_side_px,
            "raw_rgb": proc_rgb,
        }
        if not est.pnp_ok or est.p_body_in_dock_flu is None or est.h_above_floor_m is None:
            return result

        px, py = float(est.p_body_in_dock_flu[0]), float(est.p_body_in_dock_flu[1])
        pz = float(est.h_above_floor_m)
        gx, gy, gh = gt_xyz
        err_xy = math.hypot(px - gx, py - gy) * 1000.0
        err_z = (pz - gh) * 1000.0
        result.update({
            "pnp_xyz": (round(px, 4), round(py, 4), round(pz, 4)),
            "p_dock_in_body_flu": est.p_dock_in_body_flu,
            "p_dock_floor_in_body_flu": est.p_dock_floor_in_body_flu,
            "err_xy_mm": round(err_xy, 2),
            "err_z_mm": round(err_z, 2),
        })
        return result


class ArucoAltitudeSession:
    """Persistent kinematic Gazebo Harmonic ogre2 session with instant /set_pose."""

    def __init__(self) -> None:
        self._proc: subprocess.Popen | None = None
        self._node: gzt.Node | None = None
        self._gz_env: dict[str, str] | None = None
        self._use_cli_set_pose: bool = False
        self._partition: str = ""
        self._world_name: str = "gui_aruco_verify"
        self._lock = threading.Lock()
        self._latest_cam: np.ndarray | None = None
        self._cam_count = 0
        self._latest_ov: np.ndarray | None = None
        self._dock: ModelSpec | None = None
        self._drone: ModelSpec | None = None
        self.vision: DynamicArucoEngine | None = None

    @property
    def is_running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    @property
    def partition(self) -> str:
        return self._partition

    def _build_kinematic_drone(
        self,
        drone: ModelSpec,
        out_dir: Path,
        skin_id: str = "default",
        show_logos: bool = True,
    ) -> Path:
        out_dir.mkdir(parents=True, exist_ok=True)
        tree = ET.parse(drone.sdf_path)
        root = tree.getroot()
        m_el = root.find("model")
        if m_el is None:
            raise RuntimeError(f"Invalid drone SDF: {drone.sdf_path}")
        m_el.attrib["name"] = "gui_aruco_drone"
        # Non-static + gravity=false allows instant /set_pose movement cleanly in Gazebo Harmonic
        for pl in list(m_el.findall("plugin")):
            m_el.remove(pl)
        for col in list(m_el.findall(".//collision")):
            parent_link = None
            for lk in m_el.findall("link"):
                if col in list(lk):
                    parent_link = lk
                    break
            if parent_link is not None:
                parent_link.remove(col)
        for lk in m_el.findall("link"):
            g = lk.find("gravity")
            if g is None:
                g = ET.SubElement(lk, "gravity")
            g.text = "false"
        # Keep only downward camera sensor active (override topic to avoid collisions)
        for s in m_el.findall(".//sensor"):
            if s.attrib.get("type", "").lower() == "camera":
                ao = s.find("always_on")
                if ao is not None:
                    ao.text = "true"
                t_el = s.find("topic")
                if t_el is None:
                    t_el = ET.SubElement(s, "topic")
                t_el.text = "/gui/aruco_cam/image"
                ur = s.find("update_rate")
                if ur is not None:
                    ur.text = "8"
            else:
                ao = s.find("always_on")
                if ao is not None:
                    ao.text = "false"
        apply_drone_skin_and_logos(m_el, drone, skin_id=skin_id, show_logos=show_logos)
        sdf_out = out_dir / "model.sdf"
        tree.write(sdf_out, encoding="utf-8", xml_declaration=True)
        (out_dir / "model.config").write_text(
            '<?xml version="1.0"?><model><name>gui_aruco_drone</name><version>1.0</version>'
            '<sdf version="1.9">model.sdf</sdf></model>\n',
            encoding="utf-8",
        )
        return sdf_out

    def start(
        self,
        drone: ModelSpec,
        dock: ModelSpec,
        open_gz_gui: bool = False,
        init_h_m: float = 1.10,
        skin_id: str = "default",
        show_logos: bool = True,
    ) -> None:
        self.stop()
        if GUI_TMP_TAB2.exists():
            shutil.rmtree(GUI_TMP_TAB2, ignore_errors=True)
        GUI_TMP_TAB2.mkdir(parents=True, exist_ok=True)
        self._dock = dock
        self._drone = drone
        self.vision = DynamicArucoEngine(dock, drone)
        _patch_dock_sdf(
            dock,
            GUI_TMP_TAB2 / "gui_dock",
            dock.mu_wing_default,
            dock.mu_floor_default,
            dock.restitution_default,
            model_name="gui_dock",
            show_logos=show_logos,
        )
        self._build_kinematic_drone(
            drone,
            GUI_TMP_TAB2 / "gui_aruco_drone",
            skin_id=skin_id,
            show_logos=show_logos,
        )

        self._partition = f"xb_gui_t2_{os.getpid()}_{int(time.time() * 1000) % 1000000}"
        init_z = dock.floor_z_m + init_h_m

        gui_block = ""
        if open_gz_gui:
            gui_block = _make_gui_block(
                "1.35 -1.35 1.10 0 0.45 2.35",
                start_paused=False,
                include_stats=False,
                camera_topic="/gui/aruco_cam/image",
            )

        world_sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{self._world_name}">
    <physics name="1ms" type="ignore">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <scene>
      <ambient>0.72 0.74 0.78 1</ambient>
      <background>0.88 0.90 0.93 1</background>
      <shadows>true</shadows>
    </scene>
{gui_block}    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 12 0 0 0</pose>
      <diffuse>0.95 0.94 0.90 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.35 0.20 -0.91</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><ambient>0.76 0.78 0.80 1</ambient><diffuse>0.80 0.82 0.84 1</diffuse></material>
        </visual>
      </link>
    </model>
    <model name="overview_cam">
      <static>true</static>
      <pose>1.35 -1.35 1.15 0 0.48 2.356</pose>
      <link name="link">
        <sensor name="ov_cam" type="camera">
          <always_on>true</always_on><update_rate>8</update_rate><topic>/gui/overview_cam/image</topic>
          <camera><horizontal_fov>1.05</horizontal_fov>
            <image><width>480</width><height>300</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>60</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
    <include><uri>model://gui_dock</uri><pose>0 0 0 0 0 0</pose></include>
    <include><uri>model://gui_aruco_drone</uri><pose>0 0 {init_z:.5f} 0 0 0</pose></include>
  </world>
</sdf>
"""
        world_path = GUI_TMP_TAB2 / f"{self._world_name}.sdf"
        world_path.write_text(world_sdf, encoding="utf-8")

        env = make_clean_gz_env(partition=self._partition, extra_model_dirs=[GUI_TMP_TAB2])
        self._gz_env = env
        self._use_cli_set_pose = False
        cmd = (
            ["gz", "sim", "-r", str(world_path)]
            if open_gz_gui
            else ["gz", "sim", "-s", "-r", "--headless-rendering", str(world_path)]
        )
        log_f = Path("/tmp/xb_gui_t2_gz.log").open("w", encoding="utf-8")
        self._proc = subprocess.Popen(cmd, env=env, stdout=log_f, stderr=subprocess.STDOUT, start_new_session=True)
        log_f.close()

        try:
            opts = gzt.NodeOptions()
            opts.partition = self._partition
            self._node = gzt.Node(opts)
            with self._lock:
                self._latest_cam = None
                self._cam_count = 0
                self._latest_ov = None
            gui_cam_seen = [False]

            def _on_cam(msg: Image) -> None:
                if msg.width <= 0 or msg.height <= 0 or not msg.data:
                    return
                ch = len(msg.data) // (msg.width * msg.height)
                if ch not in (3, 4):
                    return
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, ch))[:, :, :3]
                with self._lock:
                    self._latest_cam = arr.copy()
                    self._cam_count += 1

            def _on_ov(msg: Image) -> None:
                if msg.width <= 0 or msg.height <= 0 or not msg.data:
                    return
                ch = len(msg.data) // (msg.width * msg.height)
                if ch not in (3, 4):
                    return
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, ch))[:, :, :3]
                with self._lock:
                    self._latest_ov = arr.copy()

            def _on_gui_cam(_msg: Pose) -> None:
                gui_cam_seen[0] = True

            self._node.subscribe(Image, "/gui/aruco_cam/image", _on_cam)
            self._node.subscribe(Image, "/gui/overview_cam/image", _on_ov)
            if open_gz_gui:
                self._node.subscribe(Pose, "/gui/camera/pose", _on_gui_cam)

            # Wait for rendered frame(s), /set_pose service, and (if GUI) 3D window readiness.
            dl = time.time() + 30.0
            svc_name = f"/world/{self._world_name}/set_pose"
            min_cams = 2 if open_gz_gui else 1
            while time.time() < dl:
                if self._proc.poll() is not None:
                    raise RuntimeError(f"Gazebo Tab 2 thoát sớm (rc={self._proc.returncode}). Xem /tmp/xb_gui_t2_gz.log")
                with self._lock:
                    got_cam = self._cam_count >= min_cams
                svcs = self._node.service_list()
                tops = self._node.topic_list()
                gui_ok = (not open_gz_gui) or (
                    "/gui/camera/view_control" in svcs
                    and "/gui/follow" in svcs
                    and (gui_cam_seen[0] or "/gui/camera/pose" in tops)
                )
                if got_cam and (svc_name in svcs) and gui_ok:
                    if open_gz_gui:
                        time.sleep(0.4)
                    return
                time.sleep(0.05)
            raise TimeoutError("Hết thời gian chờ ảnh camera đầu tiên, /set_pose hoặc cửa sổ Gazebo 3D (ogre2).")
        except Exception:
            self.stop()
            raise

    def _set_pose_cli(
        self,
        dx_m: float,
        dy_m: float,
        z_world: float,
        qw: float,
        qx: float,
        qy: float,
        qz: float,
    ) -> bool:
        if self._gz_env is None:
            return False
        req_str = (
            f'name: "gui_aruco_drone" '
            f'position {{ x: {dx_m:.6f} y: {dy_m:.6f} z: {z_world:.6f} }} '
            f'orientation {{ w: {qw:.6f} x: {qx:.6f} y: {qy:.6f} z: {qz:.6f} }}'
        )
        try:
            cp = subprocess.run(
                [
                    "gz", "service", "-s", f"/world/{self._world_name}/set_pose",
                    "--reqtype", "gz.msgs.Pose",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", "2500",
                    "--req", req_str,
                ],
                env=self._gz_env,
                capture_output=True,
                text=True,
                timeout=6,
            )
            return cp.returncode == 0 and "true" in cp.stdout.lower()
        except Exception:
            return False

    def set_pose(
        self,
        h_above_floor_m: float,
        dx_m: float = 0.0,
        dy_m: float = 0.0,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        yaw_deg: float = 0.0,
        wait_fresh: bool = True,
        timeout_s: float = 3.0,
    ) -> bool:
        if not self.is_running or self._node is None or self._dock is None:
            return False
        z_world = float(self._dock.floor_z_m + h_above_floor_m)
        qw, qx, qy, qz = rpy_deg_to_quat(roll_deg, pitch_deg, yaw_deg)
        req = Pose()
        req.name = "gui_aruco_drone"
        req.position.x = float(dx_m)
        req.position.y = float(dy_m)
        req.position.z = z_world
        req.orientation.w = qw
        req.orientation.x = qx
        req.orientation.y = qy
        req.orientation.z = qz

        with self._lock:
            prev_cnt = self._cam_count

        moved = False
        if not self._use_cli_set_pose:
            ok, rep = self._node.request(
                f"/world/{self._world_name}/set_pose",
                req,
                Pose,
                Boolean,
                900,
            )
            if ok and rep.data:
                moved = True
            else:
                # Switch to CLI failover to avoid future stalls on a wedged NodeShared socket.
                self._use_cli_set_pose = True
        if not moved:
            moved = self._set_pose_cli(dx_m, dy_m, z_world, qw, qx, qy, qz)
        if not moved:
            return False

        if wait_fresh:
            dl = time.time() + timeout_s
            while time.time() < dl:
                with self._lock:
                    if self._cam_count >= prev_cnt + 2:
                        break
                time.sleep(0.03)
        return True

    def latest_frames(self) -> tuple[np.ndarray | None, np.ndarray | None]:
        with self._lock:
            c = None if self._latest_cam is None else self._latest_cam.copy()
            o = None if self._latest_ov is None else self._latest_ov.copy()
        return c, o

    def stop(self) -> None:
        kill_proc_group(self._proc)
        self._proc = None
        self._node = None
        self._gz_env = None
        self._use_cli_set_pose = False
        self._partition = ""


# =============================================================================
# Tab 3: Native ArduPilot Precision Landing under Realistic Wind + Ground Effect
# =============================================================================

GUI_TMP_TAB3 = Path("/tmp/xb_gui_tab3")
TAB3_HUD_PATH = GUI_TMP_TAB3 / "hud_live.jpg"
TAB3_HUD_GZ_TOPIC = "/xb_drone/aruco_hud/image"


def _tab3_uses_hud_gz_topic(cfg: "WindLandingConfig") -> bool:
    if not cfg.enable_hud_preview:
        return False
    if cfg.feedback_mode == "aruco_2k":
        return True
    if cfg.controller_spec is not None and getattr(cfg.controller_spec, "supports_hud_gz_topic", False):
        return True
    return False


def _make_gz_image_msg_from_bgr(bgr: np.ndarray, ts_s: float = 0.0) -> Image:
    if bgr.shape[1] != 640 or bgr.shape[0] != 360:
        bgr = cv2.resize(bgr, (640, 360), interpolation=cv2.INTER_AREA)
    rgb = np.ascontiguousarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
    msg = Image()
    msg.width = int(rgb.shape[1])
    msg.height = int(rgb.shape[0])
    msg.step = int(rgb.shape[1] * 3)
    msg.pixel_format_type = 3  # gz::msgs::PixelFormatType::RGB_INT8
    msg.data = rgb.tobytes()
    ts = ts_s if ts_s > 0.0 else time.time()
    sec_i = int(ts)
    msg.header.stamp.sec = sec_i
    msg.header.stamp.nsec = int((ts - sec_i) * 1e9)
    return msg


def _make_hud_status_banner_bgr(title: str, subtitle: str) -> np.ndarray:
    canvas = np.full((360, 640, 3), (28, 30, 34), dtype=np.uint8)
    cv2.rectangle(canvas, (16, 16), (624, 344), (70, 90, 110), 1)
    cv2.putText(canvas, title, (36, 165), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (160, 235, 255), 2, cv2.LINE_AA)
    cv2.putText(canvas, subtitle, (36, 208), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (195, 205, 215), 1, cv2.LINE_AA)
    return canvas


@dataclass
class WindLandingConfig:
    drone: ModelSpec
    dock: ModelSpec
    feedback_mode: str = "gt_ekf"  # "gt_ekf" | "aruco_2k" | "external_ctrl"
    controller_spec: Any | None = None
    h_approach_m: float = 1.50
    h_cut_m: float = 0.045
    active_h_cut: bool = False  # Default False -> native ArduPilot touchdown & disarm
    mu: float = 0.22
    # Ambient wind (AmbientWindPlugin)
    wind_enabled: bool = True
    wind_speed_mps: float = 6.0
    wind_dir_deg: float = 90.0
    wind_gust_mps: float = 2.2
    wind_gust_period_s: float = 6.0
    wind_gust_jitter: float = 0.35
    wind_turb: float = 0.18
    wind_seed: int = 42
    # Ground effect (RotorGroundEffectPlugin)
    ge_enabled: bool = True
    ge_preset: str = "nominal"  # "off" | "nominal" | "strong"
    ge_ige: bool = True
    ge_recirc: bool = True
    ge_turb: bool = True
    ge_seed: int = 42
    open_gz_gui: bool = False
    skin_id: str = "default"
    show_logos: bool = True
    enable_hud_preview: bool = True


@dataclass
class WindLandingResult:
    outcome: str
    land_time_s: float
    x_f_m: float
    y_f_m: float
    z_f_m: float
    roll_f_deg: float
    pitch_f_deg: float
    yaw_f_deg: float
    min_gimbal_clr_mm: float
    min_prop_clr_mm: float
    controller_name: str = ""
    max_tilt_deg: float = 0.0
    max_yaw_err_deg: float = 0.0
    peak_wind_mps: float = 0.0
    peak_wind_force_n: float = 0.0
    peak_wind_tau_z_nm: float = 0.0
    peak_fz_ige_n: float = 0.0
    peak_tau_rec_nm: float = 0.0
    targets_sent: int = 0
    aruco_fp: int = 0
    error_msg: str = ""
    trajectory: list[tuple[float, float, float, float, float, float, float]] = field(default_factory=list)


def _patch_drone_sdf_for_tab3(
    drone: ModelSpec,
    out_dir: Path,
    dock_model_name: str,
    ge_cfg: dict[str, Any],
    wind_cfg: dict[str, Any],
    enable_camera: bool,
    model_name: str = "gui_wind_drone",
    sitl_port: int = 9022,
    cam_topic: str = "/gui/tab3_cam/image",
    skin_id: str = "default",
    show_logos: bool = True,
) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(drone.sdf_path)
    root = tree.getroot()
    m_el = root.find("model")
    if m_el is None:
        raise RuntimeError(f"Invalid drone SDF: {drone.sdf_path}")
    m_el.attrib["name"] = model_name

    # Camera sensor configuration
    for s in m_el.findall(".//sensor"):
        stype = s.attrib.get("type", "").lower()
        if stype == "camera":
            ao = s.find("always_on")
            if ao is None:
                ao = ET.SubElement(s, "always_on")
            if enable_camera:
                ao.text = "true"
                ur = s.find("update_rate")
                if ur is None:
                    ur = ET.SubElement(s, "update_rate")
                ur.text = "15"
                t_el = s.find("topic")
                if t_el is None:
                    t_el = ET.SubElement(s, "topic")
                t_el.text = cam_topic
            else:
                ao.text = "false"

    # Retarget ArduPilotPlugin & RotorGroundEffectPlugin
    has_ge = False
    for pl in list(m_el.findall("plugin")):
        fn = (pl.attrib.get("filename") or "").lower()
        nm = (pl.attrib.get("name") or "").lower()
        if "ardupilot" in fn or "ardupilot" in nm:
            port_el = pl.find("fdm_port_in")
            if port_el is not None:
                port_el.text = str(sitl_port)
        elif "rotorgroundeffect" in fn or "rotorgroundeffect" in nm:
            has_ge = True
            _retarget_ge_plugin(pl, dock_model_name, ge_cfg)
        elif "ambientwind" in fn or "ambientwind" in nm:
            m_el.remove(pl)

    if not has_ge:
        ge_el = ET.SubElement(
            m_el, "plugin",
            {"filename": "libRotorGroundEffectPlugin.so", "name": "xb_aero::RotorGroundEffectPlugin"},
        )
        _retarget_ge_plugin(ge_el, dock_model_name, ge_cfg)

    # Inject realistic 1 kHz AmbientWindPlugin into temporary SDF copy (never modifies source model).
    w_el = ET.SubElement(
        m_el, "plugin",
        {"filename": "libAmbientWindPlugin.so", "name": "xb_aero::AmbientWindPlugin"},
    )
    for k, v in (
        ("dock_model_name", dock_model_name),
        ("dock_pose", "0 0 0 0 0 0"),
        ("enabled", "true" if wind_cfg.get("enabled", False) else "false"),
        ("wind_speed_mps", f"{float(wind_cfg.get('speed_mps', 0.0)):.3f}"),
        ("wind_dir_deg", f"{float(wind_cfg.get('dir_deg', 90.0)):.2f}"),
        ("gust_mps", f"{float(wind_cfg.get('gust_mps', 0.0)):.3f}"),
        ("gust_period_s", f"{float(wind_cfg.get('gust_period_s', 6.0)):.2f}"),
        ("gust_jitter", f"{float(wind_cfg.get('gust_jitter', 0.35)):.3f}"),
        ("turb_intensity", f"{float(wind_cfg.get('turb', 0.18)):.3f}"),
        ("seed", str(int(wind_cfg.get("seed", 42)))),
        ("telemetry_topic", "/xb_drone/wind/state"),
    ):
        ET.SubElement(w_el, k).text = v

    apply_drone_skin_and_logos(m_el, drone, skin_id=skin_id, show_logos=show_logos)

    sdf_out = out_dir / "model.sdf"
    tree.write(sdf_out, encoding="utf-8", xml_declaration=True)
    (out_dir / "model.config").write_text(
        f'<?xml version="1.0"?><model><name>{model_name}</name><version>1.0</version>'
        f'<sdf version="1.9">model.sdf</sdf></model>\n',
        encoding="utf-8",
    )
    return sdf_out


def build_tab3_world(cfg: WindLandingConfig, world_name: str = "gui_wind_precland") -> tuple[Path, dict[str, str]]:
    if GUI_TMP_TAB3.exists():
        shutil.rmtree(GUI_TMP_TAB3, ignore_errors=True)
    GUI_TMP_TAB3.mkdir(parents=True, exist_ok=True)

    dock_dir = GUI_TMP_TAB3 / "gui_dock"
    drone_dir = GUI_TMP_TAB3 / "gui_wind_drone"
    _patch_dock_sdf(
        cfg.dock, dock_dir, cfg.mu, cfg.mu, cfg.dock.restitution_default,
        model_name="gui_dock", show_logos=cfg.show_logos,
    )

    ge_preset = cfg.ge_preset if cfg.ge_enabled else "off"
    ge_cfg = {
        "enabled": cfg.ge_enabled and ge_preset != "off",
        "preset": ge_preset,
        "ige": cfg.ge_ige,
        "recirc": cfg.ge_recirc,
        "turb": cfg.ge_turb,
        "seed": cfg.ge_seed,
    }
    wind_cfg = {
        "enabled": cfg.wind_enabled and (cfg.wind_speed_mps > 0.0 or cfg.wind_gust_mps > 0.0),
        "speed_mps": cfg.wind_speed_mps,
        "dir_deg": cfg.wind_dir_deg,
        "gust_mps": cfg.wind_gust_mps,
        "gust_period_s": cfg.wind_gust_period_s,
        "gust_jitter": cfg.wind_gust_jitter,
        "turb": cfg.wind_turb,
        "seed": cfg.wind_seed,
    }
    enable_cam = cfg.open_gz_gui or (cfg.feedback_mode == "aruco_2k") or (cfg.controller_spec is not None)
    cam_topic = "/gui/tab3_cam/image"
    _patch_drone_sdf_for_tab3(
        cfg.drone,
        drone_dir,
        dock_model_name="gui_dock",
        ge_cfg=ge_cfg,
        wind_cfg=wind_cfg,
        enable_camera=enable_cam,
        model_name="gui_wind_drone",
        sitl_port=9022,
        cam_topic=cam_topic,
        skin_id=cfg.skin_id,
        show_logos=cfg.show_logos,
    )

    spawn_z = cfg.dock.floor_z_m + 0.005
    extra_plugins = (
        '    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>\n'
        '    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>\n'
    )
    if enable_cam:
        extra_plugins += (
            '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
            '<render_engine>ogre2</render_engine></plugin>\n'
        )

    gui_block = ""
    if cfg.open_gz_gui:
        if _tab3_uses_hud_gz_topic(cfg):
            gui_block = _make_gui_block(
                "1.65 -1.65 1.25 0 0.340 2.356",
                start_paused=True,
                include_stats=True,
                camera_topic=TAB3_HUD_GZ_TOPIC,
                camera_title="OpenCV ArUco HUD",
                topic_picker=True,
            )
        else:
            gui_block = _make_gui_block(
                "1.65 -1.65 1.25 0 0.340 2.356",
                start_paused=True,
                include_stats=True,
                camera_topic=cam_topic,
                camera_title="Drone 2K Camera",
                topic_picker=True,
            )

    world_sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="1ms" type="ignore">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
{extra_plugins}    <scene>
      <ambient>0.72 0.74 0.78 1</ambient>
      <background>0.88 0.90 0.93 1</background>
      <shadows>true</shadows>
    </scene>
    <spherical_coordinates>
      <latitude_deg>-35.363262</latitude_deg>
      <longitude_deg>149.165237</longitude_deg>
      <elevation>584</elevation>
      <heading_deg>0</heading_deg>
      <surface_model>EARTH_WGS84</surface_model>
    </spherical_coordinates>
{gui_block}    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 12 0 0 0</pose>
      <diffuse>0.94 0.93 0.90 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.40 0.25 -0.88</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material>
            <ambient>0.78 0.80 0.82 1</ambient>
            <diffuse>0.82 0.84 0.86 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
    <include><uri>model://gui_dock</uri><pose>0 0 0 0 0 0</pose></include>
    <include><uri>model://gui_wind_drone</uri><pose>0 0 {spawn_z:.5f} 0 0 0</pose></include>
  </world>
</sdf>
"""
    world_path = GUI_TMP_TAB3 / f"{world_name}.sdf"
    world_path.write_text(world_sdf, encoding="utf-8")

    env_flags = {
        "XB_GROUND_EFFECT": ge_preset,
        "XB_GE_IGE": "1" if cfg.ge_ige else "0",
        "XB_GE_RECIRC": "1" if cfg.ge_recirc else "0",
        "XB_GE_TURB": "1" if cfg.ge_turb else "0",
        "XB_GE_SEED": str(int(cfg.ge_seed)),
        "XB_WIND_ENABLED": "1" if wind_cfg["enabled"] else "0",
        "XB_WIND_SPEED_MPS": f"{wind_cfg['speed_mps']:.3f}",
        "XB_WIND_DIR_DEG": f"{wind_cfg['dir_deg']:.2f}",
        "XB_WIND_GUST_MPS": f"{wind_cfg['gust_mps']:.3f}",
        "XB_WIND_GUST_PERIOD_S": f"{wind_cfg['gust_period_s']:.2f}",
        "XB_WIND_GUST_JITTER": f"{wind_cfg['gust_jitter']:.3f}",
        "XB_WIND_TURB": f"{wind_cfg['turb']:.3f}",
        "XB_WIND_SEED": str(int(wind_cfg["seed"])),
    }
    return world_path, env_flags


def _write_tab3_core_configs(cfg: WindLandingConfig, out_dir: Path) -> tuple[Path, Path, Path]:
    """Emit runtime YAML configs matching the selected Drone/Dock for external C++/Qt controllers."""
    out_dir.mkdir(parents=True, exist_ok=True)
    w, h = cfg.drone.camera_width, cfg.drone.camera_height
    fx = (w / 2.0) / math.tan(cfg.drone.camera_hfov_rad / 2.0)
    cam_data = {
        "profile_name": f"{cfg.drone.name}_gui_tab3",
        "provisional": True,
        "source": {"type": "gazebo", "gazebo_topic": "/gui/tab3_cam/image"},
        "image": {"width": int(w), "height": int(h), "fps": 15},
        "intrinsics": {
            "hfov_rad": float(cfg.drone.camera_hfov_rad),
            "fx": float(fx),
            "fy": float(fx),
            "cx": float(w / 2.0),
            "cy": float(h / 2.0),
            "dist_coeffs": [0.0, 0.0, 0.0, 0.0, 0.0],
        },
        "extrinsics_body_flu": {
            "position_m": [float(v) for v in cfg.drone.camera_pose_body[:3]],
            "R_body_to_cam": [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
            "gimbal_mounted": False,
        },
    }
    dock_data = {
        "dock_name": cfg.dock.name,
        "aruco_dict": cfg.dock.aruco_dict,
        "floor_z_m": float(cfg.dock.floor_z_m),
        "slot_width_m": float(cfg.dock.slot_width_m),
        "detector": {
            "min_marker_perimeter_rate": 0.006,
            "corner_refine_win_size": 5,
            "corner_refine_max_iter": 30,
            "corner_refine": "subpix",
        },
        "tags": {
            int(tid): {
                "name": f"TAG_{tid}",
                "tier": spec.tier,
                "center_xyz": [float(v) for v in spec.center_xyz],
                "black_side_m": float(spec.black_side_m),
            }
            for tid, spec in cfg.dock.aruco_tags.items()
        },
    }
    cam_yaml = out_dir / "camera.yaml"
    dock_yaml = out_dir / "dock.yaml"
    land_yaml = out_dir / "landing.yaml"
    cam_yaml.write_text(yaml.safe_dump(cam_data, sort_keys=False), encoding="utf-8")
    dock_yaml.write_text(yaml.safe_dump(dock_data, sort_keys=False), encoding="utf-8")
    src_land = SIM_ROOT.parent / "precision_landing_core_cpp/config/landing_precland.yaml"
    if not src_land.is_file():
        src_land = SIM_ROOT.parent / "precision_landing_core/config/landing_precland.yaml"
    if src_land.is_file():
        shutil.copy2(src_land, land_yaml)
    else:
        land_yaml.write_text(
            yaml.safe_dump({"mavlink": {"connection": "udp:127.0.0.1:14560", "target_rate_hz": 15.0}}),
            encoding="utf-8",
        )
    return cam_yaml, dock_yaml, land_yaml


class WindLandingRunner:
    """Runs native ArduPilot Precision Landing or external C++/Qt controllers under wind & GE."""

    def __init__(self) -> None:
        self._stop_evt = threading.Event()
        self._release_evt = threading.Event()
        self._proc_lock = threading.Lock()
        self._gz_proc: subprocess.Popen | None = None
        self._sitl_proc: subprocess.Popen | None = None
        self._ctrl_proc: subprocess.Popen | None = None

    def release_now(self) -> None:
        self._release_evt.set()

    def has_active_gz(self) -> bool:
        with self._proc_lock:
            return self._gz_proc is not None and self._gz_proc.poll() is None

    def stop(self) -> None:
        self._stop_evt.set()
        with self._proc_lock:
            ctrl_proc = self._ctrl_proc
            sitl_proc = self._sitl_proc
            gz_proc = self._gz_proc
            self._ctrl_proc = None
            self._sitl_proc = None
            self._gz_proc = None
        kill_proc_group(ctrl_proc)
        kill_proc_group(sitl_proc)
        kill_proc_group(gz_proc)

    def run(
        self,
        cfg: WindLandingConfig,
        on_sample: Callable[[dict[str, Any]], None] | None = None,
        on_status: Callable[[str], None] | None = None,
        on_ready_to_release: Callable[[bool], None] | None = None,
    ) -> WindLandingResult:
        t_run_start = time.time()
        self.stop()
        wait_sim_ports_free(timeout_s=3.5)
        self._stop_evt.clear()
        self._release_evt.clear()

        if not ARDUCOPTER_BIN.is_file():
            return WindLandingResult("ERROR", 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg=f"Không tìm thấy ArduPilot SITL: {ARDUCOPTER_BIN}")

        world_name = "gui_wind_precland"
        partition = f"xb_gui_t3_{os.getpid()}_{int(time.time() * 1000) % 1000000}"
        if on_status:
            on_status(
                f"Đang tạo SDF Tab 3 (Precision Landing, gió {cfg.wind_speed_mps:.1f}+{cfg.wind_gust_mps:.1f} m/s)..."
            )
        world_path, env_flags = build_tab3_world(cfg, world_name=world_name)
        env = make_clean_gz_env(partition=partition, extra_model_dirs=[GUI_TMP_TAB3], ge_flags=env_flags)

        gz_log = Path("/tmp/xb_gui_t3_gz.log")
        sitl_log = Path("/tmp/xb_gui_t3_sitl.log")
        ctrl_log = Path("/tmp/xb_gui_t3_ctrl.log")
        ext_spec = cfg.controller_spec
        ctrl_label = ext_spec.name if ext_spec is not None else (
            "py_aruco_2k" if cfg.feedback_mode == "aruco_2k" else "gt_ekf"
        )
        if ext_spec is not None:
            exe_path = ext_spec.executable_path
            if ext_spec.kind != "python" and (exe_path is None or not exe_path.is_file()):
                return WindLandingResult(
                    "ERROR", 0, 0, 0, 0, 0, 0, 0, 0, 0,
                    controller_name=ctrl_label,
                    error_msg=f"Controller '{ext_spec.name}' chưa được build ({exe_path}). Hãy bấm nút 'Build' trước khi chạy.",
                )
        if cfg.open_gz_gui:
            gz_cmd = ["gz", "sim", str(world_path)]
        elif cfg.feedback_mode == "aruco_2k" or ext_spec is not None:
            gz_cmd = ["gz", "sim", "-s", "-r", "--headless-rendering", str(world_path)]
        else:
            gz_cmd = ["gz", "sim", "-s", "-r", str(world_path)]

        lock = threading.Lock()
        pose_samples: list[tuple[float, float, float, float, float, float, float]] = []
        latest_ge: list[float] = []
        latest_wind: list[float] = []
        latest_cam: list[np.ndarray | None] = [None]
        cam_count = [0]
        gui_cam_seen = [False]

        peak_fz_ige = 0.0
        peak_tau_rec = 0.0
        peak_wind_mps = 0.0
        peak_wind_force_n = 0.0
        peak_wind_tau_z_nm = 0.0
        max_tilt_deg = 0.0
        max_yaw_err_deg = 0.0
        targets_sent = 0
        aruco_fp = 0

        opts = gzt.NodeOptions()
        opts.partition = partition
        node = gzt.Node(opts)

        def _on_pose(msg: Pose_V) -> None:
            t_s = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            for p in msg.pose:
                if p.name == "gui_wind_drone":
                    r, pch, yw = quat_to_rpy_deg(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                    with lock:
                        pose_samples.append((t_s, p.position.x, p.position.y, p.position.z, r, pch, yw))

        def _on_ge(msg: Float_V) -> None:
            nonlocal peak_fz_ige, peak_tau_rec
            vals = [float(v) for v in msg.data]
            if len(vals) >= 14:
                with lock:
                    latest_ge[:] = vals
                    peak_fz_ige = max(peak_fz_ige, abs(vals[5]))
                    peak_tau_rec = max(peak_tau_rec, abs(vals[8]))

        def _on_wind(msg: Float_V) -> None:
            nonlocal peak_wind_mps, peak_wind_force_n, peak_wind_tau_z_nm
            vals = [float(v) for v in msg.data]
            if len(vals) >= 12:
                vw = math.sqrt(vals[2] * vals[2] + vals[3] * vals[3] + vals[4] * vals[4])
                fw = math.sqrt(vals[5] * vals[5] + vals[6] * vals[6] + vals[7] * vals[7])
                with lock:
                    latest_wind[:] = vals
                    peak_wind_mps = max(peak_wind_mps, vw)
                    peak_wind_force_n = max(peak_wind_force_n, fw)
                    if len(vals) >= 13:
                        peak_wind_tau_z_nm = max(peak_wind_tau_z_nm, abs(vals[12]))

        def _on_cam(msg: Image) -> None:
            if msg.width <= 0 or msg.height <= 0 or not msg.data:
                return
            ch = len(msg.data) // (msg.width * msg.height)
            if ch not in (3, 4):
                return
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, ch))[:, :, :3]
            with lock:
                latest_cam[0] = arr.copy()
                cam_count[0] += 1

        def _on_gui_cam(_msg: Pose) -> None:
            gui_cam_seen[0] = True

        node.subscribe(Pose_V, f"/world/{world_name}/dynamic_pose/info", _on_pose)
        node.subscribe(Float_V, cfg.drone.ge_telemetry_topic, _on_ge)
        node.subscribe(Float_V, "/xb_drone/wind/state", _on_wind)
        use_hud_gz = _tab3_uses_hud_gz_topic(cfg) and cfg.open_gz_gui
        hud_pub = None
        if cfg.feedback_mode == "aruco_2k" and use_hud_gz:
            hud_pub = node.advertise(TAB3_HUD_GZ_TOPIC, Image)
        if cfg.feedback_mode == "aruco_2k":
            node.subscribe(Image, "/gui/tab3_cam/image", _on_cam)
        if cfg.open_gz_gui:
            node.subscribe(Pose, "/gui/camera/pose", _on_gui_cam)

        vision_engine = DynamicArucoEngine(cfg.dock, cfg.drone) if cfg.feedback_mode == "aruco_2k" else None
        mav = None
        trial_succeeded = False
        try:
            with gz_log.open("w", encoding="utf-8") as gz_f:
                gz_proc = subprocess.Popen(
                    gz_cmd, env=env, stdout=gz_f, stderr=subprocess.STDOUT, start_new_session=True
                )
            with self._proc_lock:
                self._gz_proc = gz_proc

            if cfg.open_gz_gui:
                if on_status:
                    on_status("Đang mở cửa sổ Gazebo 3D (Tab 3)...")
                ctrl_svc = f"/world/{world_name}/control"
                scene_svc = f"/world/{world_name}/scene/info"
                t_wait = time.time() + 25.0
                gui_ready = False
                while time.time() < t_wait and not self._stop_evt.is_set():
                    if gz_proc.poll() is not None:
                        raise RuntimeError(f"Gazebo thoát sớm (rc={gz_proc.returncode}). Xem {gz_log}")
                    svcs = node.service_list()
                    tops = node.topic_list()
                    if (
                        ctrl_svc in svcs
                        and scene_svc in svcs
                        and "/gui/camera/view_control" in svcs
                        and "/gui/follow" in svcs
                        and (gui_cam_seen[0] or "/gui/camera/pose" in tops)
                    ):
                        gui_ready = True
                        break
                    time.sleep(0.05)
                if self._stop_evt.is_set():
                    return WindLandingResult("STOPPED", 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg="Đã dừng bởi người dùng.")
                if not gui_ready:
                    raise TimeoutError(f"Hết thời gian chờ cửa sổ Gazebo 3D. Xem {gz_log}")

                if on_ready_to_release:
                    on_ready_to_release(True)
                x11_dl = time.time() + 10.0
                while time.time() < x11_dl and not self._stop_evt.is_set() and not self._release_evt.is_set():
                    if gz_proc.poll() is not None:
                        raise RuntimeError(f"Gazebo đóng trước khi chạy (rc={gz_proc.returncode}).")
                    if _is_gazebo_x11_window_viewable(env):
                        break
                    time.sleep(0.15)
                countdown_end = min(t_run_start + 20.0, max(t_run_start + 15.0, time.time() + 8.0))
                last_sec = -1
                while time.time() < countdown_end and not self._stop_evt.is_set() and not self._release_evt.is_set():
                    if gz_proc.poll() is not None:
                        raise RuntimeError(f"Gazebo đóng trước khi chạy (rc={gz_proc.returncode}).")
                    rem_sec = max(1, int(math.ceil(countdown_end - time.time())))
                    if rem_sec != last_sec:
                        last_sec = rem_sec
                        if on_status:
                            on_status(f"Đợi hiển thị Gazebo 3D — bắt đầu SITL sau {rem_sec} s (hoặc bấm 'Thả ngay')...")
                    time.sleep(0.05)
                if on_ready_to_release:
                    on_ready_to_release(False)
                if self._stop_evt.is_set():
                    return WindLandingResult("STOPPED", 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg="Đã dừng bởi người dùng.")
                _set_world_paused(node, world_name, paused=False, env=env)
            else:
                t_wait = time.time() + 18.0
                while time.time() < t_wait and not self._stop_evt.is_set():
                    if gz_proc.poll() is not None:
                        raise RuntimeError(f"Gazebo thoát sớm (rc={gz_proc.returncode}). Xem {gz_log}")
                    with lock:
                        if pose_samples:
                            break
                    time.sleep(0.05)

            if self._stop_evt.is_set():
                return WindLandingResult("STOPPED", 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg="Đã dừng bởi người dùng.")

            # Prepare ArduPilot SITL -I 2 with boot-time AC_PrecLand parameters.
            if SITL_TMP_I2.exists():
                shutil.rmtree(SITL_TMP_I2, ignore_errors=True)
            SITL_TMP_I2.mkdir(parents=True, exist_ok=True)
            plnd_parm = SITL_TMP_I2 / "precland.parm"
            parm_lines = [
                "PLND_ENABLED 1",
                "PLND_TYPE 1",
                "PLND_EST_TYPE 1",
                "PLND_LAG 0.06",
                "PLND_XY_DIST_MAX 0.35",
                "PLND_ALT_MIN 0.10",
                "PLND_ALT_MAX 8.0",
                "PLND_STRICT 1",
                "PLND_TIMEOUT 4.0",
                "ATC_ANGLE_MAX 28.0",
                "LAND_SPEED 30",
                "LAND_SPEED_HIGH 50",
                "LAND_ALT_LOW 100",
                "LAND_REPOSITION 0",
                "WPNAV_SPEED_DN 40",
                "DISARM_DELAY 10",
            ]
            if ext_spec is not None:
                parm_lines.extend([
                    "SERIAL2_PROTOCOL 2",
                    "SERIAL2_BAUD 921",
                    "SR2_POSITION 50",
                    "SR2_EXTRA1 50",
                    "SR2_EXTRA3 10",
                    "SR2_RC_CHAN 10",
                    "GUID_TIMEOUT 2.0",
                ])
                if ext_spec.control_mode == "full_offboard":
                    # GUID_OPTIONS=16 (DoNotStabilizePositionXY) prevents competing blind pos hold
                    # while DOB-MPC drives velocity+accel feedforward in GUIDED.
                    parm_lines.extend(["GUID_OPTIONS 16", "WP_YAW_BEHAVIOR 0"])
            plnd_parm.write_text("\n".join(parm_lines) + "\n", encoding="utf-8")

            sitl_cmd = [
                str(ARDUCOPTER_BIN), "-w", "--model", "JSON", "--speedup", "1",
                "--slave", "0", "--defaults", f"{PARAM_DEFAULTS},{plnd_parm}",
                "--sim-address=127.0.0.1", "-I2",
            ]
            if ext_spec is not None:
                sitl_cmd.extend(["--serial2", "udpclient:127.0.0.1:14560"])

            ext_stats: dict[str, Any] = {
                "tgt": 0, "fp": 0, "ids": [],
                "fsm": "", "reproj": 0.0,
                "d_hat": (0.0, 0.0, 0.0), "u_d": (0.0, 0.0, 0.0), "qp_ms": 0.0,
            }
            if TAB3_HUD_PATH.exists():
                try:
                    TAB3_HUD_PATH.unlink()
                except Exception:
                    pass
            cam_yaml = dock_yaml = land_yaml = None
            if ext_spec is not None:
                cam_yaml, dock_yaml, land_yaml = _write_tab3_core_configs(cfg, GUI_TMP_TAB3)

            def _launch_ext_controller() -> None:
                assert ext_spec is not None and cam_yaml and dock_yaml and land_yaml
                ctrl_cmd = list(ext_spec.command) + [
                    "--camera-source", "gazebo",
                    "--gazebo-topic", "/gui/tab3_cam/image",
                    "--gazebo-partition", partition,
                    "--mavlink-udp-port", "14560",
                    "--camera-config", str(cam_yaml),
                    "--dock-config", str(dock_yaml),
                    "--landing-config", str(land_yaml),
                ]
                if cfg.open_gz_gui and cfg.enable_hud_preview and getattr(ext_spec, "supports_hud_gz_topic", False):
                    ctrl_cmd.extend(["--hud-gz-topic", TAB3_HUD_GZ_TOPIC])
                elif cfg.enable_hud_preview and not cfg.open_gz_gui and getattr(ext_spec, "supports_hud_file", False):
                    ctrl_cmd.extend(["--hud-file", str(TAB3_HUD_PATH)])
                elif cfg.enable_hud_preview and not getattr(ext_spec, "supports_hud_gz_topic", False) and getattr(ext_spec, "supports_hud_file", False):
                    ctrl_cmd.extend(["--hud-file", str(TAB3_HUD_PATH)])
                ctrl_env = make_clean_gz_env(partition=partition, extra_model_dirs=[GUI_TMP_TAB3])
                ctrl_proc = subprocess.Popen(
                    ctrl_cmd,
                    env=ctrl_env,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    start_new_session=True,
                )
                with self._proc_lock:
                    self._ctrl_proc = ctrl_proc

                def _read_ctrl() -> None:
                    with ctrl_log.open("w", encoding="utf-8") as lf:
                        assert ctrl_proc.stdout is not None
                        for raw_line in ctrl_proc.stdout:
                            lf.write(raw_line)
                            lf.flush()
                            if "[CTRL]" in raw_line:
                                mt = re.search(r"\btgt=(\d+)", raw_line)
                                mf = re.search(r"\bfp=(\d+)", raw_line)
                                mi = re.search(r"\bids=\[([0-9,]*)\]", raw_line)
                                mfsm = re.search(r"\bfsm=(\S+)", raw_line)
                                mrep = re.search(r"\breproj=([0-9.]+)", raw_line)
                                mdh = re.search(r"\bd_hat=\(([+-]?[0-9.]+),([+-]?[0-9.]+),([+-]?[0-9.]+)\)", raw_line)
                                mud = re.search(r"\bu_d=\(([+-]?[0-9.]+),([+-]?[0-9.]+),([+-]?[0-9.]+)\)", raw_line)
                                mqp = re.search(r"\bqp_ms=([0-9.]+)", raw_line)
                                with lock:
                                    if mt:
                                        ext_stats["tgt"] = int(mt.group(1))
                                    if mf:
                                        ext_stats["fp"] = int(mf.group(1))
                                    if mi:
                                        ext_stats["ids"] = [int(v) for v in mi.group(1).split(",") if v.isdigit()]
                                    if mfsm:
                                        ext_stats["fsm"] = mfsm.group(1)
                                    if mrep:
                                        ext_stats["reproj"] = float(mrep.group(1))
                                    if mdh:
                                        ext_stats["d_hat"] = (float(mdh.group(1)), float(mdh.group(2)), float(mdh.group(3)))
                                    if mud:
                                        ext_stats["u_d"] = (float(mud.group(1)), float(mud.group(2)), float(mud.group(3)))
                                    if mqp:
                                        ext_stats["qp_ms"] = float(mqp.group(1))

                threading.Thread(target=_read_ctrl, daemon=True).start()

            if ext_spec is not None and ext_spec.control_mode == "precland_target":
                if on_status:
                    on_status(f"Khởi chạy controller ngoài '{ext_spec.name}' (UDP :14560)...")
                _launch_ext_controller()
                time.sleep(0.3)

            if on_status:
                on_status(f"Khởi chạy ArduPilot SITL -I 2 ({ctrl_label}, cổng 9022/5780)...")
            with sitl_log.open("w", encoding="utf-8") as sitl_f:
                sitl_proc = subprocess.Popen(
                    sitl_cmd, cwd=str(SITL_TMP_I2), env=ORIG_ENV.copy(),
                    stdout=sitl_f, stderr=subprocess.STDOUT, start_new_session=True,
                )
            with self._proc_lock:
                self._sitl_proc = sitl_proc

            t_port = time.time() + 25.0
            while time.time() < t_port and not self._stop_evt.is_set():
                if sitl_proc.poll() is not None:
                    raise RuntimeError(f"ArduPilot SITL thoát sớm (rc={sitl_proc.returncode}). Xem {sitl_log}")
                if _is_tcp_port_listening(5780):
                    break
                time.sleep(0.10)
            else:
                if not self._stop_evt.is_set():
                    raise TimeoutError(f"Hết thời gian chờ SITL mở cổng 5780. Xem {sitl_log}")
            if self._stop_evt.is_set():
                return WindLandingResult("STOPPED", 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg="Đã dừng bởi người dùng.")

            time.sleep(0.05)
            mav = mavutil.mavlink_connection("tcp:127.0.0.1:5780", source_system=255)
            mav.wait_heartbeat(timeout=25)
            st = {"mode": "", "armed": False, "rel_alt": 0.0, "prearm": False, "ekf_gps": False}

            def _drain() -> None:
                while True:
                    m = mav.recv_match(blocking=False)
                    if m is None:
                        break
                    mt = m.get_type()
                    if (
                        mt == "HEARTBEAT"
                        and m.type != mavutil.mavlink.MAV_TYPE_GCS
                        and m.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID
                    ):
                        st["armed"] = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                        st["mode"] = mavutil.mode_string_v10(m)
                    elif mt == "SYS_STATUS":
                        pres = bool(m.onboard_control_sensors_present & MAV_SYS_STATUS_PREARM_CHECK)
                        hlth = bool(m.onboard_control_sensors_health & MAV_SYS_STATUS_PREARM_CHECK)
                        st["prearm"] = pres and hlth
                    elif mt == "GLOBAL_POSITION_INT":
                        st["rel_alt"] = float(m.relative_alt) / 1000.0
                    elif mt == "STATUSTEXT":
                        if "origin set" in m.text or "is using GPS" in m.text:
                            st["ekf_gps"] = True

            def _send_pos_ned(n: float, e: float, d: float, yaw_rad: float) -> None:
                mav.mav.set_position_target_local_ned_send(
                    0, mav.target_system, mav.target_component,
                    mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0b0000_1011_1111_1000,
                    n, e, d, 0, 0, 0, 0, 0, 0, yaw_rad, 0,
                )

            def _send_landing_target_from_flu(p_flu: tuple[float, float, float]) -> None:
                nonlocal targets_sent
                meas = flu_to_landing_target_frd(p_flu)
                if meas is None:
                    return
                mav.mav.landing_target_send(
                    int(time.time() * 1e6),
                    0,
                    mavutil.mavlink.MAV_FRAME_BODY_FRD,
                    meas.angle_x_rad,
                    meas.angle_y_rad,
                    meas.distance_m,
                    0.0,
                    0.0,
                    meas.x_frd_m,
                    meas.y_frd_m,
                    meas.z_frd_m,
                    (1.0, 0.0, 0.0, 0.0),
                    mavutil.mavlink.LANDING_TARGET_TYPE_VISION_FIDUCIAL,
                    1,
                )
                targets_sent += 1

            last_cam_seq = [-1]
            last_ids: list[int] = []
            last_hud_write = [0.0]

            def _maybe_send_target(lp: tuple[float, float, float, float, float, float, float]) -> None:
                nonlocal aruco_fp
                if cfg.feedback_mode == "gt_ekf":
                    R_wb = rpy_to_rot(math.radians(lp[4]), math.radians(lp[5]), math.radians(lp[6]))
                    p_drone_w = np.array([lp[1], lp[2], lp[3]], dtype=np.float64)
                    p_tgt_w = np.array([0.0, 0.0, cfg.dock.floor_z_m], dtype=np.float64)
                    p_flu = R_wb.T @ (p_tgt_w - p_drone_w)
                    _send_landing_target_from_flu((float(p_flu[0]), float(p_flu[1]), float(p_flu[2])))
                elif vision_engine is not None:
                    with lock:
                        seq = cam_count[0]
                        frm = latest_cam[0]
                    if frm is not None and seq != last_cam_seq[0]:
                        last_cam_seq[0] = seq
                        gt_xyz = (lp[1], lp[2], max(0.0, lp[3] - cfg.dock.floor_z_m))
                        est = vision_engine.estimate_and_draw(frm, gt_xyz, VisionNoiseConfig())
                        aruco_fp += int(est["false_positives"])
                        last_ids[:] = list(est["detected_ids"])
                        with lock:
                            ext_stats["ids"] = list(last_ids)
                            ext_stats["fp"] = aruco_fp
                            ext_stats["reproj"] = float(est.get("reproj_px") or 0.0)
                        if cfg.enable_hud_preview:
                            hud_bgr = est.get("hud_bgr")
                            if hud_bgr is not None:
                                if hud_pub is not None:
                                    hud_pub.publish(_make_gz_image_msg_from_bgr(hud_bgr))
                                elif not cfg.open_gz_gui and (time.time() - last_hud_write[0]) >= 0.12:
                                    last_hud_write[0] = time.time()
                                    thumb = cv2.resize(hud_bgr, (640, 360), interpolation=cv2.INTER_AREA)
                                    tmp_p = str(TAB3_HUD_PATH) + ".tmp.jpg"
                                    if cv2.imwrite(tmp_p, thumb, [cv2.IMWRITE_JPEG_QUALITY, 82]):
                                        os.replace(tmp_p, str(TAB3_HUD_PATH))
                        if est["pnp_ok"] and "p_dock_floor_in_body_flu" in est:
                            _send_landing_target_from_flu(est["p_dock_floor_in_body_flu"])

            def _emit(lp: tuple[float, float, float, float, float, float, float]) -> None:
                with lock:
                    ge_c = list(latest_ge)
                    w_c = list(latest_wind)
                    ext_c = dict(ext_stats)
                if on_sample:
                    on_sample({
                        "pose": lp,
                        "ge": ge_c,
                        "wind": w_c,
                        "mode": st["mode"],
                        "armed": st["armed"],
                        "ids": list(last_ids),
                        "ext": ext_c,
                        "hud_path": str(TAB3_HUD_PATH),
                    })

            mav.mav.request_data_stream_send(
                mav.target_system, mav.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1
            )
            if on_status:
                on_status("Đợi ArduPilot EKF / PreArm sẵn sàng...")
            t_pre = time.time() + 45.0
            while time.time() < t_pre and not self._stop_evt.is_set():
                _drain()
                if st["prearm"] and st["ekf_gps"]:
                    break
                time.sleep(0.1)

            # Phase 1: Takeoff in GUIDED to h_approach
            guided_id = mav.mode_mapping()["GUIDED"]
            land_id = mav.mode_mapping()["LAND"]
            mav.mav.set_mode_send(mav.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, guided_id)
            t_m = time.time() + 8.0
            while time.time() < t_m and not self._stop_evt.is_set():
                _drain()
                if st["mode"] == "GUIDED":
                    break
                time.sleep(0.1)

            mav.mav.command_long_send(
                mav.target_system, mav.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0,
            )
            t_arm = time.time() + 12.0
            while time.time() < t_arm and not self._stop_evt.is_set():
                _drain()
                if st["armed"]:
                    break
                time.sleep(0.1)
            if not st["armed"] and not self._stop_evt.is_set():
                raise RuntimeError(f"Không thể ARM SITL (prearm={st['prearm']}, mode={st['mode']}). Xem {sitl_log}")

            if on_status:
                on_status(f"Đã ARM — đang cất cánh lên {cfg.h_approach_m:.2f} m...")
            mav.mav.command_long_send(
                mav.target_system, mav.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, float(cfg.h_approach_m),
            )
            t_to = time.time() + 28.0
            t_to_start = time.time()
            retried_to = False
            last_emit = 0.0
            while time.time() < t_to and not self._stop_evt.is_set():
                _drain()
                if not st["armed"]:
                    mav.mav.command_long_send(
                        mav.target_system, mav.target_component,
                        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0,
                    )
                    time.sleep(0.4)
                    mav.mav.command_long_send(
                        mav.target_system, mav.target_component,
                        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, float(cfg.h_approach_m),
                    )
                    time.sleep(0.4)
                elif (not retried_to) and (time.time() - t_to_start > 3.5) and st["rel_alt"] < 0.25:
                    mav.mav.command_long_send(
                        mav.target_system, mav.target_component,
                        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, float(cfg.h_approach_m),
                    )
                    retried_to = True
                with lock:
                    lp = pose_samples[-1] if pose_samples else None
                if lp is not None and (time.time() - last_emit) >= 0.05:
                    last_emit = time.time()
                    _emit(lp)
                if st["rel_alt"] >= cfg.h_approach_m - 0.18:
                    break
                time.sleep(0.05)

            # Phase 2: Stabilize over dock center & pre-lock AC_PrecLand Kalman filter
            target_n = 0.0
            target_e = 0.0
            target_yaw = math.pi / 2.0  # 0 deg FLU (aligned with dock +X)
            if on_status:
                on_status("Ổn định trên tâm dock & khóa LANDING_TARGET cho AC_PrecLand...")
            t_pos = time.time() + 10.0
            last_tgt = 0.0
            while time.time() < t_pos and not self._stop_evt.is_set():
                _drain()
                _send_pos_ned(target_n, target_e, -cfg.h_approach_m, target_yaw)
                with lock:
                    lp = pose_samples[-1] if pose_samples else None
                if lp is not None:
                    if (time.time() - last_tgt) >= 0.065:
                        last_tgt = time.time()
                        _maybe_send_target(lp)
                    if (time.time() - last_emit) >= 0.05:
                        last_emit = time.time()
                        _emit(lp)
                    if math.hypot(lp[1] - target_e, lp[2] - target_n) < 0.15 and abs(lp[3] - cfg.h_approach_m) < 0.20:
                        break
                time.sleep(0.04)

            t_lock = time.time() + (5.0 if ext_spec is not None and ext_spec.control_mode == "precland_target" else 1.5)
            ext_locked_at: float | None = None
            while time.time() < t_lock and not self._stop_evt.is_set():
                _drain()
                _send_pos_ned(target_n, target_e, -cfg.h_approach_m, target_yaw)
                with lock:
                    lp = pose_samples[-1] if pose_samples else None
                    etgt = ext_stats["tgt"]
                    last_ids[:] = list(ext_stats["ids"]) if ext_spec is not None else last_ids
                if ext_spec is not None and ext_spec.control_mode == "precland_target":
                    if etgt > 0:
                        if ext_locked_at is None:
                            ext_locked_at = time.time()
                        elif (time.time() - ext_locked_at) >= 1.5:
                            break
                elif lp is not None and (time.time() - last_tgt) >= 0.065:
                    last_tgt = time.time()
                    _maybe_send_target(lp)
                time.sleep(0.03)

            # Clear pre-landing trajectory so charts focus sharply on Precision Landing descent
            with lock:
                t_land_start = pose_samples[-1][0] if pose_samples else 0.0
                pose_samples.clear()

            # Phase 3: Native ArduPilot LAND (Precision Landing) OR full_offboard handoff
            mav.mav.param_set_send(
                mav.target_system, mav.target_component, b"DISARM_DELAY", 2.0,
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )
            is_full_offboard = ext_spec is not None and ext_spec.control_mode == "full_offboard"
            if is_full_offboard and use_hud_gz:
                try:
                    banner_node = gzt.Node(opts)
                    banner_pub = banner_node.advertise(TAB3_HUD_GZ_TOPIC, Image)
                    banner_bgr = _make_hud_status_banner_bgr(
                        f"OpenCV HUD: {ctrl_label}",
                        "Takeoff -> Hover complete | Starting live MPC HUD stream...",
                    )
                    banner_pub.publish(_make_gz_image_msg_from_bgr(banner_bgr))
                    time.sleep(0.15)
                    del banner_pub
                    del banner_node
                except Exception:
                    pass
            if is_full_offboard:
                if on_status:
                    on_status(f"Nhường toàn quyền MAVLink (:14560) cho '{ext_spec.name}' (full_offboard)...")
                _launch_ext_controller()
                t_land_dl = time.time() + 60.0
            else:
                if on_status:
                    on_status(f"Chuyển chế độ LAND ({ctrl_label}) — đang hạ cánh trong gió...")
                mav.mav.set_mode_send(mav.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, land_id)
                t_land_dl = time.time() + 45.0

            last_mode_send = time.time()
            while time.time() < t_land_dl and not self._stop_evt.is_set():
                _drain()
                if (not is_full_offboard) and st["mode"] != "LAND" and (time.time() - last_mode_send) >= 1.0:
                    mav.mav.set_mode_send(mav.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, land_id)
                    last_mode_send = time.time()
                with lock:
                    lp = pose_samples[-1] if pose_samples else None
                    if ext_spec is not None:
                        targets_sent = ext_stats["tgt"]
                        aruco_fp = ext_stats["fp"]
                        last_ids[:] = list(ext_stats["ids"])
                if lp is not None:
                    tilt = max(abs(lp[4]), abs(lp[5]))
                    max_tilt_deg = max(max_tilt_deg, tilt)
                    yaw_err = abs(((lp[6] + 180.0) % 360.0) - 180.0)
                    max_yaw_err_deg = max(max_yaw_err_deg, yaw_err)
                    if ext_spec is None and (time.time() - last_tgt) >= 0.065:
                        last_tgt = time.time()
                        _maybe_send_target(lp)
                    if (time.time() - last_emit) >= 0.05:
                        last_emit = time.time()
                        _emit(lp)
                    h_fl = lp[3] - cfg.dock.floor_z_m
                    if cfg.active_h_cut and h_fl <= cfg.h_cut_m:
                        if on_status:
                            on_status(f"Cắt motor chủ động tại h = {h_fl*1000:.1f} mm...")
                        for _ in range(12):
                            mav.mav.command_long_send(
                                mav.target_system, mav.target_component,
                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                0, FORCE_DISARM_MAGIC, 0, 0, 0, 0, 0,
                            )
                            _drain()
                            if not st["armed"]:
                                break
                            time.sleep(0.05)
                        break
                if not st["armed"]:
                    break
                time.sleep(0.03)

            # Settle 1.8 s after touchdown/disarm
            t_set = time.time() + 1.8
            while time.time() < t_set and not self._stop_evt.is_set():
                _drain()
                with lock:
                    lp = pose_samples[-1] if pose_samples else None
                if lp is not None and (time.time() - last_emit) >= 0.06:
                    last_emit = time.time()
                    _emit(lp)
                time.sleep(0.05)

            if self._stop_evt.is_set():
                return WindLandingResult("STOPPED", 0, 0, 0, 0, 0, 0, 0, 0, 0, error_msg="Đã dừng bởi người dùng.")

            with lock:
                traj = list(pose_samples)
            if not traj:
                raise RuntimeError("Không nhận được dữ liệu pose trong pha hạ cánh.")

            t_f, xf, yf, zf, rf, pf, ywf = traj[-1]
            land_dt = max(0.0, t_f - t_land_start)
            min_g_all, min_p_all = 999.0, 999.0
            for smp in traj[::max(1, len(traj) // 120)]:
                mg, mp = evaluate_clearances(cfg.drone, cfg.dock, smp[1], smp[2], smp[3], smp[4], smp[5], smp[6])
                min_g_all = min(min_g_all, mg)
                min_p_all = min(min_p_all, mp)

            outcome = classify_outcome(cfg.dock, xf, yf, zf, rf, pf, ywf, min_g_all, min_p_all)
            trial_succeeded = True
            return WindLandingResult(
                outcome=outcome,
                land_time_s=round(land_dt, 2),
                x_f_m=round(xf, 5),
                y_f_m=round(yf, 5),
                z_f_m=round(zf, 5),
                roll_f_deg=round(rf, 2),
                pitch_f_deg=round(pf, 2),
                yaw_f_deg=round(ywf, 2),
                min_gimbal_clr_mm=round(min_g_all, 2),
                min_prop_clr_mm=round(min_p_all, 2),
                controller_name=ctrl_label,
                max_tilt_deg=round(max_tilt_deg, 2),
                max_yaw_err_deg=round(max_yaw_err_deg, 2),
                peak_wind_mps=round(peak_wind_mps, 2),
                peak_wind_force_n=round(peak_wind_force_n, 2),
                peak_wind_tau_z_nm=round(peak_wind_tau_z_nm, 4),
                peak_fz_ige_n=round(peak_fz_ige, 2),
                peak_tau_rec_nm=round(peak_tau_rec, 3),
                targets_sent=targets_sent,
                aruco_fp=aruco_fp,
                trajectory=traj,
            )

        except Exception as exc:
            return WindLandingResult("ERROR", 0, 0, 0, 0, 0, 0, 0, 0, 0, controller_name=ctrl_label, error_msg=str(exc))
        finally:
            if on_ready_to_release:
                on_ready_to_release(False)
            if mav is not None:
                try:
                    mav.close()
                except Exception:
                    pass
            with self._proc_lock:
                ctrl_proc = self._ctrl_proc
                sitl_proc = self._sitl_proc
                self._ctrl_proc = None
                self._sitl_proc = None
            kill_proc_group(ctrl_proc)
            kill_proc_group(sitl_proc)
            if cfg.open_gz_gui and trial_succeeded and not self._stop_evt.is_set():
                _set_world_paused(node, world_name, paused=True, retries=3, env=env)
            else:
                with self._proc_lock:
                    gz_proc = self._gz_proc
                    self._gz_proc = None
                kill_proc_group(gz_proc)

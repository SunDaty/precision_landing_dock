"""[BƯỚC 2] Nạp cấu hình từ 4 file YAML vào các đối tượng dữ liệu (dataclass) có kiểu rõ ràng.

Thay vì ghi cứng con số trong code, mọi thông số camera, tọa độ 7 thẻ ArUco,
cổng MAVLink và ngưỡng an toàn đều đọc từ precision_landing_core/config/*.yaml.
Xem giải thích từng tham số tại STUDY_GUIDE_REAL_SYSTEM.md (Bước 1, Bước 2 & Phần 3).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml


# Hồ sơ 1 thẻ ArUco trên bệ đáp (tọa độ tâm tính theo hệ dock_base FLU, đơn vị mét).
@dataclass(frozen=True)
class ArucoTagConfig:
    tag_id: int
    name: str
    tier: str
    center_xyz: tuple[float, float, float]
    black_side_m: float  # CHỈ đo phần ô vuông màu đen (không tính viền trắng xung quanh).


# Toàn bộ cấu hình bệ đáp: tên từ điển ArUco, độ cao mặt sàn rãnh, danh sách 7 thẻ & bộ dò.
@dataclass(frozen=True)
class DockArucoConfig:
    dock_name: str
    aruco_dict: str
    floor_z_m: float
    slot_width_m: float
    tags: dict[int, ArucoTagConfig]
    min_marker_perimeter_rate: float = 0.006
    corner_refine_win_size: int = 5
    corner_refine_max_iter: int = 30


@dataclass(frozen=True)
class CameraSourceConfig:
    source_type: str = "opencv"  # opencv | rtsp | csi | image | gazebo
    device: int | str = 0
    rtsp_url: str = ""
    gazebo_topic: str = "/xb_drone/camera/image"
    image_path: str = ""


# Toàn bộ thông số camera: độ phân giải, ma trận nội tại K, độ méo & vị trí gắn trên thân drone.
@dataclass(frozen=True)
class CameraConfig:
    profile_name: str
    width: int
    height: int
    fps: float
    hfov_rad: float
    K: np.ndarray
    dist_coeffs: np.ndarray
    p_cam_in_body: np.ndarray
    R_body_to_cam: np.ndarray
    source: CameraSourceConfig = field(default_factory=CameraSourceConfig)
    gimbal_mounted: bool = False
    provisional: bool = True


# Cổng nối Pixhawk (UART/USB/TCP), tốc độ baud, ID hệ thống (245) và tần số gửi mục tiêu (15 Hz).
@dataclass(frozen=True)
class MavlinkConfig:
    connection: str = "/dev/ttyAMA0"
    baud: int = 921600
    source_system: int = 245
    target_rate_hz: float = 15.0


# Ngưỡng của 6 cổng an toàn trong PrecLandBridge (xem Bước 7).
@dataclass(frozen=True)
class PrecLandConfig:
    max_reproj_px: float = 4.5
    max_range_m: float = 8.0
    min_range_m: float = 0.02
    stale_timeout_s: float = 0.5
    send_only_in_land_mode: bool = False
    allow_rc_override_pause: bool = True
    rc_override_channel: int = 7
    rc_override_pwm_min: int = 1700


# Cờ bảo vệ cắt motor chủ động (mặc định TẮT cho tới khi gắn & kiểm chứng LiDAR 1D thật).
@dataclass(frozen=True)
class SafetyConfig:
    enable_active_cutoff: bool = False
    h_cut_m: float = 0.045
    max_xy_err_m: float = 0.05
    require_rangefinder_for_cutoff: bool = True


@dataclass(frozen=True)
class LandingRuntimeConfig:
    mavlink: MavlinkConfig = field(default_factory=MavlinkConfig)
    precland: PrecLandConfig = field(default_factory=PrecLandConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)


def default_config_dir() -> Path:
    """Resolve precision_landing_core/config/ relative to this module."""
    return Path(__file__).resolve().parents[2] / "config"


def _read_yaml(path: Path) -> dict[str, Any]:
    with Path(path).open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"Expected YAML mapping at {path}, got {type(data).__name__}")
    return data


def load_camera_config(path: Path) -> CameraConfig:
    raw = _read_yaml(path)
    src_raw = raw.get("source") or {}
    img_raw = raw.get("image") or {}
    intr_raw = raw.get("intrinsics") or {}
    ext_raw = raw.get("extrinsics_body_flu") or {}

    w = int(img_raw.get("width", 2560))
    h = int(img_raw.get("height", 1440))
    fps = float(img_raw.get("fps", 15.0))
    hfov_rad = float(intr_raw.get("hfov_rad", 1.3962634))

    # Nếu YAML chưa khai báo tiêu cự pixel (fx=0), ước lượng từ góc mở ngang (HFOV) theo mô hình lỗ kim.
    fx_val = float(intr_raw.get("fx", 0.0) or 0.0)
    fy_val = float(intr_raw.get("fy", 0.0) or 0.0)
    if fx_val <= 0.0:
        fx_val = (w / 2.0) / math.tan(hfov_rad / 2.0)
    if fy_val <= 0.0:
        fy_val = fx_val
    cx_val = float(intr_raw.get("cx", w / 2.0))
    cy_val = float(intr_raw.get("cy", h / 2.0))

    # Ma trận nội tại K (3x3) & hệ số méo ống kính (cần calib lại bằng bảng ChArUco trước khi bay thật).
    K = np.array(
        [[fx_val, 0.0, cx_val], [0.0, fy_val, cy_val], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    dist_list = intr_raw.get("dist_coeffs") or [0.0, 0.0, 0.0, 0.0, 0.0]
    dist = np.array(dist_list, dtype=np.float64).reshape(-1, 1)

    # Ngoại tại: vị trí gốc camera so với tâm drone (m) & ma trận quay từ Body FLU -> OpenCV Camera.
    p_cam = np.array(ext_raw.get("position_m") or [0.0, 0.0, 0.0], dtype=np.float64).reshape(3)
    R_bc = np.array(
        ext_raw.get("R_body_to_cam")
        or [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
        dtype=np.float64,
    ).reshape(3, 3)

    return CameraConfig(
        profile_name=str(raw.get("profile_name", path.stem)),
        width=w,
        height=h,
        fps=fps,
        hfov_rad=hfov_rad,
        K=K,
        dist_coeffs=dist,
        p_cam_in_body=p_cam,
        R_body_to_cam=R_bc,
        source=CameraSourceConfig(
            source_type=str(src_raw.get("type", "opencv")).lower(),
            device=src_raw.get("device", 0),
            rtsp_url=str(src_raw.get("rtsp_url", "")),
            gazebo_topic=str(src_raw.get("gazebo_topic", "/xb_drone/camera/image")),
            image_path=str(src_raw.get("image_path", "")),
        ),
        gimbal_mounted=bool(ext_raw.get("gimbal_mounted", False)),
        provisional=bool(raw.get("provisional", True)),
    )


def load_dock_config(path: Path) -> DockArucoConfig:
    raw = _read_yaml(path)
    det_raw = raw.get("detector") or {}
    tags_raw = raw.get("tags") or {}
    tags: dict[int, ArucoTagConfig] = {}
    for tid_key, item in tags_raw.items():
        tid = int(tid_key)
        cxyz = item.get("center_xyz") or [0.0, 0.0, 0.0]
        tags[tid] = ArucoTagConfig(
            tag_id=tid,
            name=str(item.get("name", f"TAG_{tid}")),
            tier=str(item.get("tier", "tier1_corner")),
            center_xyz=(float(cxyz[0]), float(cxyz[1]), float(cxyz[2])),
            black_side_m=float(item["black_side_m"]),
        )
    # Bảo vệ khởi động: không cho phép chạy nếu YAML bệ đáp thiếu toàn bộ thẻ ArUco.
    if not tags:
        raise ValueError(f"Dock config {path} defines no ArUco tags.")
    return DockArucoConfig(
        dock_name=str(raw.get("dock_name", path.stem)),
        aruco_dict=str(raw.get("aruco_dict", "DICT_ARUCO_MIP_36h12")),
        floor_z_m=float(raw.get("floor_z_m", 0.012)),
        slot_width_m=float(raw.get("slot_width_m", 0.086)),
        tags=tags,
        min_marker_perimeter_rate=float(det_raw.get("min_marker_perimeter_rate", 0.006)),
        corner_refine_win_size=int(det_raw.get("corner_refine_win_size", 5)),
        corner_refine_max_iter=int(det_raw.get("corner_refine_max_iter", 30)),
    )


def load_landing_config(path: Path) -> LandingRuntimeConfig:
    raw = _read_yaml(path)
    mv = raw.get("mavlink") or {}
    pl = raw.get("precland") or {}
    sf = raw.get("safety") or {}
    return LandingRuntimeConfig(
        mavlink=MavlinkConfig(
            connection=str(mv.get("connection", "/dev/ttyAMA0")),
            baud=int(mv.get("baud", 921600)),
            source_system=int(mv.get("source_system", 245)),
            target_rate_hz=max(1.0, float(mv.get("target_rate_hz", 15.0))),
        ),
        precland=PrecLandConfig(
            max_reproj_px=float(pl.get("max_reproj_px", 4.5)),
            max_range_m=float(pl.get("max_range_m", 8.0)),
            min_range_m=float(pl.get("min_range_m", 0.02)),
            stale_timeout_s=float(pl.get("stale_timeout_s", 0.5)),
            send_only_in_land_mode=bool(pl.get("send_only_in_land_mode", False)),
            allow_rc_override_pause=bool(pl.get("allow_rc_override_pause", True)),
            rc_override_channel=int(pl.get("rc_override_channel", 7)),
            rc_override_pwm_min=int(pl.get("rc_override_pwm_min", 1700)),
        ),
        safety=SafetyConfig(
            enable_active_cutoff=bool(sf.get("enable_active_cutoff", False)),
            h_cut_m=float(sf.get("h_cut_m", 0.045)),
            max_xy_err_m=float(sf.get("max_xy_err_m", 0.05)),
            require_rangefinder_for_cutoff=bool(sf.get("require_rangefinder_for_cutoff", True)),
        ),
    )

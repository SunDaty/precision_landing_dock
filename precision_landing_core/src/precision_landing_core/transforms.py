"""[BƯỚC 3] Toán học đổi hệ trục tọa độ (FLU <-> FRD <-> RPY/Quaternion) & MAVLink LANDING_TARGET.

Đọc file này trước khi đọc thuật toán ArUco để không bao giờ bị nhầm dấu (+ / -):
  - Body FLU (nội bộ dự án, CAD, Gazebo): +X Trước (Forward), +Y Trái (Left),  +Z Lên (Up)
  - Body FRD (ArduPilot / MAVLink):        +X Trước (Forward), +Y Phải (Right), +Z Xuống (Down)
Xem giải thích trực quan tại STUDY_GUIDE_REAL_SYSTEM.md (Bước 3).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np


def wrap_rad(angle_rad: float) -> float:
    """Wrap angle in radians into [-pi, pi)."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def rpy_deg_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[float, float, float, float]:
    """Return (w, x, y, z) quaternion from intrinsic XYZ / extrinsic RPY degrees."""
    r = math.radians(roll_deg) * 0.5
    p = math.radians(pitch_deg) * 0.5
    y = math.radians(yaw_deg) * 0.5
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qw, qx, qy, qz


def quat_to_rpy_deg(qw: float, qx: float, qy: float, qz: float) -> tuple[float, float, float]:
    """Convert (w, x, y, z) quaternion to (roll, pitch, yaw) in degrees."""
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def rpy_to_rot(roll_rad: float, pitch_rad: float, yaw_rad: float) -> np.ndarray:
    """Return 3x3 rotation matrix R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def flu_to_frd(v_flu: Sequence[float]) -> tuple[float, float, float]:
    """Convert a vector from body FLU (+X Fwd, +Y Left, +Z Up) to body FRD (+X Fwd, +Y Right, +Z Down)."""
    # Giữ nguyên trục trước (+X), đổi dấu trục ngang (+Y Trái -> +Y Phải) và trục đứng (+Z Lên -> +Z Xuống).
    return float(v_flu[0]), -float(v_flu[1]), -float(v_flu[2])


@dataclass(frozen=True)
class LandingTargetMeasurement:
    """Target vector & bearing angles ready for MAVLink LANDING_TARGET (MAV_FRAME_BODY_FRD)."""

    # Tọa độ tâm bệ đáp tính từ tâm drone theo hệ FRD (mét).
    x_frd_m: float
    y_frd_m: float
    z_frd_m: float
    # Khoảng cách thẳng từ drone tới tâm bệ đáp (mét).
    distance_m: float
    # Góc lệch phương ngang & dọc (radian) theo quy ước AC_PrecLand_MAVLink.
    angle_x_rad: float
    angle_y_rad: float


def flu_to_landing_target_frd(
    p_target_in_body_flu: Sequence[float],
    min_z_m: float = 0.01,
) -> LandingTargetMeasurement | None:
    """Convert target position expressed in body FLU frame to MAVLink BODY_FRD LANDING_TARGET.

    Returns None when the target is not strictly below the body plane (z_frd <= min_z_m)
    or distance is degenerate.
    """
    x_frd, y_frd, z_frd = flu_to_frd(p_target_in_body_flu)
    dist = math.sqrt(x_frd * x_frd + y_frd * y_frd + z_frd * z_frd)
    # Chặn nghiệm PnP lỗi/lật ngược (bệ đáp phải nằm hẳn PHÍA DƯỚI thân drone nên z_frd > min_z_m).
    if dist <= min_z_m or z_frd <= min_z_m:
        return None
    # Kiểm tra dấu nhanh: bệ ở BÊN PHẢI (y_frd > 0) -> angle_x > 0 (nghiêng phải).
    # Bệ ở PHÍA TRƯỚC mũi (x_frd > 0) -> angle_y < 0 (đúng quy ước ArduPilot).
    angle_x = math.atan2(y_frd, z_frd)
    angle_y = -math.atan2(x_frd, z_frd)
    return LandingTargetMeasurement(
        x_frd_m=x_frd,
        y_frd_m=y_frd,
        z_frd_m=z_frd,
        distance_m=dist,
        angle_x_rad=angle_x,
        angle_y_rad=angle_y,
    )

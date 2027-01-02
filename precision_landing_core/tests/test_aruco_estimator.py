"""Synthetic 2K rendering + ArUcoPoseEstimator (SQPNP) accuracy verification."""

from __future__ import annotations

import math

import cv2
import numpy as np
import pytest

from precision_landing_core.config_loader import (
    CameraConfig,
    DockArucoConfig,
    default_config_dir,
    load_camera_config,
    load_dock_config,
)
from precision_landing_core.transforms import rpy_to_rot
from precision_landing_core.vision.aruco_estimator import ArucoPoseEstimator


def render_synthetic_dock_bgr(
    dock: DockArucoConfig,
    cam: CameraConfig,
    p_body_in_dock: tuple[float, float, float],
    yaw_deg: float = 0.0,
    roll_deg: float = 0.0,
    pitch_deg: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Warp all 7 ArUco markers with white quiet zones onto a 2K BGR frame.

    Returns (bgr_image, expected_p_dock_floor_in_body_flu).
    """
    canvas = np.full((cam.height, cam.width, 3), 215, dtype=np.uint8)
    aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dock.aruco_dict))

    R_body_to_dock = rpy_to_rot(math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg))
    R_dock_to_body = R_body_to_dock.T
    p_body = np.array(p_body_in_dock, dtype=np.float64)
    p_dock_in_body = -(R_dock_to_body @ p_body)

    R_cd = cam.R_body_to_cam @ R_dock_to_body
    tvec = cam.R_body_to_cam @ (p_dock_in_body - cam.p_cam_in_body)
    rvec, _ = cv2.Rodrigues(R_cd)

    # Render markers largest-to-smallest with white quiet zone
    marker_px = 320
    pad = 40
    total_px = marker_px + 2 * pad
    src_inner = np.array(
        [[pad, pad], [pad + marker_px - 1, pad], [pad + marker_px - 1, pad + marker_px - 1], [pad, pad + marker_px - 1]],
        dtype=np.float32,
    )

    for tid, tag in sorted(dock.tags.items(), key=lambda kv: -kv[1].black_side_m):
        cx, cy, cz = tag.center_xyz
        hs = tag.black_side_m / 2.0
        corners_3d = np.array(
            [[cx + hs, cy + hs, cz], [cx + hs, cy - hs, cz], [cx - hs, cy - hs, cz], [cx - hs, cy + hs, cz]],
            dtype=np.float64,
        )
        proj, _ = cv2.projectPoints(corners_3d, rvec, tvec, cam.K, cam.dist_coeffs)
        dst_inner = proj.reshape(4, 2).astype(np.float32)

        # Skip tags completely outside viewport
        if (
            dst_inner[:, 0].max() < 0
            or dst_inner[:, 0].min() >= cam.width
            or dst_inner[:, 1].max() < 0
            or dst_inner[:, 1].min() >= cam.height
        ):
            continue

        patch = np.full((total_px, total_px), 255, dtype=np.uint8)
        m_img = cv2.aruco.generateImageMarker(aruco_dict, tid, marker_px)
        patch[pad : pad + marker_px, pad : pad + marker_px] = m_img
        patch_bgr = cv2.cvtColor(patch, cv2.COLOR_GRAY2BGR)

        H = cv2.getPerspectiveTransform(src_inner, dst_inner)
        warped = cv2.warpPerspective(
            patch_bgr, H, (cam.width, cam.height), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0)
        )
        mask = cv2.warpPerspective(
            np.full((total_px, total_px), 255, dtype=np.uint8),
            H,
            (cam.width, cam.height),
            flags=cv2.INTER_NEAREST,
            borderValue=0,
        )
        canvas[mask > 0] = warped[mask > 0]

    p_dock_floor_in_body = p_dock_in_body + (R_dock_to_body @ np.array([0.0, 0.0, dock.floor_z_m]))
    return canvas, p_dock_floor_in_body


@pytest.mark.parametrize(
    "h_floor,dx,dy,yaw_deg,max_xy_mm,max_z_mm,max_floor_mm",
    [
        # Non-coplanar 7-tag view (Tier 1 + Tier 2 + Tier 3)
        (1.10, 0.06, -0.04, 15.0, 2.0, 2.0, 2.0),
        # Coplanar inner-slot tags only [0, 5, 6]: mild lever-arm sensitivity (~4-5 mm in Gazebo too)
        (0.40, -0.02, 0.03, -10.0, 8.0, 4.0, 4.0),
    ],
)
def test_synthetic_2k_sqpnp_accuracy(
    h_floor: float,
    dx: float,
    dy: float,
    yaw_deg: float,
    max_xy_mm: float,
    max_z_mm: float,
    max_floor_mm: float,
) -> None:
    cfg_dir = default_config_dir()
    cam = load_camera_config(cfg_dir / "camera_xb_2k.yaml")
    dock = load_dock_config(cfg_dir / "dock_optimal_aruco.yaml")
    est_engine = ArucoPoseEstimator(dock, cam)

    p_body = (dx, dy, dock.floor_z_m + h_floor)
    bgr, expected_floor_flu = render_synthetic_dock_bgr(dock, cam, p_body, yaw_deg=yaw_deg)

    est = est_engine.estimate(bgr, timestamp_s=1.23, input_format="bgr")
    assert est.pnp_ok, f"PnP failed; detected={est.detected_ids}"
    assert est.false_positive_ids == []
    assert est.p_body_in_dock_flu is not None
    assert est.h_above_floor_m is not None
    assert est.p_dock_floor_in_body_flu is not None

    err_xy_mm = math.hypot(est.p_body_in_dock_flu[0] - dx, est.p_body_in_dock_flu[1] - dy) * 1000.0
    err_z_mm = abs(est.h_above_floor_m - h_floor) * 1000.0
    err_floor_vec_mm = float(np.linalg.norm(np.array(est.p_dock_floor_in_body_flu) - expected_floor_flu)) * 1000.0

    assert err_xy_mm < max_xy_mm, f"err_xy_mm={err_xy_mm:.2f}"
    assert err_z_mm < max_z_mm, f"err_z_mm={err_z_mm:.2f}"
    assert err_floor_vec_mm < max_floor_mm, f"err_floor_vec_mm={err_floor_vec_mm:.2f}"

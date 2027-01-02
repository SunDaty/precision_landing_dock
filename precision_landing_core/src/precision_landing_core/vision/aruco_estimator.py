"""[BƯỚC 4] Nhận diện nhiều thẻ ArUco không đồng phẳng & giải vị trí 3D bằng SOLVEPNP_SQPNP.

Không phụ thuộc Gazebo, PyQt5 hay matplotlib — dùng trực tiếp trên Raspberry Pi / Jetson / Mini PC.
Luồng xử lý mỗi khung hình (xem STUDY_GUIDE_REAL_SYSTEM.md, Bước 4):
  4.1 Xám hóa -> 4.2 Dò ArUco -> 4.3 Lọc ID lạ -> 4.4 Ghép 3D-2D
  -> 4.5 Giải solvePnP(SQPNP) -> 4.6 Kiểm tra sai số reproj_px -> 4.7 Đổi về tâm drone FLU.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from precision_landing_core.config_loader import CameraConfig, DockArucoConfig


@dataclass
class ArucoEstimate:
    timestamp_s: float = 0.0
    detected_ids: list[int] = field(default_factory=list)
    false_positive_ids: list[int] = field(default_factory=list)
    active_tiers: list[str] = field(default_factory=list)
    pnp_ok: bool = False
    method: str = "none"
    p_body_in_dock_flu: tuple[float, float, float] | None = None
    h_above_floor_m: float | None = None
    p_dock_in_body_flu: tuple[float, float, float] | None = None
    p_dock_floor_in_body_flu: tuple[float, float, float] | None = None
    R_dock_to_body: np.ndarray | None = None
    yaw_body_in_dock_rad: float | None = None
    reproj_px: float | None = None
    min_side_px: float | None = None
    max_side_px: float | None = None
    corners_by_id: dict[int, np.ndarray] = field(default_factory=dict)
    rvec: np.ndarray | None = None
    tvec: np.ndarray | None = None
    dock_center_px: tuple[float, float] | None = None


class ArucoPoseEstimator:
    """Multi-tag non-coplanar SOLVEPNP_SQPNP pose estimator driven by YAML configs."""

    def __init__(self, dock: DockArucoConfig, camera: CameraConfig) -> None:
        self.dock = dock
        self.camera = camera
        dict_id = getattr(cv2.aruco, dock.aruco_dict, cv2.aruco.DICT_ARUCO_MIP_36h12)
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)

        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.minMarkerPerimeterRate = dock.min_marker_perimeter_rate
        params.cornerRefinementWinSize = dock.corner_refine_win_size
        params.cornerRefinementMaxIterations = dock.corner_refine_max_iter
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, params)

    def tag_corners_dock(self, tag_id: int) -> np.ndarray:
        """Return 4x3 float64 tag corner coordinates (TL, TR, BR, BL) in dock_base FLU (m)."""
        # Thứ tự 4 góc PHẢI khớp đúng thứ tự pixel OpenCV detectMarkers trả về (TL, TR, BR, BL).
        # Nhìn từ trên xuống trong hệ dock FLU: +X hướng lên (Top), +Y hướng trái (Left).
        t = self.dock.tags[tag_id]
        cx, cy, cz = t.center_xyz
        hs = t.black_side_m / 2.0
        return np.array(
            [
                [cx + hs, cy + hs, cz],
                [cx + hs, cy - hs, cz],
                [cx - hs, cy - hs, cz],
                [cx - hs, cy + hs, cz],
            ],
            dtype=np.float64,
        )

    @staticmethod
    def _to_gray(frame: np.ndarray, input_format: str) -> np.ndarray:
        fmt = input_format.lower()
        if frame.ndim == 2 or fmt == "gray":
            return frame
        if fmt == "rgb":
            return cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
        return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    def estimate(
        self,
        frame: np.ndarray,
        timestamp_s: float = 0.0,
        input_format: str = "bgr",
        R_body_to_cam_override: np.ndarray | None = None,
    ) -> ArucoEstimate:
        # Bước 4.1: Chuyển sang ảnh xám (nhanh gấp 3 lần; lưu ý phân biệt đúng RGB và BGR).
        gray = self._to_gray(frame, input_format)
        # Bước 4.2: Tìm các ô vuông ArUco và giải mã ID + tinh chỉnh 4 góc dưới mức pixel.
        corners, ids, _ = self.detector.detectMarkers(gray)

        # Bước 4.3: Tách thẻ hợp lệ (có trong YAML: ID 0..6) và thẻ nhận nhầm (false_positive_ids).
        raw_ids = [int(i) for i in ids.ravel()] if (ids is not None and len(ids) > 0) else []
        valid_pairs = [
            (c.reshape(4, 2).astype(np.float64), tid)
            for c, tid in (zip(corners, raw_ids) if ids is not None else [])
            if tid in self.dock.tags
        ]
        fp_ids = [tid for tid in raw_ids if tid not in self.dock.tags]

        est = ArucoEstimate(
            timestamp_s=float(timestamp_s),
            detected_ids=sorted(set(tid for _, tid in valid_pairs)),
            false_positive_ids=fp_ids,
        )
        if not valid_pairs:
            return est

        tiers: set[str] = set()
        sides: list[float] = []
        corners_by_id: dict[int, np.ndarray] = {}
        for pts, tid in valid_pairs:
            tiers.add(self.dock.tags[tid].tier)
            side = float(np.mean([np.linalg.norm(pts[(k + 1) % 4] - pts[k]) for k in range(4)]))
            sides.append(side)
            corners_by_id[tid] = pts

        est.active_tiers = sorted(tiers)
        est.min_side_px = round(min(sides), 1)
        est.max_side_px = round(max(sides), 1)
        est.corners_by_id = corners_by_id

        # Bước 4.4: Xếp chồng toàn bộ góc 3D (hệ dock) và 2D (pixel ảnh) của các thẻ nhìn thấy.
        obj_pts = np.vstack([self.tag_corners_dock(tid) for _, tid in valid_pairs]).astype(np.float64)
        img_pts = np.vstack([pts for pts, _ in valid_pairs]).astype(np.float64)

        # Bước 4.5: Giải vị trí 3D bằng SOLVEPNP_SQPNP (tối ưu toàn cục, ổn định cho cả thẻ lệch tầng Z).
        ok, rvec, tvec = cv2.solvePnP(
            obj_pts, img_pts, self.camera.K, self.camera.dist_coeffs, flags=cv2.SOLVEPNP_SQPNP
        )
        method = "SQPNP" if len(valid_pairs) >= 2 else f"SQPNP(id={valid_pairs[0][1]})"

        # Dự phòng: nếu SQPNP lỗi hoặc cho vật ở sau lưng camera (tvec.z <= 0), thử ITERATIVE trên thẻ lớn nhất.
        if not ok or tvec[2, 0] <= 0.0:
            best_pts, best_tid = max(
                valid_pairs, key=lambda p: cv2.arcLength(p[0].astype(np.float32), True)
            )
            ok, rvec, tvec = cv2.solvePnP(
                self.tag_corners_dock(best_tid),
                best_pts,
                self.camera.K,
                self.camera.dist_coeffs,
                flags=cv2.SOLVEPNP_ITERATIVE,
            )
            if not ok or tvec[2, 0] <= 0.0:
                return est
            method = f"ITERATIVE(id={best_tid})"

        # Bước 4.6: Chiếu ngược các điểm 3D về ảnh để đo độ tin cậy (reproj_px càng nhỏ càng chính xác).
        proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, self.camera.K, self.camera.dist_coeffs)
        reproj = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img_pts, axis=1)))

        # Bước 4.7: Chuyển kết quả từ hệ OpenCV Camera -> hệ thân drone (cộng lệch camera p_cam_in_body = 12.26 cm).
        R_cd, _ = cv2.Rodrigues(rvec)
        R_bc = self.camera.R_body_to_cam if R_body_to_cam_override is None else np.asarray(R_body_to_cam_override, dtype=np.float64)
        R_dock_to_body = R_bc.T @ R_cd
        R_body_to_dock = R_dock_to_body.T
        p_dock_in_body = self.camera.p_cam_in_body + (R_bc.T @ tvec.reshape(3))
        p_body_in_dock = -(R_body_to_dock @ p_dock_in_body)
        # Điểm mục tiêu cuối cùng là TÂM SÀN RÃNH DOCK (0, 0, floor_z_m = 0.012 m), không phải gốc CAD Z=0.
        p_dock_floor_in_body = p_dock_in_body + (
            R_dock_to_body @ np.array([0.0, 0.0, self.dock.floor_z_m], dtype=np.float64)
        )
        yaw_body_in_dock = math.atan2(float(R_body_to_dock[1, 0]), float(R_body_to_dock[0, 0]))

        c_img, _ = cv2.projectPoints(
            np.array([[0.0, 0.0, self.dock.floor_z_m]], dtype=np.float64),
            rvec,
            tvec,
            self.camera.K,
            self.camera.dist_coeffs,
        )
        dock_center_px = (float(c_img[0, 0, 0]), float(c_img[0, 0, 1]))

        est.pnp_ok = True
        est.method = method
        est.p_body_in_dock_flu = (
            float(p_body_in_dock[0]),
            float(p_body_in_dock[1]),
            float(p_body_in_dock[2]),
        )
        est.h_above_floor_m = float(p_body_in_dock[2] - self.dock.floor_z_m)
        est.p_dock_in_body_flu = (
            float(p_dock_in_body[0]),
            float(p_dock_in_body[1]),
            float(p_dock_in_body[2]),
        )
        est.p_dock_floor_in_body_flu = (
            float(p_dock_floor_in_body[0]),
            float(p_dock_floor_in_body[1]),
            float(p_dock_floor_in_body[2]),
        )
        est.R_dock_to_body = R_dock_to_body
        est.yaw_body_in_dock_rad = yaw_body_in_dock
        est.reproj_px = round(reproj, 3)
        est.rvec = rvec
        est.tvec = tvec
        est.dock_center_px = dock_center_px
        return est

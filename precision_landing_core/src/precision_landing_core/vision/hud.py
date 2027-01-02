"""Optional OpenCV HUD rendering helpers (can be skipped on headless companion computers)."""

from __future__ import annotations

import cv2
import numpy as np

from precision_landing_core.config_loader import DockArucoConfig
from precision_landing_core.vision.aruco_estimator import ArucoEstimate

TIER_COLORS_BGR: dict[str, tuple[int, int, int]] = {
    "tier1_corner": (210, 145, 0),    # Deep Cyan/Blue (readable on light & dark)
    "tier2_slot_med": (0, 150, 230),  # Amber
    "tier3_micro": (20, 175, 45),     # Green
}


def render_aruco_hud(
    bgr: np.ndarray,
    est: ArucoEstimate,
    dock: DockArucoConfig,
    display_size: tuple[int, int] = (1024, 576),
) -> np.ndarray:
    """Draw detected ArUco polylines, pixel-side labels, and projected dock center."""
    img_h, img_w = bgr.shape[:2]
    disp_w, disp_h = display_size
    sx, sy = disp_w / img_w, disp_h / img_h
    hud = cv2.resize(bgr, (disp_w, disp_h), interpolation=cv2.INTER_AREA)
    cv2.drawMarker(hud, (disp_w // 2, disp_h // 2), (220, 140, 0), cv2.MARKER_TILTED_CROSS, 20, 1)

    for tid, pts in est.corners_by_id.items():
        spec = dock.tags.get(tid)
        tier = spec.tier if spec is not None else "tier1_corner"
        side = float(np.mean([np.linalg.norm(pts[(k + 1) % 4] - pts[k]) for k in range(4)]))
        col = TIER_COLORS_BGR.get(tier, (0, 200, 0))
        sc = np.column_stack([pts[:, 0] * sx, pts[:, 1] * sy]).astype(np.int32)
        cv2.polylines(hud, [sc], True, col, 2, cv2.LINE_AA)
        label_txt = f"ID {tid} ({side:.0f}px)"
        if tid == 0:
            tx, ty = int(sc[:, 0].max()) + 6, int(sc[:, 1].mean()) + 4
        elif tid == 6:
            tx, ty = int(sc[:, 0].mean()) - 38, int(sc[:, 1].max()) + 15
        else:
            tx, ty = int(sc[:, 0].mean()) - 38, int(sc[:, 1].min()) - 6
        tx, ty = max(4, min(disp_w - 95, tx)), max(16, min(disp_h - 6, ty))
        cv2.putText(hud, label_txt, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 3, cv2.LINE_AA)
        cv2.putText(hud, label_txt, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)

    if est.pnp_ok and est.dock_center_px is not None:
        cx_p = int(round(est.dock_center_px[0] * sx))
        cy_p = int(round(est.dock_center_px[1] * sy))
        if 0 <= cx_p < disp_w and 0 <= cy_p < disp_h:
            cv2.circle(hud, (cx_p, cy_p), 5, (0, 0, 220), -1)

    return hud


def crop_tag_or_center_zoom(
    bgr: np.ndarray,
    est: ArucoEstimate,
    target_id: int = 0,
    out_size: tuple[int, int] = (220, 220),
) -> np.ndarray:
    """Crop a zoomed patch around target_id (e.g. micro tag ID 0) or the image center."""
    img_h, img_w = bgr.shape[:2]
    pts = est.corners_by_id.get(target_id)
    if pts is not None:
        x0 = max(0, int(pts[:, 0].min()) - 25)
        x1 = min(img_w, int(pts[:, 0].max()) + 25)
        y0 = max(0, int(pts[:, 1].min()) - 25)
        y1 = min(img_h, int(pts[:, 1].max()) + 25)
        if x1 > x0 + 4 and y1 > y0 + 4:
            return cv2.resize(bgr[y0:y1, x0:x1], out_size, interpolation=cv2.INTER_LINEAR)

    r = min(img_h, img_w) // 8
    crop = bgr[img_h // 2 - r : img_h // 2 + r, img_w // 2 - r : img_w // 2 + r]
    return cv2.resize(crop, out_size, interpolation=cv2.INTER_LINEAR)

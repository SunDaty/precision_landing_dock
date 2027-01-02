"""ArUco 3-tier non-coplanar pose estimation and optional HUD rendering."""

from .aruco_estimator import ArucoEstimate, ArucoPoseEstimator
from .hud import TIER_COLORS_BGR, crop_tag_or_center_zoom, render_aruco_hud

__all__ = [
    "ArucoEstimate",
    "ArucoPoseEstimator",
    "TIER_COLORS_BGR",
    "crop_tag_or_center_zoom",
    "render_aruco_hud",
]

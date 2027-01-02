"""Unit tests for PrecLandBridge with StaticImageCamera and fake MAVLink client."""

from __future__ import annotations

import numpy as np

from precision_landing_core.config_loader import (
    default_config_dir,
    load_camera_config,
    load_dock_config,
    load_landing_config,
)
from precision_landing_core.controller.precland_bridge import PrecLandBridge
from precision_landing_core.drivers.camera.base import CameraFrame
from precision_landing_core.drivers.camera.opencv_camera import StaticImageCamera
from precision_landing_core.flight.mavlink_client import VehicleState
from precision_landing_core.transforms import LandingTargetMeasurement
from precision_landing_core.vision.aruco_estimator import ArucoPoseEstimator

from .test_aruco_estimator import render_synthetic_dock_bgr


class FakeMavlink:
    def __init__(self) -> None:
        self.sent: list[tuple[LandingTargetMeasurement, float | None]] = []

    def send_landing_target(self, measurement: LandingTargetMeasurement, timestamp_s: float | None = None) -> None:
        self.sent.append((measurement, timestamp_s))


def _make_setup():
    cfg_dir = default_config_dir()
    cam_cfg = load_camera_config(cfg_dir / "camera_xb_2k.yaml")
    dock_cfg = load_dock_config(cfg_dir / "dock_optimal_aruco.yaml")
    land_cfg = load_landing_config(cfg_dir / "landing_precland.yaml")
    estimator = ArucoPoseEstimator(dock_cfg, cam_cfg)
    bgr, _ = render_synthetic_dock_bgr(dock_cfg, cam_cfg, (0.04, -0.02, dock_cfg.floor_z_m + 1.00), yaw_deg=5.0)
    return cam_cfg, dock_cfg, land_cfg, estimator, bgr


def test_precland_bridge_sends_valid_target() -> None:
    _cam, _dock, land_cfg, estimator, bgr = _make_setup()
    mav = FakeMavlink()
    bridge = PrecLandBridge(estimator=estimator, mavlink=mav, config=land_cfg, dry_run=False)
    with StaticImageCamera(bgr, fps=30.0) as cam:
        frm = cam.read()
        assert frm is not None
        status = bridge.step(frm, VehicleState(mode="LAND", armed=True))
    assert status.sent is True
    assert status.reason == "sent"
    assert len(mav.sent) == 1
    assert status.targets_sent == 1


def test_precland_bridge_dry_run_sends_nothing() -> None:
    _cam, _dock, land_cfg, estimator, bgr = _make_setup()
    mav = FakeMavlink()
    bridge = PrecLandBridge(estimator=estimator, mavlink=mav, config=land_cfg, dry_run=True)
    status = bridge.step(CameraFrame(1.0, bgr, "bgr", 1), VehicleState(mode="LAND", armed=True))
    assert status.sent is False
    assert status.reason == "dry_run"
    assert status.measurement is not None
    assert len(mav.sent) == 0


def test_precland_bridge_rc_override_pauses() -> None:
    _cam, _dock, land_cfg, estimator, bgr = _make_setup()
    mav = FakeMavlink()
    bridge = PrecLandBridge(estimator=estimator, mavlink=mav, config=land_cfg, dry_run=False)
    veh = VehicleState(mode="LAND", armed=True, rc_channels={7: 1850})
    status = bridge.step(CameraFrame(1.0, bgr, "bgr", 1), veh)
    assert status.sent is False
    assert "rc_override" in status.reason
    assert len(mav.sent) == 0


def test_precland_bridge_blank_frame_tracks_staleness() -> None:
    cam_cfg, _dock, land_cfg, estimator, bgr = _make_setup()
    mav = FakeMavlink()
    bridge = PrecLandBridge(estimator=estimator, mavlink=mav, config=land_cfg, dry_run=False)
    s1 = bridge.step(CameraFrame(10.0, bgr, "bgr", 1), VehicleState(mode="LAND", armed=True))
    assert s1.sent is True
    blank = np.full((cam_cfg.height, cam_cfg.width, 3), 180, dtype=np.uint8)
    s2 = bridge.step(CameraFrame(10.8, blank, "bgr", 2), VehicleState(mode="LAND", armed=True))
    assert s2.sent is False
    assert s2.reason == "no_target"
    assert abs(s2.stale_s - 0.8) < 1e-6
    assert len(mav.sent) == 1

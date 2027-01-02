"""Verify precision_landing_core never pulls in simulation or GUI dependencies."""

from __future__ import annotations

import importlib
import sys

CORE_MODULES = (
    "precision_landing_core",
    "precision_landing_core.transforms",
    "precision_landing_core.config_loader",
    "precision_landing_core.vision",
    "precision_landing_core.vision.aruco_estimator",
    "precision_landing_core.vision.hud",
    "precision_landing_core.drivers",
    "precision_landing_core.drivers.camera",
    "precision_landing_core.drivers.camera.base",
    "precision_landing_core.drivers.camera.opencv_camera",
    "precision_landing_core.drivers.camera.picamera2_camera",
    "precision_landing_core.flight",
    "precision_landing_core.flight.mavlink_client",
    "precision_landing_core.controller",
    "precision_landing_core.controller.base",
    "precision_landing_core.controller.precland_bridge",
    "precision_landing_core.apps.run_onboard_precland",
)

FORBIDDEN_PREFIXES = ("gz", "PyQt5", "matplotlib", "precision_landing_sim")


def test_core_imports_without_sim_dependencies() -> None:
    for mod_name in CORE_MODULES:
        importlib.import_module(mod_name)

    offenders = [
        name
        for name in sys.modules
        if any(name == p or name.startswith(f"{p}.") for p in FORBIDDEN_PREFIXES)
    ]
    assert not offenders, f"Forbidden simulation/GUI modules imported by core: {offenders}"

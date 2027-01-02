"""Unit tests for coordinate frame transforms and MAVLink LANDING_TARGET conversion."""

from __future__ import annotations

import math

import numpy as np

from precision_landing_core.transforms import (
    flu_to_frd,
    flu_to_landing_target_frd,
    quat_to_rpy_deg,
    rpy_deg_to_quat,
    rpy_to_rot,
    wrap_rad,
)


def test_rpy_quat_roundtrip() -> None:
    for r, p, y in ((0.0, 0.0, 0.0), (12.5, -8.3, 35.0), (-20.0, 15.0, -120.0)):
        qw, qx, qy, qz = rpy_deg_to_quat(r, p, y)
        r2, p2, y2 = quat_to_rpy_deg(qw, qx, qy, qz)
        assert math.isclose(r, r2, abs_tol=1e-6)
        assert math.isclose(p, p2, abs_tol=1e-6)
        assert math.isclose(y, y2, abs_tol=1e-6)


def test_rpy_to_rot_orthogonal() -> None:
    R = rpy_to_rot(math.radians(10.0), math.radians(-5.0), math.radians(42.0))
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-12)
    assert math.isclose(float(np.linalg.det(R)), 1.0, abs_tol=1e-12)


def test_wrap_rad() -> None:
    assert math.isclose(wrap_rad(math.pi * 2.5), math.pi * 0.5, abs_tol=1e-12)
    assert math.isclose(wrap_rad(-math.pi * 2.5), -math.pi * 0.5, abs_tol=1e-12)


def test_flu_to_frd_and_landing_target_signs() -> None:
    # Target 0.2 m forward, 0.1 m left (+Y_flu), 1.0 m below (-Z_flu)
    x_frd, y_frd, z_frd = flu_to_frd((0.2, 0.1, -1.0))
    assert (x_frd, y_frd, z_frd) == (0.2, -0.1, 1.0)

    meas = flu_to_landing_target_frd((0.2, 0.1, -1.0))
    assert meas is not None
    assert math.isclose(meas.distance_m, math.sqrt(0.04 + 0.01 + 1.0), abs_tol=1e-9)
    # Target is left (y_frd < 0) -> angle_x < 0
    assert math.isclose(meas.angle_x_rad, math.atan2(-0.1, 1.0), abs_tol=1e-9)
    # Target is forward (x_frd > 0) -> angle_y = -atan2(x_frd, z_frd) < 0
    assert math.isclose(meas.angle_y_rad, -math.atan2(0.2, 1.0), abs_tol=1e-9)


def test_flu_to_landing_target_rejects_above_body() -> None:
    assert flu_to_landing_target_frd((0.0, 0.0, 0.5)) is None
    assert flu_to_landing_target_frd((0.0, 0.0, 0.0)) is None

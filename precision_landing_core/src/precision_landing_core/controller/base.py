"""Abstract landing controller interface so GUIDED controllers can plug in cleanly later."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from precision_landing_core.drivers.camera.base import CameraFrame
from precision_landing_core.flight.mavlink_client import VehicleState
from precision_landing_core.transforms import LandingTargetMeasurement
from precision_landing_core.vision.aruco_estimator import ArucoEstimate


@dataclass
class ControlStepStatus:
    estimate: ArucoEstimate
    measurement: LandingTargetMeasurement | None = None
    sent: bool = False
    reason: str = ""
    stale_s: float = 0.0
    frames_processed: int = 0
    targets_sent: int = 0
    false_positives: int = 0


class BaseLandingController(ABC):
    """Unified step() contract for PrecLandBridge and future GUIDED landing controllers."""

    @abstractmethod
    def step(self, frame: CameraFrame, vehicle: VehicleState | None = None) -> ControlStepStatus:
        """Process one camera frame and optional flight-controller state."""

    @abstractmethod
    def reset(self) -> None:
        """Reset counters and internal controller state."""

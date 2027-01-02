"""Abstract camera interface shared between real hardware and simulation adapters."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class CameraFrame:
    timestamp_s: float
    image: np.ndarray
    encoding: str = "bgr"  # "bgr" | "rgb" | "gray"
    frame_id: int = 0


class BaseCamera(ABC):
    """Unified camera contract so drivers are swappable via YAML config."""

    @abstractmethod
    def open(self) -> None:
        """Open camera stream or resource."""

    @abstractmethod
    def read(self, timeout_s: float = 1.0) -> CameraFrame | None:
        """Return the latest CameraFrame, or None on timeout."""

    @abstractmethod
    def close(self) -> None:
        """Release camera resources cleanly."""

    def __enter__(self) -> "BaseCamera":
        self.open()
        return self

    def __exit__(self, _exc_type: object, _exc: object, _tb: object) -> None:
        self.close()

"""Raspberry Pi CSI camera driver using lazy-imported picamera2."""

from __future__ import annotations

import time
from typing import Any

from precision_landing_core.drivers.camera.base import BaseCamera, CameraFrame


class PiCamera2Driver(BaseCamera):
    """CSI camera wrapper for Raspberry Pi OS (picamera2 imported only on open())."""

    def __init__(self, width: int = 2560, height: int = 1440, fps: float = 15.0) -> None:
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self._cam: Any = None
        self._seq = 0

    def open(self) -> None:
        try:
            from picamera2 import Picamera2  # type: ignore[import-not-found]
        except ImportError as exc:
            raise RuntimeError(
                "picamera2 is not installed. On Raspberry Pi OS run: sudo apt install -y python3-picamera2"
            ) from exc

        cam = Picamera2()
        cfg = cam.create_video_configuration(
            main={"size": (self.width, self.height), "format": "RGB888"},
            controls={"FrameRate": self.fps},
        )
        cam.configure(cfg)
        cam.start()
        self._cam = cam
        self._seq = 0

    def read(self, timeout_s: float = 1.0) -> CameraFrame | None:
        _ = timeout_s
        if self._cam is None:
            return None
        arr = self._cam.capture_array("main")
        self._seq += 1
        return CameraFrame(timestamp_s=time.time(), image=arr, encoding="rgb", frame_id=self._seq)

    def close(self) -> None:
        if self._cam is not None:
            try:
                self._cam.stop()
                self._cam.close()
            finally:
                self._cam = None

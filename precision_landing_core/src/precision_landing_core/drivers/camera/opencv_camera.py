"""OpenCV camera driver (USB UVC / RTSP IP camera) and static-image bench-test driver."""

from __future__ import annotations

import threading
import time
from pathlib import Path

import cv2
import numpy as np

from precision_landing_core.drivers.camera.base import BaseCamera, CameraFrame


class OpenCVCamera(BaseCamera):
    """Supports USB UVC devices (/dev/video0 or int index) and RTSP streams (e.g. SIYI).

    When threaded_grabber=True, a daemon thread continuously drains the VideoCapture
    buffer so read() always returns the freshest frame with minimal latency.
    """

    def __init__(
        self,
        source: int | str,
        width: int = 0,
        height: int = 0,
        fps: float = 0.0,
        threaded_grabber: bool = True,
    ) -> None:
        self.source = source
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self.threaded_grabber = bool(threaded_grabber)

        self._cap: cv2.VideoCapture | None = None
        self._lock = threading.Lock()
        self._event = threading.Event()
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._latest: CameraFrame | None = None
        self._seq = 0

    def open(self) -> None:
        self.close()
        cap = cv2.VideoCapture(self.source)
        if not cap.isOpened():
            raise RuntimeError(f"Failed to open OpenCV camera source: {self.source!r}")
        if self.width > 0:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        if self.height > 0:
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        if self.fps > 0:
            cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self._cap = cap
        self._stop_evt.clear()
        self._event.clear()

        if self.threaded_grabber:
            self._thread = threading.Thread(target=self._grab_loop, daemon=True)
            self._thread.start()

    def _grab_loop(self) -> None:
        assert self._cap is not None
        while not self._stop_evt.is_set():
            ok, bgr = self._cap.read()
            if not ok or bgr is None:
                time.sleep(0.01)
                continue
            ts = time.time()
            with self._lock:
                self._seq += 1
                self._latest = CameraFrame(timestamp_s=ts, image=bgr, encoding="bgr", frame_id=self._seq)
                self._event.set()

    def read(self, timeout_s: float = 1.0) -> CameraFrame | None:
        if self._cap is None:
            return None
        if self.threaded_grabber:
            if not self._event.wait(timeout=timeout_s):
                return None
            with self._lock:
                self._event.clear()
                frm = self._latest
            if frm is None:
                return None
            return CameraFrame(frm.timestamp_s, frm.image.copy(), frm.encoding, frm.frame_id)

        ok, bgr = self._cap.read()
        if not ok or bgr is None:
            return None
        self._seq += 1
        return CameraFrame(timestamp_s=time.time(), image=bgr, encoding="bgr", frame_id=self._seq)

    def close(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        self._latest = None


class StaticImageCamera(BaseCamera):
    """Bench-test / unit-test camera yielding frames from a file path or NumPy array."""

    def __init__(
        self,
        image: str | Path | np.ndarray,
        fps: float = 15.0,
        encoding: str = "bgr",
    ) -> None:
        self._source = image
        self._period_s = 1.0 / max(1.0, float(fps))
        self._encoding = encoding.lower()
        self._img: np.ndarray | None = None
        self._seq = 0
        self._last_t = 0.0

    def open(self) -> None:
        if isinstance(self._source, np.ndarray):
            self._img = self._source.copy()
        else:
            path = Path(self._source)
            arr = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if arr is None:
                raise FileNotFoundError(f"Could not read static image: {path}")
            self._img = arr
            self._encoding = "bgr"
        self._seq = 0
        self._last_t = 0.0

    def read(self, timeout_s: float = 1.0) -> CameraFrame | None:
        _ = timeout_s
        if self._img is None:
            return None
        now = time.time()
        if self._last_t > 0.0:
            rem = self._period_s - (now - self._last_t)
            if rem > 0.0:
                time.sleep(min(rem, 0.25))
        ts = time.time()
        self._last_t = ts
        self._seq += 1
        return CameraFrame(timestamp_s=ts, image=self._img.copy(), encoding=self._encoding, frame_id=self._seq)

    def close(self) -> None:
        self._img = None

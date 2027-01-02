"""Gazebo Harmonic 8.15.0 camera adapter implementing precision_landing_core's BaseCamera."""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

_CORE_SRC = Path(__file__).resolve().parents[2] / "precision_landing_core/src"
if str(_CORE_SRC) not in sys.path:
    sys.path.insert(0, str(_CORE_SRC))

import numpy as np
import gz.transport13 as gzt
from gz.msgs10.image_pb2 import Image

from precision_landing_core.drivers.camera.base import BaseCamera, CameraFrame


class GazeboCamera(BaseCamera):
    """Subscribes to a gz.msgs10.Image topic and exposes frames via BaseCamera."""

    def __init__(self, topic: str = "/xb_drone/camera/image", partition: str = "") -> None:
        self.topic = topic
        self.partition = partition
        self._node: gzt.Node | None = None
        self._lock = threading.Lock()
        self._event = threading.Event()
        self._latest: CameraFrame | None = None
        self._seq = 0

    def open(self) -> None:
        self.close()
        if self.partition:
            opts = gzt.NodeOptions()
            opts.partition = self.partition
            node = gzt.Node(opts)
        else:
            node = gzt.Node()
        if not node.subscribe(Image, self.topic, self._on_image):
            raise RuntimeError(f"Failed to subscribe to Gazebo image topic: {self.topic}")
        self._node = node

    def _on_image(self, msg: Image) -> None:
        if msg.width <= 0 or msg.height <= 0 or not msg.data:
            return
        ch = len(msg.data) // (msg.width * msg.height)
        if ch not in (3, 4):
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, ch))[:, :, :3].copy()
        ts = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        if ts <= 0.0:
            ts = time.time()
        with self._lock:
            self._seq += 1
            self._latest = CameraFrame(timestamp_s=ts, image=arr, encoding="rgb", frame_id=self._seq)
            self._event.set()

    def read(self, timeout_s: float = 1.0) -> CameraFrame | None:
        if self._node is None:
            return None
        if not self._event.wait(timeout=timeout_s):
            return None
        with self._lock:
            self._event.clear()
            frm = self._latest
        if frm is None:
            return None
        return CameraFrame(frm.timestamp_s, frm.image.copy(), frm.encoding, frm.frame_id)

    def close(self) -> None:
        self._node = None
        self._latest = None
        self._event.clear()

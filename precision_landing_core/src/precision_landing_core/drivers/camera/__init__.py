"""Camera driver interfaces and real-hardware backends."""

from .base import BaseCamera, CameraFrame
from .opencv_camera import OpenCVCamera, StaticImageCamera
from .picamera2_camera import PiCamera2Driver

__all__ = ["BaseCamera", "CameraFrame", "OpenCVCamera", "PiCamera2Driver", "StaticImageCamera"]

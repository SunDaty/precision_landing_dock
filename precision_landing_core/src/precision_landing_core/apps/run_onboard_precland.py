#!/usr/bin/env python3
"""[BƯỚC 7B] Chương trình chính chạy trên máy tính nhúng (onboard) hoặc thử nghiệm trên bàn (--dry-run).

Tập hợp đủ 5 giai đoạn theo thứ tự (xem STUDY_GUIDE_REAL_SYSTEM.md, Bước 7):
  (1) Đọc YAML -> (2) Tạo Estimator, Camera, MAVLink -> (3) Kết nối Pixhawk
  -> (4) Vòng lặp đọc ảnh & gọi bridge.step() -> (5) Dọn dẹp an toàn khi nhấn Ctrl+C.

Examples:
  # Bench-test on a static image (no Pixhawk, no Gazebo)
  xb-precland --source image --image dock_test.png --dry-run --max-frames 3

  # USB UVC camera + Pixhawk USB
  xb-precland --source uvc --device 0 --mavlink /dev/ttyACM0 --baud 115200

  # RTSP camera (e.g. SIYI) + Pixhawk UART
  xb-precland --source rtsp --rtsp-url rtsp://192.168.144.25:8554/main.264 --mavlink /dev/ttyAMA0 --baud 921600

  # Gazebo simulation adapter (lazy-imported only when --source gazebo)
  xb-precland --source gazebo --gazebo-topic /xb_drone/camera/image --mavlink tcp:127.0.0.1:5780
"""

from __future__ import annotations

import argparse
import signal
import sys
import time
from pathlib import Path
from typing import Any

from precision_landing_core.config_loader import (
    CameraConfig,
    default_config_dir,
    load_camera_config,
    load_dock_config,
    load_landing_config,
)
from precision_landing_core.controller.precland_bridge import PrecLandBridge
from precision_landing_core.drivers.camera.base import BaseCamera
from precision_landing_core.drivers.camera.opencv_camera import OpenCVCamera, StaticImageCamera
from precision_landing_core.drivers.camera.picamera2_camera import PiCamera2Driver
from precision_landing_core.flight.mavlink_client import MavlinkClient
from precision_landing_core.vision.aruco_estimator import ArucoPoseEstimator


def _build_camera(args: argparse.Namespace, cam_cfg: CameraConfig) -> BaseCamera:
    # Chọn driver camera thực tế (UVC/RTSP/CSI/ảnh tĩnh). Adapter Gazebo chỉ nạp khi user truyền --source gazebo.
    src = args.source if args.source != "config" else cam_cfg.source.source_type
    src = src.lower()

    if src in ("uvc", "opencv"):
        dev: int | str = args.device if args.device is not None else cam_cfg.source.device
        if isinstance(dev, str) and dev.isdigit():
            dev = int(dev)
        return OpenCVCamera(source=dev, width=cam_cfg.width, height=cam_cfg.height, fps=cam_cfg.fps)

    if src == "rtsp":
        url = args.rtsp_url or cam_cfg.source.rtsp_url
        if not url:
            raise ValueError("--rtsp-url (or source.rtsp_url in camera YAML) is required for --source rtsp")
        return OpenCVCamera(source=url, width=cam_cfg.width, height=cam_cfg.height, fps=cam_cfg.fps)

    if src == "csi":
        return PiCamera2Driver(width=cam_cfg.width, height=cam_cfg.height, fps=cam_cfg.fps)

    if src == "image":
        img_p = args.image or cam_cfg.source.image_path
        if not img_p:
            raise ValueError("--image (or source.image_path in camera YAML) is required for --source image")
        return StaticImageCamera(image=img_p, fps=cam_cfg.fps)

    if src == "gazebo":
        # Lazy import so core package stays 100% independent of Gazebo / precision_landing_sim.
        repo_root = Path(__file__).resolve().parents[4]
        if str(repo_root) not in sys.path:
            sys.path.insert(0, str(repo_root))
        from precision_landing_sim.adapters.gazebo_camera import GazeboCamera  # type: ignore[import-not-found]

        topic = args.gazebo_topic or cam_cfg.source.gazebo_topic
        return GazeboCamera(topic=topic, partition=args.gazebo_partition)

    raise ValueError(f"Unsupported camera source: {src!r}")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    cfg_dir = default_config_dir()
    p = argparse.ArgumentParser(description="ArduPilot Precision Landing onboard/bench runner")
    p.add_argument("--camera-config", type=Path, default=cfg_dir / "camera_xb_2k.yaml")
    p.add_argument("--dock-config", type=Path, default=cfg_dir / "dock_optimal_aruco.yaml")
    p.add_argument("--landing-config", type=Path, default=cfg_dir / "landing_precland.yaml")
    p.add_argument(
        "--source",
        choices=("config", "uvc", "opencv", "rtsp", "csi", "image", "gazebo"),
        default="config",
    )
    p.add_argument("--device", default=None, help="USB camera index or /dev/videoX")
    p.add_argument("--rtsp-url", default="", help="RTSP stream URL (e.g. SIYI)")
    p.add_argument("--image", default="", help="Static image path for bench testing")
    p.add_argument("--gazebo-topic", default="", help="Gazebo image topic (sim adapter only)")
    p.add_argument("--gazebo-partition", default="", help="Optional GZ_PARTITION (sim adapter only)")
    p.add_argument("--mavlink", default="", help="Override MAVLink connection string")
    p.add_argument("--baud", type=int, default=0, help="Override MAVLink serial baud rate")
    p.add_argument("--dry-run", action="store_true", help="Do not connect/send MAVLink messages")
    p.add_argument("--hud", action="store_true", help="Display optional OpenCV HUD window")
    p.add_argument("--max-frames", type=int, default=0, help="Stop after N processed frames (0 = run forever)")
    p.add_argument("--log-interval", type=float, default=0.5, help="Seconds between status prints")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    # Giai đoạn 1: Đọc cờ dòng lệnh và nạp 3 file YAML (camera, bệ đáp ArUco, runtime/an toàn).
    args = parse_args(argv)
    cam_cfg = load_camera_config(args.camera_config)
    dock_cfg = load_dock_config(args.dock_config)
    land_cfg = load_landing_config(args.landing_config)

    # Giai đoạn 2: Khởi tạo bộ ước lượng ArUco, driver camera, client MAVLink và cầu nối 6 cổng an toàn.
    estimator = ArucoPoseEstimator(dock_cfg, cam_cfg)
    camera = _build_camera(args, cam_cfg)

    mav_client: MavlinkClient | None = None
    if not args.dry_run:
        conn = args.mavlink or land_cfg.mavlink.connection
        baud = args.baud if args.baud > 0 else land_cfg.mavlink.baud
        mav_client = MavlinkClient(conn, baud=baud, source_system=land_cfg.mavlink.source_system)

    bridge = PrecLandBridge(estimator=estimator, mavlink=mav_client, config=land_cfg, dry_run=args.dry_run)

    # Giai đoạn 3: Bắt tín hiệu Ctrl+C (SIGINT) / SIGTERM để tắt vòng lặp và đóng cổng nối an toàn.
    stop = False

    def _on_sig(_s: int, _f: Any) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    cv2_mod = None
    hud_fn = None
    if args.hud:
        import cv2 as cv2_mod  # type: ignore[no-redef]
        from precision_landing_core.vision.hud import render_aruco_hud as hud_fn

    last_log = 0.0
    try:
        if mav_client is not None:
            print(f"[CORE] Connecting MAVLink {mav_client.connection} (baud={mav_client.baud})...")
            mav_client.connect(timeout_s=20.0)
            print(f"[CORE] MAVLink connected (mode={mav_client.state.mode}, armed={mav_client.state.armed})")
        else:
            print("[CORE] Running in --dry-run mode (MAVLink disabled).")

        print(
            f"[CORE] Camera profile={cam_cfg.profile_name} ({cam_cfg.width}x{cam_cfg.height}), "
            f"dock={dock_cfg.dock_name} ({len(dock_cfg.tags)} tags, {dock_cfg.aruco_dict})"
        )
        with camera:
            # Giai đoạn 4: Vòng lặp chính — cập nhật telemetry, lấy khung hình mới, qua 6 cổng an toàn & in log.
            while not stop:
                vehicle = mav_client.poll() if mav_client is not None else None
                frame = camera.read(timeout_s=1.0)
                if frame is None:
                    continue

                status = bridge.step(frame, vehicle)
                now = time.time()
                if (now - last_log) >= args.log_interval or (args.max_frames > 0 and status.frames_processed >= args.max_frames):
                    last_log = now
                    est = status.estimate
                    if status.measurement is not None:
                        m = status.measurement
                        print(
                            f"[F={status.frames_processed}] ids={est.detected_ids} [{est.method}] "
                            f"reproj={est.reproj_px:.2f}px FRD=({m.x_frd_m:+.3f},{m.y_frd_m:+.3f},{m.z_frd_m:.3f})m "
                            f"ang=({m.angle_x_rad:+.3f},{m.angle_y_rad:+.3f})rad status={status.reason} sent={status.targets_sent}"
                        )
                    else:
                        print(
                            f"[F={status.frames_processed}] ids={est.detected_ids} "
                            f"status={status.reason} stale={status.stale_s:.2f}s FP={status.false_positives}"
                        )

                if hud_fn is not None and cv2_mod is not None:
                    bgr = (
                        cv2_mod.cvtColor(frame.image, cv2_mod.COLOR_RGB2BGR)
                        if frame.encoding == "rgb"
                        else frame.image
                    )
                    hud_img = hud_fn(bgr, status.estimate, dock_cfg)
                    cv2_mod.imshow("xb-precland HUD", hud_img)
                    if (cv2_mod.waitKey(1) & 0xFF) == ord("q"):
                        break

                if args.max_frames > 0 and status.frames_processed >= args.max_frames:
                    break
    finally:
        # Giai đoạn 5: Luôn đóng cổng MAVLink và cửa sổ OpenCV (nếu mở) khi thoát chương trình.
        if mav_client is not None:
            mav_client.close()
        if cv2_mod is not None:
            try:
                cv2_mod.destroyAllWindows()
            except Exception:
                pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

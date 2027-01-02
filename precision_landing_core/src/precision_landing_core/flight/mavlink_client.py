"""[BƯỚC 6] Giao tiếp MAVLink v2 với ArduPilot Pixhawk (UART/USB) hoặc SITL (TCP/UDP).

Đảm nhiệm 2 chiều dữ liệu (xem STUDY_GUIDE_REAL_SYSTEM.md, Bước 6):
  - Nhận từ Pixhawk: HEARTBEAT (mode/armed), ATTITUDE, GLOBAL_POSITION_INT, RC_CHANNELS (ch7), RANGEFINDER.
  - Gửi lên Pixhawk: LANDING_TARGET (MAV_FRAME_BODY_FRD, position_valid=1) cho AC_PrecLand_MAVLink.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any

from pymavlink import mavutil

from precision_landing_core.transforms import LandingTargetMeasurement


# Trạng thái mới nhất của drone được cập nhật liên tục mỗi khi hàm poll() đọc gói tin MAVLink.
@dataclass
class VehicleState:
    mode: str = "UNKNOWN"
    armed: bool = False
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0
    rel_alt_m: float = 0.0
    rangefinder_m: float | None = None
    rc_channels: dict[int, int] = field(default_factory=dict)
    last_heartbeat_s: float = 0.0


class MavlinkClient:
    """Wraps pymavlink for Precision Landing (LANDING_TARGET) and future GUIDED control."""

    def __init__(self, connection: str, baud: int = 921600, source_system: int = 245) -> None:
        self.connection = connection
        self.baud = int(baud)
        self.source_system = int(source_system)
        self._mav: Any = None
        self.state = VehicleState()

    @property
    def is_connected(self) -> bool:
        return self._mav is not None

    def connect(self, timeout_s: float = 15.0) -> None:
        self.close()
        mav = mavutil.mavlink_connection(
            self.connection,
            baud=self.baud,
            source_system=self.source_system,
        )
        # Đợi "nhịp tim" đầu tiên từ Pixhawk để tự nhận diện target_system / target_component.
        hb = mav.wait_heartbeat(timeout=timeout_s)
        if hb is None:
            mav.close()
            raise TimeoutError(f"No MAVLink heartbeat from {self.connection} within {timeout_s:.1f} s")
        self._mav = mav
        self.state.last_heartbeat_s = time.time()
        self.state.armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        self.state.mode = mavutil.mode_string_v10(hb)
        try:
            # Yêu cầu Pixhawk đẩy dữ liệu trạng thái về ~15 Hz (giống QGroundControl / Mission Planner).
            mav.mav.request_data_stream_send(
                mav.target_system,
                mav.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                15,
                1,
            )
        except Exception:
            pass

    def poll(self, max_msgs: int = 100) -> VehicleState:
        # Đọc không chặn (blocking=False) tối đa max_msgs gói tin mỗi vòng để không làm trễ vòng lặp camera.
        if self._mav is None:
            return self.state
        for _ in range(max_msgs):
            msg = self._mav.recv_match(blocking=False)
            if msg is None:
                break
            mt = msg.get_type()
            # Lọc bỏ HEARTBEAT của trạm mặt đất (GCS) để tránh ghi đè nhầm mode/armed của drone thật.
            if mt == "HEARTBEAT" and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.state.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.state.mode = mavutil.mode_string_v10(msg)
                self.state.last_heartbeat_s = time.time()
            elif mt == "ATTITUDE":
                self.state.roll_rad = float(msg.roll)
                self.state.pitch_rad = float(msg.pitch)
                self.state.yaw_rad = float(msg.yaw)
            elif mt == "GLOBAL_POSITION_INT":
                self.state.rel_alt_m = float(msg.relative_alt) / 1000.0  # mm -> mét
            elif mt == "RANGEFINDER":
                dist = float(msg.distance)
                self.state.rangefinder_m = dist if dist > 0.0 else None
            elif mt == "DISTANCE_SENSOR":
                dist_m = float(msg.current_distance) / 100.0  # cm -> mét
                self.state.rangefinder_m = dist_m if dist_m > 0.0 else None
            elif mt == "RC_CHANNELS":
                for idx in range(1, 13):
                    val = getattr(msg, f"chan{idx}_raw", None)
                    if val is not None:
                        self.state.rc_channels[idx] = int(val)
        return self.state

    def send_landing_target(
        self,
        measurement: LandingTargetMeasurement,
        timestamp_s: float | None = None,
    ) -> None:
        # Đóng gói & gửi LANDING_TARGET chuẩn MAVLink v2 (yêu cầu Pixhawk đặt PLND_ENABLED=1, PLND_TYPE=1 & reboot).
        if self._mav is None:
            raise RuntimeError("MAVLink client is not connected.")
        ts_usec = int((time.time() if timestamp_s is None else timestamp_s) * 1e6)
        self._mav.mav.landing_target_send(
            ts_usec,
            0,
            mavutil.mavlink.MAV_FRAME_BODY_FRD,
            measurement.angle_x_rad,
            measurement.angle_y_rad,
            measurement.distance_m,
            0.0,
            0.0,
            measurement.x_frd_m,
            measurement.y_frd_m,
            measurement.z_frd_m,
            (1.0, 0.0, 0.0, 0.0),
            mavutil.mavlink.LANDING_TARGET_TYPE_VISION_FIDUCIAL,
            1,  # position_valid = 1: báo Pixhawk tọa độ (x, y, z) FRD là hợp lệ
        )

    def set_mode(self, mode_name: str) -> None:
        """Helper reserved for future GUIDED/LAND supervisory controllers."""
        if self._mav is None:
            raise RuntimeError("MAVLink client is not connected.")
        mapping = self._mav.mode_mapping()
        if mode_name not in mapping:
            raise ValueError(f"Unsupported mode {mode_name!r}; available: {sorted(mapping)}")
        self._mav.mav.set_mode_send(
            self._mav.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mapping[mode_name],
        )

    def send_velocity_ned(self, vn: float, ve: float, vd: float, yaw_rad: float) -> None:
        """Helper reserved for future GUIDED velocity-control landing strategies."""
        if self._mav is None:
            raise RuntimeError("MAVLink client is not connected.")
        self._mav.mav.set_position_target_local_ned_send(
            0,
            self._mav.target_system,
            self._mav.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000_1011_1100_0111,
            0.0,
            0.0,
            0.0,
            float(vn),
            float(ve),
            float(vd),
            0.0,
            0.0,
            0.0,
            float(yaw_rad),
            0.0,
        )

    def close(self) -> None:
        if self._mav is not None:
            try:
                self._mav.close()
            finally:
                self._mav = None

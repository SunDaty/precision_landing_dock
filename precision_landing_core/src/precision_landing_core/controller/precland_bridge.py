"""[BƯỚC 7A] Cầu nối ArduPilot Precision Landing với 6 Cổng An Toàn (LAND + PLND_TYPE=1).

Mỗi khung hình phải vượt qua đủ 6 cổng kiểm tra bên trong step() trước khi
bất kỳ gói LANDING_TARGET nào được phép gửi lên Pixhawk (xem STUDY_GUIDE_REAL_SYSTEM.md, Bước 7).
"""

from __future__ import annotations

from typing import Any

from precision_landing_core.config_loader import LandingRuntimeConfig
from precision_landing_core.controller.base import BaseLandingController, ControlStepStatus
from precision_landing_core.drivers.camera.base import CameraFrame
from precision_landing_core.flight.mavlink_client import VehicleState
from precision_landing_core.transforms import flu_to_landing_target_frd
from precision_landing_core.vision.aruco_estimator import ArucoPoseEstimator


class PrecLandBridge(BaseLandingController):
    """Pipes CameraFrame -> ArucoPoseEstimator (SQPNP) -> safety/rate gates -> LANDING_TARGET."""

    def __init__(
        self,
        estimator: ArucoPoseEstimator,
        mavlink: Any | None,
        config: LandingRuntimeConfig,
        dry_run: bool = False,
    ) -> None:
        self.estimator = estimator
        self.mavlink = mavlink
        self.config = config
        self.dry_run = bool(dry_run)

        self._min_period_s = 1.0 / max(1.0, config.mavlink.target_rate_hz)
        self.frames_processed = 0
        self.targets_sent = 0
        self.false_positives = 0
        self._last_valid_ts: float | None = None
        self._last_sent_ts: float | None = None

    def reset(self) -> None:
        self.frames_processed = 0
        self.targets_sent = 0
        self.false_positives = 0
        self._last_valid_ts = None
        self._last_sent_ts = None

    def _stale_s(self, now_s: float) -> float:
        if self._last_valid_ts is None:
            return 0.0
        return max(0.0, now_s - self._last_valid_ts)

    def step(self, frame: CameraFrame, vehicle: VehicleState | None = None) -> ControlStepStatus:
        self.frames_processed += 1
        est = self.estimator.estimate(
            frame.image,
            timestamp_s=frame.timestamp_s,
            input_format=frame.encoding,
        )
        self.false_positives += len(est.false_positive_ids)

        pl = self.config.precland
        # Cổng 1: Không thấy thẻ ArUco hoặc giải PnP thất bại -> chặn (no_target).
        if not est.pnp_ok or est.p_dock_floor_in_body_flu is None:
            return ControlStepStatus(
                estimate=est,
                reason="no_target",
                stale_s=self._stale_s(frame.timestamp_s),
                frames_processed=self.frames_processed,
                targets_sent=self.targets_sent,
                false_positives=self.false_positives,
            )

        # Cổng 2: Sai số chiếu ngược quá lớn (ảnh mờ/rung/méo ống kính) -> chặn (high_reproj).
        if est.reproj_px is None or est.reproj_px > pl.max_reproj_px:
            return ControlStepStatus(
                estimate=est,
                reason=f"high_reproj({est.reproj_px})",
                stale_s=self._stale_s(frame.timestamp_s),
                frames_processed=self.frames_processed,
                targets_sent=self.targets_sent,
                false_positives=self.false_positives,
            )

        # Cổng 3: Đổi FLU -> FRD; nếu z_FRD <= min_range_m (nghiệm lật ngược) -> chặn (invalid_frd_z).
        meas = flu_to_landing_target_frd(est.p_dock_floor_in_body_flu, min_z_m=pl.min_range_m)
        if meas is None:
            return ControlStepStatus(
                estimate=est,
                reason="invalid_frd_z",
                stale_s=self._stale_s(frame.timestamp_s),
                frames_processed=self.frames_processed,
                targets_sent=self.targets_sent,
                false_positives=self.false_positives,
            )

        # Cổng 4: Khoảng cách phải nằm trong dải hoạt động hợp lý (mặc định 0.02 - 8.0 m).
        if meas.distance_m < pl.min_range_m or meas.distance_m > pl.max_range_m:
            return ControlStepStatus(
                estimate=est,
                measurement=meas,
                reason=f"out_of_range({meas.distance_m:.2f}m)",
                stale_s=self._stale_s(frame.timestamp_s),
                frames_processed=self.frames_processed,
                targets_sent=self.targets_sent,
                false_positives=self.false_positives,
            )

        self._last_valid_ts = frame.timestamp_s

        # Cổng 5: Kiểm tra chế độ bay (nếu bật send_only_in_land_mode) & công tắc ngắt an toàn RC ch7.
        if vehicle is not None:
            if pl.send_only_in_land_mode and vehicle.mode != "LAND":
                return ControlStepStatus(
                    estimate=est,
                    measurement=meas,
                    reason=f"mode_gate({vehicle.mode})",
                    stale_s=0.0,
                    frames_processed=self.frames_processed,
                    targets_sent=self.targets_sent,
                    false_positives=self.false_positives,
                )
            if pl.allow_rc_override_pause:
                rc_val = vehicle.rc_channels.get(pl.rc_override_channel, 0)
                if rc_val >= pl.rc_override_pwm_min:
                    return ControlStepStatus(
                        estimate=est,
                        measurement=meas,
                        reason=f"rc_override(ch{pl.rc_override_channel}={rc_val})",
                        stale_s=0.0,
                        frames_processed=self.frames_processed,
                        targets_sent=self.targets_sent,
                        false_positives=self.false_positives,
                    )

        # Cổng 6: Giới hạn tần số gửi (mặc định 15 Hz) để không làm ngập cổng UART / MAVLink.
        if self._last_sent_ts is not None and (frame.timestamp_s - self._last_sent_ts) < self._min_period_s:
            return ControlStepStatus(
                estimate=est,
                measurement=meas,
                reason="rate_limited",
                stale_s=0.0,
                frames_processed=self.frames_processed,
                targets_sent=self.targets_sent,
                false_positives=self.false_positives,
            )

        # Chế độ chạy thử (--dry-run): dừng trước bước gửi để kiểm tra an toàn trên bàn.
        if self.dry_run or self.mavlink is None:
            return ControlStepStatus(
                estimate=est,
                measurement=meas,
                sent=False,
                reason="dry_run",
                stale_s=0.0,
                frames_processed=self.frames_processed,
                targets_sent=self.targets_sent,
                false_positives=self.false_positives,
            )

        self.mavlink.send_landing_target(meas, timestamp_s=frame.timestamp_s)
        self._last_sent_ts = frame.timestamp_s
        self.targets_sent += 1
        return ControlStepStatus(
            estimate=est,
            measurement=meas,
            sent=True,
            reason="sent",
            stale_s=0.0,
            frames_processed=self.frames_processed,
            targets_sent=self.targets_sent,
            false_positives=self.false_positives,
        )

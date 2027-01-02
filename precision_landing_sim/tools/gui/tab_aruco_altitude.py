#!/usr/bin/env python3
"""Tab 2 (Minimalist): Altitude-Based 2K Camera & ArUco Self-Verification.

Starts a single persistent Gazebo Harmonic ogre2 session with instant /set_pose
control so the user can slide altitude h in [0.03, 4.50] m, perturb dx/dy/RPY,
toggle vision disturbance flags, inspect GT vs SOLVEPNP_SQPNP errors live,
and run automated altitude coverage sweeps with Start / Stop / Reset.
"""

from __future__ import annotations

import json
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from PyQt5 import QtCore, QtGui, QtWidgets

from .model_registry import SIM_ROOT, ModelSpec
from .sim_backends import ArucoAltitudeSession, VisionNoiseConfig


def _bgr_to_qpixmap(bgr: np.ndarray, max_w: int, max_h: int) -> QtGui.QPixmap:
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    h, w, ch = rgb.shape
    qimg = QtGui.QImage(rgb.data, w, h, ch * w, QtGui.QImage.Format_RGB888)
    pm = QtGui.QPixmap.fromImage(qimg.copy())
    return pm.scaled(max_w, max_h, QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation)


class _StartSessionWorker(QtCore.QThread):
    done = QtCore.pyqtSignal(bool, str)

    def __init__(
        self,
        session: ArucoAltitudeSession,
        drone: ModelSpec,
        dock: ModelSpec,
        open_gui: bool,
        h_m: float,
        skin_id: str = "default",
        show_logos: bool = True,
    ) -> None:
        super().__init__()
        self.session = session
        self.drone = drone
        self.dock = dock
        self.open_gui = open_gui
        self.h_m = h_m
        self.skin_id = skin_id
        self.show_logos = show_logos

    def run(self) -> None:
        try:
            self.session.start(
                self.drone,
                self.dock,
                open_gz_gui=self.open_gui,
                init_h_m=self.h_m,
                skin_id=self.skin_id,
                show_logos=self.show_logos,
            )
            self.done.emit(True, f"Gazebo sẵn sàng ({self.session.partition})")
        except Exception as exc:
            self.done.emit(False, str(exc))


class _SweepWorker(QtCore.QThread):
    point_ready = QtCore.pyqtSignal(dict)
    finished_sweep = QtCore.pyqtSignal()

    def __init__(self, tab: "ArucoAltitudeTab", heights: list[float]) -> None:
        super().__init__()
        self.tab = tab
        self.heights = heights
        self._stop = threading.Event()

    def stop(self) -> None:
        self._stop.set()

    def run(self) -> None:
        sess = self.tab.session
        for h in self.heights:
            if self._stop.is_set() or not sess.is_running:
                break
            dx, dy = self.tab.spn_dx.value(), self.tab.spn_dy.value()
            r, p, y = self.tab.spn_roll.value(), self.tab.spn_pitch.value(), self.tab.spn_yaw.value()
            if not sess.set_pose(h, dx, dy, r, p, y, wait_fresh=True, timeout_s=2.5):
                continue
            cam, _ = sess.latest_frames()
            if cam is None or sess.vision is None:
                continue
            res = sess.vision.estimate_and_draw(cam, (dx, dy, h), self.tab.current_noise_cfg())
            self.point_ready.emit({
                "h": h,
                "n_tags": len(res["detected_ids"]),
                "err_xy_mm": res["err_xy_mm"],
                "err_z_mm": res["err_z_mm"],
                "reproj_px": res["reproj_px"],
                "ids": res["detected_ids"],
                "tiers": res["active_tiers"],
            })
        self.finished_sweep.emit()


class ArucoAltitudeTab(QtWidgets.QWidget):
    status_message = QtCore.pyqtSignal(str)

    def __init__(self, parent: QtWidgets.QWidget | None = None) -> None:
        super().__init__(parent)
        self.drone_spec: ModelSpec | None = None
        self.dock_spec: ModelSpec | None = None
        self.skin_id: str = "default"
        self.show_logos: bool = True
        self.session = ArucoAltitudeSession()
        self._start_worker: _StartSessionWorker | None = None
        self._sweep_worker: _SweepWorker | None = None
        self._last_result: dict[str, Any] | None = None
        self._sweep_rows: list[dict[str, Any]] = []
        self._pose_timer = QtCore.QTimer(self)
        self._pose_timer.setSingleShot(True)
        self._pose_timer.setInterval(80)
        self._pose_timer.timeout.connect(self._push_pose_and_refresh)
        self._poll_timer = QtCore.QTimer(self)
        self._poll_timer.setInterval(250)
        self._poll_timer.timeout.connect(self._refresh_frame)
        self._build_ui()

    def _build_ui(self) -> None:
        root = QtWidgets.QHBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(10)

        # ---------------- Left control column ----------------
        left_w = QtWidgets.QWidget()
        left_w.setFixedWidth(340)
        left = QtWidgets.QVBoxLayout(left_w)
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(8)

        btn_row = QtWidgets.QHBoxLayout()
        self.btn_start = QtWidgets.QPushButton("Start")
        self.btn_stop = QtWidgets.QPushButton("Stop")
        self.btn_reset = QtWidgets.QPushButton("Reset")
        self.btn_start.setMinimumHeight(30)
        self.btn_stop.setMinimumHeight(30)
        self.btn_reset.setMinimumHeight(30)
        self.btn_stop.setEnabled(False)
        btn_row.addWidget(self.btn_start)
        btn_row.addWidget(self.btn_stop)
        btn_row.addWidget(self.btn_reset)
        left.addLayout(btn_row)

        # Altitude selection
        grp_alt = QtWidgets.QGroupBox("Chọn độ cao kiểm chứng (h trên mặt sàn)")
        ga = QtWidgets.QVBoxLayout(grp_alt)
        top_a = QtWidgets.QHBoxLayout()
        self.sl_h = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sl_h.setRange(3, 450)  # cm
        self.sl_h.setValue(110)
        self.spn_h = QtWidgets.QDoubleSpinBox()
        self.spn_h.setRange(0.03, 4.50)
        self.spn_h.setSingleStep(0.05)
        self.spn_h.setValue(1.10)
        self.spn_h.setSuffix(" m")
        top_a.addWidget(self.sl_h, stretch=1)
        top_a.addWidget(self.spn_h)
        ga.addLayout(top_a)

        grid_q = QtWidgets.QGridLayout()
        quick_alts = [
            ("3.50 m", 3.50), ("2.80 m (T1)", 2.80), ("1.10 m (T1+T2)", 1.10),
            ("0.40 m (T2+T3)", 0.40), ("0.08 m (ID 0)", 0.08), ("0.04 m (h_cut)", 0.04),
        ]
        for idx, (label, val) in enumerate(quick_alts):
            b = QtWidgets.QPushButton(label)
            b.clicked.connect(lambda _c, v=val: self.spn_h.setValue(v))
            grid_q.addWidget(b, idx // 2, idx % 2)
        ga.addLayout(grid_q)
        left.addWidget(grp_alt)

        # Optional offset / attitude
        grp_off = QtWidgets.QGroupBox("Độ lệch && Tư thế (tùy chọn)")
        go = QtWidgets.QFormLayout(grp_off)
        self.spn_dx = self._dspin(-0.50, 0.50, 0.02, 0.0, " m")
        self.spn_dy = self._dspin(-0.50, 0.50, 0.02, 0.0, " m")
        self.spn_roll = self._dspin(-15.0, 15.0, 1.0, 0.0, " °")
        self.spn_pitch = self._dspin(-15.0, 15.0, 1.0, 0.0, " °")
        self.spn_yaw = self._dspin(-180.0, 180.0, 5.0, 0.0, " °")
        go.addRow("Δx:", self.spn_dx)
        go.addRow("Δy:", self.spn_dy)
        go.addRow("Roll φ:", self.spn_roll)
        go.addRow("Pitch θ:", self.spn_pitch)
        go.addRow("Yaw ψ:", self.spn_yaw)
        left.addWidget(grp_off)

        # Vision disturbance flags
        grp_noise = QtWidgets.QGroupBox("Cờ nhiễu thị giác (mặc định tắt)")
        gn = QtWidgets.QVBoxLayout(grp_noise)
        self.chk_blur = QtWidgets.QCheckBox("Motion Blur (mờ chuyển động)")
        self.chk_gauss = QtWidgets.QCheckBox("Gaussian Noise (nhiễu cảm biến)")
        self.chk_glare = QtWidgets.QCheckBox("Giảm sáng / Chói specular")
        self.chk_gz_gui = QtWidgets.QCheckBox("Mở cửa sổ 3D Gazebo GUI")
        gn.addWidget(self.chk_blur)
        gn.addWidget(self.chk_gauss)
        gn.addWidget(self.chk_glare)
        gn.addWidget(self.chk_gz_gui)
        left.addWidget(grp_noise)

        # Actions
        self.btn_sweep = QtWidgets.QPushButton("Quét tự động độ cao (0.05 → 3.50 m)")
        self.btn_save = QtWidgets.QPushButton("Lưu ảnh kiểm chứng (2K + JSON)")
        self.btn_sweep.setEnabled(False)
        self.btn_save.setEnabled(False)
        left.addWidget(self.btn_sweep)
        left.addWidget(self.btn_save)

        # Compact GT vs PnP table
        self.lbl_metrics = QtWidgets.QLabel(
            "IDs: — | Tầng: — | FP: —\n"
            "GT:  (—, —, —) m\n"
            "PnP: (—, —, —) m\n"
            "err_xy: — mm | err_z: — mm | reproj: — px\n"
            "Cạnh tag: min — px / max — px"
        )
        self.lbl_metrics.setFrameStyle(QtWidgets.QFrame.StyledPanel | QtWidgets.QFrame.Plain)
        self.lbl_metrics.setContentsMargins(6, 6, 6, 6)
        self.lbl_metrics.setStyleSheet("font-family: monospace; font-size: 11px; background-color: #f4f4f4;")
        left.addWidget(self.lbl_metrics)

        left.addStretch(1)
        root.addWidget(left_w)

        # ---------------- Right visual area ----------------
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(6)

        # Camera row: main HUD + right side stacked (Zoom ID 0 + 3D overview)
        cam_row = QtWidgets.QHBoxLayout()
        self.lbl_hud = QtWidgets.QLabel("Nhấn Start để mở camera 2K Gazebo (ogre2).")
        self.lbl_hud.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_hud.setMinimumSize(640, 360)
        self.lbl_hud.setStyleSheet("background-color: #ececec; border: 1px solid #c0c0c0; color: #555;")
        cam_row.addWidget(self.lbl_hud, stretch=4)

        side_v = QtWidgets.QVBoxLayout()
        side_v.addWidget(QtWidgets.QLabel("Zoom ID 0 / tâm"))
        self.lbl_zoom = QtWidgets.QLabel("—")
        self.lbl_zoom.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_zoom.setFixedSize(210, 175)
        self.lbl_zoom.setStyleSheet("background-color: #ececec; border: 1px solid #c0c0c0;")
        side_v.addWidget(self.lbl_zoom)

        side_v.addWidget(QtWidgets.QLabel("Góc nhìn 3D ngoài"))
        self.lbl_ov = QtWidgets.QLabel("—")
        self.lbl_ov.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_ov.setFixedSize(210, 150)
        self.lbl_ov.setStyleSheet("background-color: #ececec; border: 1px solid #c0c0c0;")
        side_v.addWidget(self.lbl_ov)
        side_v.addStretch(1)
        cam_row.addLayout(side_v, stretch=1)
        right.addLayout(cam_row, stretch=3)

        # Altitude sweep chart
        self.fig = Figure(figsize=(8, 2.3), facecolor="white")
        self.canvas = FigureCanvas(self.fig)
        self.ax_tags = self.fig.add_subplot(1, 2, 1)
        self.ax_err = self.fig.add_subplot(1, 2, 2)
        self.fig.subplots_adjust(left=0.07, right=0.98, top=0.84, bottom=0.22, wspace=0.26)
        right.addWidget(self.canvas, stretch=2)

        root.addLayout(right, stretch=1)

        # Signals
        self.btn_start.clicked.connect(self.start_session)
        self.btn_stop.clicked.connect(self.stop_session)
        self.btn_reset.clicked.connect(self.reset_state)
        self.btn_sweep.clicked.connect(self.start_sweep)
        self.btn_save.clicked.connect(self.save_snapshot)

        self.sl_h.valueChanged.connect(lambda v: self.spn_h.setValue(v / 100.0))
        self.spn_h.valueChanged.connect(self._on_h_changed)
        for sp in (self.spn_dx, self.spn_dy, self.spn_roll, self.spn_pitch, self.spn_yaw):
            sp.valueChanged.connect(lambda _v: self._pose_timer.start())
        for chk in (self.chk_blur, self.chk_gauss, self.chk_glare):
            chk.stateChanged.connect(lambda _s: self._refresh_frame())

        self._redraw_sweep()

    @staticmethod
    def _dspin(lo: float, hi: float, step: float, val: float, suffix: str) -> QtWidgets.QDoubleSpinBox:
        sp = QtWidgets.QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setSingleStep(step)
        sp.setValue(val)
        sp.setSuffix(suffix)
        sp.setDecimals(2 if abs(step) < 0.1 else 1)
        return sp

    def set_appearance(self, skin_id: str, show_logos: bool) -> None:
        self.skin_id = skin_id
        self.show_logos = show_logos
        if self.session.is_running:
            self.status_message.emit("Đã đổi skin/logo — nhấn Stop rồi Start để nạp lại ở Tab 2.")

    def set_models(self, drone: ModelSpec | None, dock: ModelSpec | None) -> None:
        self.drone_spec = drone
        self.dock_spec = dock
        if self.session.is_running:
            self.status_message.emit("Đã đổi version model — nhấn Stop rồi Start để nạp model mới ở Tab 2.")

    def current_noise_cfg(self) -> VisionNoiseConfig:
        return VisionNoiseConfig(
            motion_blur=self.chk_blur.isChecked(),
            gaussian_noise=self.chk_gauss.isChecked(),
            exposure_glare=self.chk_glare.isChecked(),
        )

    def _on_h_changed(self, v: float) -> None:
        self.sl_h.blockSignals(True)
        self.sl_h.setValue(int(round(v * 100.0)))
        self.sl_h.blockSignals(False)
        self._pose_timer.start()

    def start_session(self) -> None:
        if self.drone_spec is None or self.dock_spec is None:
            QtWidgets.QMessageBox.warning(self, "Thiếu model", "Vui lòng chọn cả Drone và Dock version.")
            return
        if self._start_worker is not None and self._start_worker.isRunning():
            return
        self.btn_start.setEnabled(False)
        if self.chk_gz_gui.isChecked():
            msg = "Đang mở cửa sổ Gazebo 3D (ogre2) — đợi sẵn sàng..."
        else:
            msg = "Đang khởi chạy Gazebo Harmonic (ogre2)..."
        self.lbl_hud.setText(msg)
        self.status_message.emit(msg)
        self._start_worker = _StartSessionWorker(
            self.session,
            self.drone_spec,
            self.dock_spec,
            self.chk_gz_gui.isChecked(),
            self.spn_h.value(),
            skin_id=self.skin_id,
            show_logos=self.show_logos,
        )
        self._start_worker.done.connect(self._on_started)
        self._start_worker.start()

    def _on_started(self, ok: bool, msg: str) -> None:
        self.status_message.emit(msg)
        if not ok:
            self.btn_start.setEnabled(True)
            self.lbl_hud.setText(f"Lỗi khởi chạy: {msg}")
            return
        self.btn_stop.setEnabled(True)
        self.btn_sweep.setEnabled(True)
        self.btn_save.setEnabled(True)
        self._poll_timer.start()
        self._push_pose_and_refresh()

    def stop_session(self) -> None:
        self._poll_timer.stop()
        if self._sweep_worker is not None and self._sweep_worker.isRunning():
            self._sweep_worker.stop()
            self._sweep_worker.wait(2500)
        self.session.stop()
        self.btn_start.setEnabled(True)
        self.btn_stop.setEnabled(False)
        self.btn_sweep.setEnabled(False)
        self.btn_save.setEnabled(False)
        self.status_message.emit("Đã dừng phiên camera Tab 2.")

    def reset_state(self) -> None:
        self.spn_h.setValue(1.10)
        self.spn_dx.setValue(0.0)
        self.spn_dy.setValue(0.0)
        self.spn_roll.setValue(0.0)
        self.spn_pitch.setValue(0.0)
        self.spn_yaw.setValue(0.0)
        self.chk_blur.setChecked(False)
        self.chk_gauss.setChecked(False)
        self.chk_glare.setChecked(False)
        self._sweep_rows.clear()
        self._redraw_sweep()
        if self.session.is_running:
            self._push_pose_and_refresh()

    def shutdown(self) -> None:
        self.stop_session()

    def _push_pose_and_refresh(self) -> None:
        if not self.session.is_running:
            return
        h = self.spn_h.value()
        dx, dy = self.spn_dx.value(), self.spn_dy.value()
        r, p, y = self.spn_roll.value(), self.spn_pitch.value(), self.spn_yaw.value()
        ok = self.session.set_pose(h, dx, dy, r, p, y, wait_fresh=True, timeout_s=1.2)
        if not ok:
            self.status_message.emit("Cảnh báo: /set_pose không phản hồi.")
        self._refresh_frame()

    def _refresh_frame(self) -> None:
        if self._poll_timer.isActive() and not self.session.is_running:
            self.stop_session()
            self.status_message.emit("Cửa sổ Gazebo Tab 2 đã đóng.")
            return
        if not self.session.is_running or self.session.vision is None:
            return
        cam, ov = self.session.latest_frames()
        if ov is not None:
            ov_bgr = cv2.cvtColor(ov, cv2.COLOR_RGB2BGR)
            self.lbl_ov.setPixmap(_bgr_to_qpixmap(ov_bgr, 210, 150))
        if cam is None:
            return
        gt = (self.spn_dx.value(), self.spn_dy.value(), self.spn_h.value())
        res = self.session.vision.estimate_and_draw(cam, gt, self.current_noise_cfg())
        self._last_result = res

        self.lbl_hud.setPixmap(_bgr_to_qpixmap(res["hud_bgr"], max(640, self.lbl_hud.width()), max(360, self.lbl_hud.height())))
        self.lbl_zoom.setPixmap(_bgr_to_qpixmap(res["zoom_id0_bgr"], 210, 175))

        ids_txt = str(res["detected_ids"]) if res["detected_ids"] else "[]"
        tiers_txt = ",".join(t.replace("tier", "T").split("_")[0] for t in res["active_tiers"]) or "—"
        if res["pnp_ok"] and res["pnp_xyz"] is not None:
            px, py, ph = res["pnp_xyz"]
            pnp_line = f"PnP: ({px:+.3f}, {py:+.3f}, {ph:.3f}) m [{res['method']}]"
            err_line = f"err_xy: {res['err_xy_mm']:.1f} mm | err_z: {res['err_z_mm']:+.1f} mm | reproj: {res['reproj_px']:.2f} px"
        else:
            pnp_line = "PnP: chưa khóa đủ góc"
            err_line = "err_xy: — mm | err_z: — mm | reproj: — px"

        side_line = (
            f"Cạnh tag: min {res['min_side_px']} px / max {res['max_side_px']} px"
            if res["min_side_px"] is not None
            else "Cạnh tag: —"
        )
        self.lbl_metrics.setText(
            f"IDs: {ids_txt} | Tầng: {tiers_txt} | FP: {res['false_positives']}\n"
            f"GT:  ({gt[0]:+.3f}, {gt[1]:+.3f}, {gt[2]:.3f}) m\n"
            f"{pnp_line}\n{err_line}\n{side_line}"
        )

    def start_sweep(self) -> None:
        if not self.session.is_running:
            return
        if self._sweep_worker is not None and self._sweep_worker.isRunning():
            self._sweep_worker.stop()
            return
        self._sweep_rows.clear()
        self._poll_timer.stop()
        self.btn_sweep.setText("Dừng quét")
        heights = [0.04, 0.06, 0.08, 0.12, 0.20, 0.30, 0.40, 0.60, 0.85, 1.10, 1.50, 2.00, 2.50, 2.80, 3.20, 3.50]
        self._sweep_worker = _SweepWorker(self, heights)
        self._sweep_worker.point_ready.connect(self._on_sweep_point)
        self._sweep_worker.finished_sweep.connect(self._on_sweep_done)
        self._sweep_worker.start()

    def _on_sweep_point(self, pt: dict[str, Any]) -> None:
        self._sweep_rows.append(pt)
        self._redraw_sweep()
        self.status_message.emit(f"Quét h={pt['h']:.2f} m → {pt['n_tags']} tag {pt['ids']}")

    def _on_sweep_done(self) -> None:
        self.btn_sweep.setText("Quét tự động độ cao (0.05 → 3.50 m)")
        if self.session.is_running:
            self._poll_timer.start()
        self.status_message.emit(f"Hoàn tất quét {len(self._sweep_rows)} mốc độ cao.")

    def _redraw_sweep(self) -> None:
        self.ax_tags.clear()
        self.ax_err.clear()
        if self._sweep_rows:
            hs = [r["h"] for r in self._sweep_rows]
            ns = [r["n_tags"] for r in self._sweep_rows]
            es = [r["err_xy_mm"] if r["err_xy_mm"] is not None else float("nan") for r in self._sweep_rows]
            self.ax_tags.plot(hs, ns, "-o", markersize=3.5, color="#1f3a5f", linewidth=1.3)
            self.ax_err.plot(hs, es, "-o", markersize=3.5, color="#5c6b73", linewidth=1.3)
        self.ax_tags.set_title("Số tag bắt được theo h", fontsize=9)
        self.ax_tags.set_xlabel("h (m)", fontsize=8)
        self.ax_tags.set_ylabel("Số tag", fontsize=8)
        self.ax_tags.set_ylim(-0.3, 8.0)
        self.ax_tags.grid(True, linestyle=":", linewidth=0.6, color="#cccccc")

        self.ax_err.set_title("Sai số PnP err_xy theo h", fontsize=9)
        self.ax_err.set_xlabel("h (m)", fontsize=8)
        self.ax_err.set_ylabel("err_xy (mm)", fontsize=8)
        self.ax_err.grid(True, linestyle=":", linewidth=0.6, color="#cccccc")
        self.canvas.draw_idle()

    def save_snapshot(self) -> None:
        if self._last_result is None:
            return
        out_dir = SIM_ROOT / "tests/gui_captures"
        out_dir.mkdir(parents=True, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        h_cm = int(round(self.spn_h.value() * 100))
        img_p = out_dir / f"aruco_h{h_cm:03d}cm_{ts}.png"
        json_p = out_dir / f"aruco_h{h_cm:03d}cm_{ts}.json"
        cv2.imwrite(str(img_p), self._last_result["hud_bgr"])
        meta = {k: v for k, v in self._last_result.items() if not isinstance(v, np.ndarray)}
        meta["dock"] = self.dock_spec.name if self.dock_spec else ""
        meta["drone"] = self.drone_spec.name if self.drone_spec else ""
        meta["noise"] = {
            "motion_blur": self.chk_blur.isChecked(),
            "gaussian_noise": self.chk_gauss.isChecked(),
            "exposure_glare": self.chk_glare.isChecked(),
        }
        json_p.write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
        self.status_message.emit(f"Đã lưu ảnh & JSON: {img_p}")

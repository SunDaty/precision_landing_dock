#!/usr/bin/env python3
"""Tab 1 (Minimalist): Dock Contact Mechanics & Rotor Ground Effect Verification.

Lets the user vary lateral/longitudinal offset, roll/pitch/yaw angles, surface
roughness/friction (mu_wing, mu_floor, restitution), drop/cutoff height, and
toggle all RotorGroundEffectPlugin disturbance flags with Start / Stop / Reset.
"""

from __future__ import annotations

import csv
import math
from datetime import datetime
from pathlib import Path
from typing import Any

from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
import matplotlib.patches as patches

from PyQt5 import QtCore, QtWidgets

from .model_registry import SIM_ROOT, ModelSpec
from .sim_backends import DockMechanicsRunner, DockTrialConfig, DockTrialResult


class _TrialWorker(QtCore.QThread):
    sample_ready = QtCore.pyqtSignal(dict)
    status_changed = QtCore.pyqtSignal(str)
    ready_to_release = QtCore.pyqtSignal(bool)
    finished_trial = QtCore.pyqtSignal(object)

    def __init__(self, runner: DockMechanicsRunner, cfg: DockTrialConfig) -> None:
        super().__init__()
        self.runner = runner
        self.cfg = cfg

    def run(self) -> None:
        res = self.runner.run(
            self.cfg,
            on_sample=lambda s: self.sample_ready.emit(s),
            on_status=lambda msg: self.status_changed.emit(msg),
            on_ready_to_release=lambda r: self.ready_to_release.emit(r),
        )
        self.finished_trial.emit(res)


class DockMechanicsTab(QtWidgets.QWidget):
    status_message = QtCore.pyqtSignal(str)

    def __init__(self, parent: QtWidgets.QWidget | None = None) -> None:
        super().__init__(parent)
        self.drone_spec: ModelSpec | None = None
        self.dock_spec: ModelSpec | None = None
        self.skin_id: str = "default"
        self.show_logos: bool = True
        self.runner = DockMechanicsRunner()
        self.worker: _TrialWorker | None = None
        self.history: list[dict[str, Any]] = []
        self._traj_t: list[float] = []
        self._traj_y_mm: list[float] = []
        self._traj_z_mm: list[float] = []
        self._traj_roll: list[float] = []
        self._awaiting_release: bool = False
        self._gz_watch_timer = QtCore.QTimer(self)
        self._gz_watch_timer.setInterval(500)
        self._gz_watch_timer.timeout.connect(self._check_live_gz)
        self._build_ui()

    def _build_ui(self) -> None:
        root = QtWidgets.QHBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(10)

        # ---------------- Left control column ----------------
        left_scroll = QtWidgets.QScrollArea()
        left_scroll.setWidgetResizable(True)
        left_scroll.setFixedWidth(405)
        left_scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        left_scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        left_widget = QtWidgets.QWidget()
        left = QtWidgets.QVBoxLayout(left_widget)
        left.setContentsMargins(0, 0, 4, 0)
        left.setSpacing(8)
        left_scroll.setWidget(left_widget)

        # Primary Start / Stop / Reset row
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

        # Preset & Gazebo 3D option (pure passive geometric drop)
        grp_mode = QtWidgets.QGroupBox("Mẫu nhanh && Quan sát 3D")
        gm = QtWidgets.QFormLayout(grp_mode)
        self.cmb_preset = QtWidgets.QComboBox()
        self.cmb_preset.addItems([
            "Tùy chỉnh",
            "Tâm chuẩn (dy=0, RPY=0)",
            "Lệch ngang +45 mm (so sánh Dock)",
            "Biên lệch +120 mm (PTFE)",
            "Chúc mũi +12° (thử gimbal)",
            "Lệch Yaw +12°",
        ])
        gm.addRow("Preset:", self.cmb_preset)
        self.chk_gz_gui = QtWidgets.QCheckBox("Mở cửa sổ 3D Gazebo GUI")
        gm.addRow("", self.chk_gz_gui)
        left.addWidget(grp_mode)

        # Position & Attitude offsets
        grp_pose = QtWidgets.QGroupBox("Độ lệch && Góc lệch ban đầu")
        gp = QtWidgets.QFormLayout(grp_pose)
        self.spn_dy = self._make_double(-150.0, 150.0, 5.0, 45.0, " mm")
        self.spn_dx = self._make_double(-100.0, 100.0, 5.0, 0.0, " mm")
        self.spn_roll = self._make_double(-25.0, 25.0, 1.0, 0.0, " °")
        self.spn_pitch = self._make_double(-15.0, 15.0, 1.0, 0.0, " °")
        self.spn_yaw = self._make_double(-25.0, 25.0, 1.0, 0.0, " °")
        self.spn_hdrop = self._make_double(0.04, 2.00, 0.05, 1.00, " m")
        self.spn_vz = self._make_double(-1.50, -0.05, 0.05, -0.25, " m/s")
        gp.addRow("Lệch ngang Δy:", self._pair_slider(self.spn_dy, -150, 150))
        gp.addRow("Lệch dọc Δx:", self._pair_slider(self.spn_dx, -100, 100))
        gp.addRow("Roll φ:", self._pair_slider(self.spn_roll, -25, 25))
        gp.addRow("Pitch θ (+chúc mũi):", self._pair_slider(self.spn_pitch, -15, 15))
        gp.addRow("Yaw ψ:", self._pair_slider(self.spn_yaw, -25, 25))
        gp.addRow("Độ cao thả h_drop:", self.spn_hdrop)
        gp.addRow("Vận tốc dọc v_z:", self.spn_vz)
        left.addWidget(grp_pose)

        # Unified surface friction / roughness across funnel wings and bottom floor
        grp_fric = QtWidgets.QGroupBox("Độ nhám bề mặt bệ đáp (μ đồng bộ)")
        gf = QtWidgets.QVBoxLayout(grp_fric)
        quick = QtWidgets.QGridLayout()
        for idx, (label, mu_val) in enumerate((
            ("PTFE 0.22", 0.22),
            ("PLA mịn 0.30", 0.30),
            ("PLA 0.40", 0.40),
            ("Nhám 0.55", 0.55),
        )):
            b = QtWidgets.QPushButton(label)
            b.clicked.connect(lambda _c, m=mu_val: self.spn_mu.setValue(m))
            quick.addWidget(b, idx // 2, idx % 2)
        gf.addLayout(quick)

        ff = QtWidgets.QFormLayout()
        self.spn_mu = self._make_double(0.05, 0.85, 0.02, 0.22, "")
        mu_row = QtWidgets.QWidget()
        mu_lay = QtWidgets.QHBoxLayout(mu_row)
        mu_lay.setContentsMargins(0, 0, 0, 0)
        self.sl_mu = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sl_mu.setRange(5, 85)
        self.sl_mu.setValue(int(round(self.spn_mu.value() * 100.0)))
        self.sl_mu.valueChanged.connect(lambda v: self.spn_mu.setValue(v / 100.0))
        self.spn_mu.valueChanged.connect(
            lambda v: self.sl_mu.blockSignals(True) or self.sl_mu.setValue(int(round(v * 100.0))) or self.sl_mu.blockSignals(False)
        )
        mu_lay.addWidget(self.sl_mu, stretch=1)
        mu_lay.addWidget(self.spn_mu)
        ff.addRow("Hệ số ma sát μ:", mu_row)
        self.lbl_slide_margin = QtWidgets.QLabel("tan(α)/μ = —")
        ff.addRow("Biên trượt:", self.lbl_slide_margin)
        gf.addLayout(ff)
        left.addWidget(grp_fric)

        lbl_note = QtWidgets.QLabel(
            "Lưu ý: Tab 1 chỉ kiểm thử hình học bệ đáp & độ nhám (thả thụ động). "
            "Thử nghiệm gió mạnh & gió phản lực nằm ở Tab 3."
        )
        lbl_note.setWordWrap(True)
        lbl_note.setStyleSheet("color: #555555; font-size: 11px; padding: 2px 4px;")
        left.addWidget(lbl_note)

        left.addStretch(1)
        root.addWidget(left_scroll)

        # ---------------- Right observation area ----------------
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(6)

        # Compact status/verdict bar
        self.lbl_verdict = QtWidgets.QLabel("Trạng thái: Sẵn sàng. Nhấn Start để chạy thử nghiệm.")
        self.lbl_verdict.setFrameStyle(QtWidgets.QFrame.StyledPanel | QtWidgets.QFrame.Plain)
        self.lbl_verdict.setContentsMargins(8, 6, 8, 6)
        self.lbl_verdict.setStyleSheet("background-color: #f4f4f4; font-weight: bold;")
        right.addWidget(self.lbl_verdict)

        # Matplotlib canvas: left YZ cross-section, right time series
        self.fig = Figure(figsize=(8, 4.4), facecolor="white")
        self.canvas = FigureCanvas(self.fig)
        self.ax_yz = self.fig.add_subplot(1, 2, 1)
        self.ax_ts = self.fig.add_subplot(2, 2, 2)
        self.ax_roll = self.fig.add_subplot(2, 2, 4)
        self.fig.subplots_adjust(left=0.07, right=0.98, top=0.92, bottom=0.11, wspace=0.25, hspace=0.40)
        right.addWidget(self.canvas, stretch=3)

        # History table + Export CSV
        hist_hdr = QtWidgets.QHBoxLayout()
        hist_hdr.addWidget(QtWidgets.QLabel("Lịch sử kiểm chứng"))
        hist_hdr.addStretch(1)
        self.btn_export_csv = QtWidgets.QPushButton("Xuất CSV")
        self.btn_clear_hist = QtWidgets.QPushButton("Xóa bảng")
        hist_hdr.addWidget(self.btn_export_csv)
        hist_hdr.addWidget(self.btn_clear_hist)
        right.addLayout(hist_hdr)

        self.tbl = QtWidgets.QTableWidget(0, 9)
        self.tbl.setHorizontalHeaderLabels([
            "Dock", "Drone", "Δy (mm)", "R/P/Y (°)", "μ",
            "Kết quả", "err_y (mm)", "roll_f (°)", "gimbal/prop (mm)",
        ])
        self.tbl.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        self.tbl.horizontalHeader().setStretchLastSection(True)
        self.tbl.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.tbl.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.tbl.setMinimumHeight(140)
        right.addWidget(self.tbl, stretch=2)

        root.addLayout(right, stretch=1)

        # Wire signals
        self.btn_start.clicked.connect(self.start_trial)
        self.btn_stop.clicked.connect(self.stop_trial)
        self.btn_reset.clicked.connect(self.reset_state)
        self.cmb_preset.currentIndexChanged.connect(self._apply_preset)
        self.spn_mu.valueChanged.connect(self._update_margin_label)
        self.btn_export_csv.clicked.connect(self._export_csv)
        self.btn_clear_hist.clicked.connect(self._clear_history)

        self._update_margin_label()
        self._redraw_plots(None)

    @staticmethod
    def _make_double(lo: float, hi: float, step: float, val: float, suffix: str) -> QtWidgets.QDoubleSpinBox:
        sp = QtWidgets.QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setSingleStep(step)
        sp.setValue(val)
        sp.setSuffix(suffix)
        sp.setDecimals(2 if abs(step) < 0.1 else 1)
        return sp

    @staticmethod
    def _pair_slider(sp: QtWidgets.QDoubleSpinBox, lo: int, hi: int) -> QtWidgets.QWidget:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QHBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        sl = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        sl.setRange(lo, hi)
        sl.setValue(int(round(sp.value())))
        sl.valueChanged.connect(lambda v: sp.setValue(float(v)))
        sp.valueChanged.connect(lambda v: sl.blockSignals(True) or sl.setValue(int(round(v))) or sl.blockSignals(False))
        lay.addWidget(sl, stretch=1)
        lay.addWidget(sp)
        return w

    def set_appearance(self, skin_id: str, show_logos: bool) -> None:
        self.skin_id = skin_id
        self.show_logos = show_logos

    def set_models(self, drone: ModelSpec | None, dock: ModelSpec | None) -> None:
        self.drone_spec = drone
        self.dock_spec = dock
        if dock is not None:
            self.spn_mu.setValue(dock.mu_wing_default)
        self._update_margin_label()
        self._redraw_plots(None)

    def _update_margin_label(self) -> None:
        if self.dock_spec is None:
            return
        ang = self.dock_spec.wing_angle_deg
        mu = max(0.01, self.spn_mu.value())
        ratio = math.tan(math.radians(ang)) / mu
        tag = "trượt tốt" if ratio >= 1.5 else ("cận biên" if ratio >= 1.05 else "nguy cơ kẹt")
        self.lbl_slide_margin.setText(f"tan({ang:.1f}°)/{mu:.2f} = {ratio:.2f}× ({tag})")

    def _apply_preset(self, idx: int) -> None:
        h_def = 1.00
        presets = {
            1: (0, 0, 0, 0, 0, h_def, -0.25),
            2: (45, 0, 0, 0, 0, h_def, -0.25),
            3: (120, 0, 0, 0, 0, h_def, -0.25),
            4: (0, 0, 0, 12, 0, h_def, -0.25),
            5: (20, 0, 0, 0, 12, h_def, -0.25),
        }
        if idx in presets:
            dy, dx, r, p, y, h, vz = presets[idx]
            self.spn_dy.setValue(dy)
            self.spn_dx.setValue(dx)
            self.spn_roll.setValue(r)
            self.spn_pitch.setValue(p)
            self.spn_yaw.setValue(y)
            self.spn_hdrop.setValue(h)
            self.spn_vz.setValue(vz)
            if idx == 3:
                self.spn_mu.setValue(0.22)

    def _on_ready_to_release(self, ready: bool) -> None:
        self._awaiting_release = ready
        if ready and self.worker is not None and self.worker.isRunning():
            self.btn_start.setText("Thả ngay")
            self.btn_start.setEnabled(True)
        else:
            self.btn_start.setText("Start")
            if self.worker is not None and self.worker.isRunning():
                self.btn_start.setEnabled(False)

    def start_trial(self) -> None:
        if self._awaiting_release and self.worker is not None and self.worker.isRunning():
            self._awaiting_release = False
            self.btn_start.setText("Start")
            self.btn_start.setEnabled(False)
            self.runner.release_now()
            return
        if self.drone_spec is None or self.dock_spec is None:
            QtWidgets.QMessageBox.warning(self, "Thiếu model", "Vui lòng chọn cả Drone và Dock version.")
            return
        if self.worker is not None and self.worker.isRunning():
            return

        self._gz_watch_timer.stop()
        self._traj_t.clear()
        self._traj_y_mm.clear()
        self._traj_z_mm.clear()
        self._traj_roll.clear()

        mu_val = self.spn_mu.value()
        h_drop = self.spn_hdrop.value()
        cfg = DockTrialConfig(
            drone=self.drone_spec,
            dock=self.dock_spec,
            mode="passive_drop",
            dy_mm=self.spn_dy.value(),
            dx_mm=self.spn_dx.value(),
            roll_deg=self.spn_roll.value(),
            pitch_deg=self.spn_pitch.value(),
            yaw_deg=self.spn_yaw.value(),
            mu_wing=mu_val,
            mu_floor=mu_val,
            restitution=self.dock_spec.restitution_default,
            h_drop_m=h_drop,
            vz_mps=self.spn_vz.value(),
            h_cut_m=0.04,
            ge_enabled=False,
            ge_preset="off",
            ge_ige=False,
            ge_recirc=False,
            ge_turb=False,
            ge_seed=42,
            sim_duration_s=max(3.2, 3.2 + 0.8 * h_drop),
            open_gz_gui=self.chk_gz_gui.isChecked(),
            skin_id=self.skin_id,
            show_logos=self.show_logos,
        )

        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(True)
        self.lbl_verdict.setText("Đang chạy mô phỏng...")
        self.lbl_verdict.setStyleSheet("background-color: #eef2f5; font-weight: bold; color: #222;")

        self.worker = _TrialWorker(self.runner, cfg)
        self.worker.sample_ready.connect(self._on_sample)
        self.worker.status_changed.connect(self._on_status)
        self.worker.ready_to_release.connect(self._on_ready_to_release)
        self.worker.finished_trial.connect(lambda res, c=cfg: self._on_finished(c, res))
        self.worker.start()

    def _check_live_gz(self) -> None:
        if (self.worker is None or not self.worker.isRunning()) and not self.runner.has_active_gz():
            self._gz_watch_timer.stop()
            self.btn_stop.setEnabled(False)
            self.status_message.emit("Cửa sổ Gazebo 3D đã đóng.")

    def stop_trial(self) -> None:
        self._gz_watch_timer.stop()
        self._awaiting_release = False
        self.btn_start.setText("Start")
        running_worker = self.worker is not None and self.worker.isRunning()
        self.runner.stop()
        self.btn_stop.setEnabled(False)
        if running_worker:
            self.lbl_verdict.setText("Đang dừng tiến trình...")
        else:
            self.status_message.emit("Đã đóng cửa sổ Gazebo 3D.")

    def reset_state(self) -> None:
        self._gz_watch_timer.stop()
        self._awaiting_release = False
        self.btn_start.setText("Start")
        self.runner.stop()
        if self.worker is not None and self.worker.isRunning():
            self.worker.wait(3000)
        self.btn_start.setEnabled(True)
        self.btn_stop.setEnabled(False)
        self._traj_t.clear()
        self._traj_y_mm.clear()
        self._traj_z_mm.clear()
        self._traj_roll.clear()
        self.cmb_preset.setCurrentIndex(0)
        self.spn_dy.setValue(45.0)
        self.spn_dx.setValue(0.0)
        self.spn_roll.setValue(0.0)
        self.spn_pitch.setValue(0.0)
        self.spn_yaw.setValue(0.0)
        self.spn_hdrop.setValue(1.00)
        self.spn_vz.setValue(-0.25)
        self.spn_mu.setValue(self.dock_spec.mu_wing_default if self.dock_spec is not None else 0.22)
        self.lbl_verdict.setText("Đã reset thông số & đồ thị.")
        self.lbl_verdict.setStyleSheet("background-color: #f4f4f4; font-weight: bold;")
        self._redraw_plots(None)

    def shutdown(self) -> None:
        self._gz_watch_timer.stop()
        self.runner.stop()
        if self.worker is not None and self.worker.isRunning():
            self.worker.wait(3000)

    def _on_status(self, msg: str) -> None:
        self.status_message.emit(msg)
        self.lbl_verdict.setText(msg)

    def _on_sample(self, smp: dict[str, Any]) -> None:
        t, _x, y, z, roll, _p, _yw = smp["pose"]
        self._traj_t.append(t)
        self._traj_y_mm.append(y * 1000.0)
        self._traj_z_mm.append(z * 1000.0)
        self._traj_roll.append(roll)
        self._redraw_plots((y * 1000.0, z * 1000.0, roll))

    def _on_finished(self, cfg: DockTrialConfig, res: DockTrialResult) -> None:
        self._awaiting_release = False
        self.btn_start.setText("Start")
        self.btn_start.setEnabled(True)
        gz_open = self.runner.has_active_gz()
        self.btn_stop.setEnabled(gz_open)
        if gz_open:
            self._gz_watch_timer.start()
            self.status_message.emit(
                f"Hoàn tất ({res.outcome}) — Cửa sổ Gazebo 3D đang giữ mở để quan sát (nhấn Stop để đóng, hoặc Start để chạy lần mới)."
            )
        else:
            self._gz_watch_timer.stop()
            self.status_message.emit(f"Hoàn tất: {res.outcome}")
        if res.outcome in ("ERROR", "STOPPED"):
            self.lbl_verdict.setText(f"{res.outcome}: {res.error_msg}")
            self.lbl_verdict.setStyleSheet("background-color: #f4f4f4; font-weight: bold; color: #7a2020;")
            return

        if res.outcome == "SUCCESS_CENTERED":
            bg, fg = "#e6f4ea", "#145a32"
        elif res.outcome == "WEDGED_WALL":
            bg, fg = "#fef5e7", "#7d5100"
        else:
            bg, fg = "#fdecea", "#782020"

        self.lbl_verdict.setText(
            f"{res.outcome}  |  err_y={res.y_f_m*1000:+.1f} mm  err_x={res.x_f_m*1000:+.1f} mm  "
            f"roll={res.roll_f_deg:+.2f}°  pitch={res.pitch_f_deg:+.2f}°  yaw={res.yaw_f_deg:+.2f}°  "
            f"|  shift={res.shift_y_mm:+.1f} mm  gimbal={res.min_gimbal_clr_mm:.1f} mm  prop={res.min_prop_clr_mm:.1f} mm"
        )
        self.lbl_verdict.setStyleSheet(f"background-color: {bg}; color: {fg}; font-weight: bold;")

        self._redraw_plots((res.y_f_m * 1000.0, res.z_f_m * 1000.0, res.roll_f_deg))

        rec = {
            "time": datetime.now().strftime("%H:%M:%S"),
            "dock": cfg.dock.name,
            "drone": cfg.drone.name,
            "dy_mm": cfg.dy_mm,
            "dx_mm": cfg.dx_mm,
            "rpy": f"{cfg.roll_deg:.0f}/{cfg.pitch_deg:.0f}/{cfg.yaw_deg:.0f}",
            "mu": cfg.mu_wing,
            "outcome": res.outcome,
            "err_y_mm": round(res.y_f_m * 1000.0, 2),
            "roll_f_deg": res.roll_f_deg,
            "clr_mm": f"{res.min_gimbal_clr_mm:.1f}/{res.min_prop_clr_mm:.1f}",
        }
        self.history.append(rec)
        row = self.tbl.rowCount()
        self.tbl.insertRow(row)
        vals = [
            rec["dock"], rec["drone"], f"{rec['dy_mm']:+.0f}", rec["rpy"],
            f"{rec['mu']:.2f}", rec["outcome"], f"{rec['err_y_mm']:+.1f}",
            f"{rec['roll_f_deg']:+.2f}", rec["clr_mm"],
        ]
        for col, txt in enumerate(vals):
            self.tbl.setItem(row, col, QtWidgets.QTableWidgetItem(txt))
        self.tbl.scrollToBottom()

    def _redraw_plots(self, drone_pose_yzr: tuple[float, float, float] | None) -> None:
        self.ax_yz.clear()
        self.ax_ts.clear()
        self.ax_roll.clear()

        # Draw YZ cross-section of active dock model
        y_lim = 260.0
        if self.dock_spec is not None:
            y_lim = max(210.0, self.dock_spec.dock_bbox_y_half_m * 1000.0 * 0.95)
            for seg in self.dock_spec.yz_segments:
                y0, z0 = -seg.p0[0] * 1000.0, seg.p0[1] * 1000.0  # Left (+Y) plotted on left (-x)
                y1, z1 = -seg.p1[0] * 1000.0, seg.p1[1] * 1000.0
                if seg.kind == "floor":
                    col, lw = "#222222", 2.5
                elif seg.kind == "wing":
                    col, lw = "#4a6fa5", 2.2
                elif seg.kind == "deck":
                    col, lw = "#777777", 1.8
                else:
                    col, lw = "#aaaaaa", 1.0
                self.ax_yz.plot([y0, y1], [z0, z1], color=col, linewidth=lw)

        # Trajectory trace
        if self._traj_y_mm:
            self.ax_yz.plot([-v for v in self._traj_y_mm], self._traj_z_mm, color="#666666", linestyle="--", linewidth=1.0)

        # Drone lower fuselage box silhouette
        if drone_pose_yzr is not None:
            dy_mm, dz_mm, roll_deg = drone_pose_yzr
            w_mm = (self.drone_spec.lower_width_m if self.drone_spec else 0.08124) * 1000.0
            h_mm = (self.drone_spec.lower_height_m if self.drone_spec else 0.04352) * 1000.0
            rect_pts = [(-w_mm / 2, 0.0), (w_mm / 2, 0.0), (w_mm / 2, h_mm), (-w_mm / 2, h_mm)]
            r_rad = math.radians(roll_deg)
            cr, sr = math.cos(r_rad), math.sin(r_rad)
            # In YZ view (+Y plotted left => horizontal = -y)
            poly_xy = []
            for py_b, pz_b in rect_pts:
                yw = dy_mm + cr * py_b - sr * pz_b
                zw = dz_mm + sr * py_b + cr * pz_b
                poly_xy.append((-yw, zw))
            self.ax_yz.add_patch(patches.Polygon(poly_xy, closed=True, facecolor="#d9e2ec", edgecolor="#1f3a5f", linewidth=1.4))

        self.ax_yz.set_title("Mặt cắt ngang Y–Z (mm)", fontsize=10)
        self.ax_yz.set_xlabel("+Y (Trái)  ←   mm   →  -Y (Phải)", fontsize=8)
        self.ax_yz.set_ylabel("Z (mm)", fontsize=8)
        self.ax_yz.set_xlim(-y_lim, y_lim)
        self.ax_yz.set_ylim(-5, 210)
        self.ax_yz.grid(True, linestyle=":", linewidth=0.6, color="#cccccc")
        self.ax_yz.set_aspect("equal", adjustable="box")

        # Time series
        if self._traj_t:
            self.ax_ts.plot(self._traj_t, self._traj_y_mm, color="#1f3a5f", linewidth=1.3)
            self.ax_roll.plot(self._traj_t, self._traj_roll, color="#5c6b73", linewidth=1.3)
        self.ax_ts.axhline(0, color="#aaaaaa", linewidth=0.7, linestyle="--")
        self.ax_ts.set_title("Độ lệch ngang y(t)", fontsize=9)
        self.ax_ts.set_ylabel("y (mm)", fontsize=8)
        self.ax_ts.grid(True, linestyle=":", linewidth=0.6, color="#cccccc")

        self.ax_roll.axhline(0, color="#aaaaaa", linewidth=0.7, linestyle="--")
        self.ax_roll.set_title("Góc nghiêng roll(t)", fontsize=9)
        self.ax_roll.set_xlabel("Thời gian sim (s)", fontsize=8)
        self.ax_roll.set_ylabel("roll (°)", fontsize=8)
        self.ax_roll.grid(True, linestyle=":", linewidth=0.6, color="#cccccc")

        self.canvas.draw_idle()

    def _export_csv(self) -> None:
        if not self.history:
            return
        out_dir = SIM_ROOT / "tests/gui_captures"
        out_dir.mkdir(parents=True, exist_ok=True)
        path = out_dir / f"dock_mechanics_history_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        with path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(self.history[0].keys()))
            writer.writeheader()
            writer.writerows(self.history)
        self.status_message.emit(f"Đã xuất CSV: {path}")

    def _clear_history(self) -> None:
        self.history.clear()
        self.tbl.setRowCount(0)

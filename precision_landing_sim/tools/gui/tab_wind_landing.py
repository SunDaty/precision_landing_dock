#!/usr/bin/env python3
"""Tab 3 (Minimalist): Native ArduPilot Precision Landing under Realistic Wind & GE.

Runs isolated ArduPilot SITL (-I 2, PLND_TYPE=1 MAVLink LANDING_TARGET) inside
Gazebo Harmonic 8.15.0 with both AmbientWindPlugin (1 kHz logarithmic shear,
MIL-F-8785C 1-cosine gusts, Dryden/OU turbulence, body + rotor drag) and
RotorGroundEffectPlugin (IGE + V-funnel recirculation + near-ground OU).
"""

from __future__ import annotations

import math
import random
import time
from datetime import datetime
from typing import Any

from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
import matplotlib.patches as patches
from PyQt5 import QtCore, QtWidgets

from .batch_evaluator import (
    compute_controller_stats,
    export_evaluation_bundle,
    format_summary_lines,
    generate_trial_schedule,
    make_trial_record,
)
from .controller_registry import ControllerRegistry, ControllerSpec
from .model_registry import SIM_ROOT, ModelSpec
from .sim_backends import (
    WindLandingConfig,
    WindLandingResult,
    WindLandingRunner,
    wait_sim_ports_free,
)


class _BuildControllerWorker(QtCore.QThread):
    finished_build = QtCore.pyqtSignal(bool, str)

    def __init__(self, registry: ControllerRegistry, spec: ControllerSpec) -> None:
        super().__init__()
        self.registry = registry
        self.spec = spec

    def run(self) -> None:
        ok, log = self.registry.build_version(self.spec, enable_gz_camera=True)
        self.finished_build.emit(ok, log)


class AddControllerDialog(QtWidgets.QDialog):
    """Clone an existing C++/Qt controller version or import an external folder."""

    def __init__(self, registry: ControllerRegistry, parent: QtWidgets.QWidget | None = None) -> None:
        super().__init__(parent)
        self.registry = registry
        self.created_name: str | None = None
        self.setWindowTitle("Nạp / Clone Mã nguồn Controller")
        self.setMinimumWidth(460)
        self._build_ui()

    def _build_ui(self) -> None:
        lay = QtWidgets.QVBoxLayout(self)
        tabs = QtWidgets.QTabWidget()

        # Tab A: Clone existing
        w_clone = QtWidgets.QWidget()
        fc = QtWidgets.QFormLayout(w_clone)
        self.cmb_src = QtWidgets.QComboBox()
        self.cmb_src.addItems(self.registry.list_names())
        self.txt_new = QtWidgets.QLineEdit()
        self.txt_new.setPlaceholderText("vd: cpp_v2_guided hoặc cpp_precland_kf")
        self.cmb_mode = QtWidgets.QComboBox()
        self.cmb_mode.addItem("precland_target (gửi LANDING_TARGET cho LAND)", "precland_target")
        self.cmb_mode.addItem("full_offboard (tự điều khiển trên UDP :14560)", "full_offboard")
        self.txt_desc = QtWidgets.QLineEdit()
        fc.addRow("Clone từ version:", self.cmb_src)
        fc.addRow("Tên version mới:", self.txt_new)
        fc.addRow("Chế độ:", self.cmb_mode)
        fc.addRow("Mô tả ngắn:", self.txt_desc)
        btn_clone = QtWidgets.QPushButton("Tạo bản sao C++/Qt")
        btn_clone.clicked.connect(self._do_clone)
        fc.addRow("", btn_clone)
        tabs.addTab(w_clone, "Nhân bản version")

        # Tab B: Import external folder
        w_imp = QtWidgets.QWidget()
        fi = QtWidgets.QFormLayout(w_imp)
        dir_row = QtWidgets.QHBoxLayout()
        self.txt_dir = QtWidgets.QLineEdit()
        btn_browse = QtWidgets.QPushButton("Chọn...")
        btn_browse.clicked.connect(self._browse_dir)
        dir_row.addWidget(self.txt_dir, stretch=1)
        dir_row.addWidget(btn_browse)
        self.txt_imp_name = QtWidgets.QLineEdit()
        self.txt_imp_name.setPlaceholderText("để trống = giữ tên thư mục")
        self.cmb_imp_kind = QtWidgets.QComboBox()
        self.cmb_imp_kind.addItems(["cpp_cmake", "executable", "python"])
        self.cmb_imp_mode = QtWidgets.QComboBox()
        self.cmb_imp_mode.addItem("precland_target", "precland_target")
        self.cmb_imp_mode.addItem("full_offboard", "full_offboard")
        self.txt_imp_bin = QtWidgets.QLineEdit()
        self.txt_imp_bin.setPlaceholderText("tùy chọn, vd: build/my_ctrl")
        fi.addRow("Thư mục mã nguồn:", dir_row)
        fi.addRow("Tên đích:", self.txt_imp_name)
        fi.addRow("Loại:", self.cmb_imp_kind)
        fi.addRow("Chế độ:", self.cmb_imp_mode)
        fi.addRow("Đường dẫn binary:", self.txt_imp_bin)
        btn_imp = QtWidgets.QPushButton("Import vào versions/")
        btn_imp.clicked.connect(self._do_import)
        fi.addRow("", btn_imp)
        tabs.addTab(w_imp, "Import thư mục ngoài")

        lay.addWidget(tabs)
        btn_close = QtWidgets.QPushButton("Đóng")
        btn_close.clicked.connect(self.reject)
        lay.addWidget(btn_close, alignment=QtCore.Qt.AlignRight)

    def _browse_dir(self) -> None:
        d = QtWidgets.QFileDialog.getExistingDirectory(self, "Chọn thư mục mã nguồn Controller")
        if d:
            self.txt_dir.setText(d)

    def _do_clone(self) -> None:
        try:
            spec = self.registry.clone_version(
                self.cmb_src.currentText(),
                self.txt_new.text(),
                description=self.txt_desc.text(),
                control_mode=str(self.cmb_mode.currentData()),
            )
            self.created_name = spec.name
            QtWidgets.QMessageBox.information(
                self, "Đã tạo version", f"Đã clone sang:\n{spec.path}\n\nHãy sửa mã nguồn rồi bấm nút 'Build'."
            )
            self.accept()
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Không thể clone", str(exc))

    def _do_import(self) -> None:
        try:
            spec = self.registry.import_folder(
                self.txt_dir.text(),
                new_name=self.txt_imp_name.text(),
                kind=self.cmb_imp_kind.currentText(),
                control_mode=str(self.cmb_imp_mode.currentData()),
                binary_rel=self.txt_imp_bin.text(),
            )
            self.created_name = spec.name
            QtWidgets.QMessageBox.information(
                self, "Đã import", f"Đã nạp controller '{spec.name}' vào:\n{spec.path}"
            )
            self.accept()
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Không thể import", str(exc))


class _WindTrialWorker(QtCore.QThread):
    sample_ready = QtCore.pyqtSignal(dict)
    status_changed = QtCore.pyqtSignal(str)
    ready_to_release = QtCore.pyqtSignal(bool)
    finished_trial = QtCore.pyqtSignal(object)

    def __init__(self, runner: WindLandingRunner, cfg: WindLandingConfig) -> None:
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


class _BatchAutoTestWorker(QtCore.QThread):
    trial_started = QtCore.pyqtSignal(int, int, object)
    sample_ready = QtCore.pyqtSignal(dict)
    status_changed = QtCore.pyqtSignal(str)
    trial_finished = QtCore.pyqtSignal(int, int, object, object)
    batch_finished = QtCore.pyqtSignal(int, int, bool)

    def __init__(self, runner: WindLandingRunner, configs: list[WindLandingConfig]) -> None:
        super().__init__()
        self.runner = runner
        self.configs = list(configs)
        self._stop_requested = False

    def request_stop(self) -> None:
        self._stop_requested = True
        self.runner.stop()

    def run(self) -> None:
        total = len(self.configs)
        done = 0
        for idx, cfg in enumerate(self.configs, start=1):
            if self._stop_requested:
                break
            self.trial_started.emit(idx, total, cfg)
            res = self.runner.run(
                cfg,
                on_sample=lambda s: self.sample_ready.emit(s),
                on_status=lambda msg, k=idx, n=total: self.status_changed.emit(f"[Auto Test {k}/{n}] {msg}"),
            )
            self.trial_finished.emit(idx, total, cfg, res)
            done = idx
            if self._stop_requested or res.outcome == "STOPPED":
                self._stop_requested = True
                break
            if idx < total:
                wait_sim_ports_free(timeout_s=4.0)
                time.sleep(0.45)
        self.batch_finished.emit(done, total, self._stop_requested)


class WindLandingTab(QtWidgets.QWidget):
    status_message = QtCore.pyqtSignal(str)

    def __init__(self, parent: QtWidgets.QWidget | None = None) -> None:
        super().__init__(parent)
        self.drone_spec: ModelSpec | None = None
        self.dock_spec: ModelSpec | None = None
        self.skin_id: str = "default"
        self.show_logos: bool = True
        self.ctrl_registry = ControllerRegistry()
        self.runner = WindLandingRunner()
        self.worker: _WindTrialWorker | None = None
        self._batch_worker: _BatchAutoTestWorker | None = None
        self._batch_records: list[dict[str, Any]] = []
        self._batch_id: str = ""
        self._build_worker: _BuildControllerWorker | None = None
        self.history: list[dict[str, Any]] = []
        self._traj_t: list[float] = []
        self._traj_x_mm: list[float] = []
        self._traj_y_mm: list[float] = []
        self._traj_z_mm: list[float] = []
        self._traj_h_m: list[float] = []
        self._traj_roll: list[float] = []
        self._traj_pitch: list[float] = []
        self._traj_yaw: list[float] = []
        self._traj_vw: list[float] = []
        self._traj_fw: list[float] = []
        self._traj_fz_ige: list[float] = []
        self._traj_dhat_xy: list[float] = []
        self._last_plot_t: float = 0.0
        self._awaiting_release: bool = False
        self._bg_yz: Any = None
        self._bg_main: Any = None
        self._bg_dirty: bool = True
        self._plot_lims: dict[str, tuple[float, float]] = {}
        self._dyn_yz_artists: list[Any] = []
        self._dyn_main_artists: list[tuple[Any, Any]] = []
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
        left_scroll.setFixedWidth(490)
        left_scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        left_scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        left_w = QtWidgets.QWidget()
        left_w.setMaximumWidth(468)
        left = QtWidgets.QVBoxLayout(left_w)
        left.setContentsMargins(0, 0, 14, 0)
        left.setSpacing(6)
        left_scroll.setWidget(left_w)

        # Primary Start / Stop / Reset + Auto-Test (default 10 trials)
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

        auto_row = QtWidgets.QHBoxLayout()
        auto_row.addWidget(QtWidgets.QLabel("Auto Test:"))
        self.spn_autotest_n = QtWidgets.QSpinBox()
        self.spn_autotest_n.setRange(2, 50)
        self.spn_autotest_n.setValue(10)
        self.spn_autotest_n.setSuffix(" lượt")
        self.spn_autotest_n.setToolTip(
            "Số lượt chạy Gazebo headless tự động liên tiếp để đánh giá thống kê mã nguồn đang chọn. "
            "Bỏ tích 'Seed ngẫu nhiên mỗi lượt' để chạy đúng cùng kịch bản gió 0–360° khi so sánh 2 mã nguồn."
        )
        self.btn_autotest = QtWidgets.QPushButton("Chạy Auto Test (10)")
        self.btn_autotest.setMinimumHeight(28)
        self.btn_autotest.setStyleSheet("font-weight: bold;")
        self.spn_autotest_n.valueChanged.connect(lambda v: self.btn_autotest.setText(f"Chạy Auto Test ({v})"))
        auto_row.addWidget(self.spn_autotest_n)
        auto_row.addWidget(self.btn_autotest, stretch=1)
        left.addLayout(auto_row)

        self.prg_autotest = QtWidgets.QProgressBar()
        self.prg_autotest.setRange(0, 10)
        self.prg_autotest.setValue(0)
        self.prg_autotest.setFixedHeight(16)
        self.prg_autotest.setTextVisible(True)
        self.prg_autotest.setFormat("Auto Test: sẵn sàng (%v/%m)")
        left.addWidget(self.prg_autotest)

        # 1. Flight Controller selector (cleanly grouped & annotated)
        grp_pl = QtWidgets.QGroupBox("1. Mã nguồn bay (Flight Controller)")
        gpl = QtWidgets.QVBoxLayout(grp_pl)
        gpl.setSpacing(4)
        fb_row = QtWidgets.QHBoxLayout()
        fb_row.addWidget(QtWidgets.QLabel("Mã nguồn:"))
        self.cmb_fb = QtWidgets.QComboBox()
        self.cmb_fb.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.cmb_fb.setMinimumContentsLength(22)
        fb_row.addWidget(self.cmb_fb, stretch=1)
        gpl.addLayout(fb_row)

        self.lbl_ctrl_info = QtWidgets.QLabel("")
        self.lbl_ctrl_info.setWordWrap(True)
        self.lbl_ctrl_info.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.lbl_ctrl_info.setStyleSheet(
            "font-family: monospace; font-size: 9px; color: #334155; "
            "background-color: #f8fafc; border: 1px solid #e2e8f0; padding: 3px;"
        )
        gpl.addWidget(self.lbl_ctrl_info)

        ctrl_btns = QtWidgets.QHBoxLayout()
        self.btn_build_ctrl = QtWidgets.QPushButton("Build")
        self.btn_add_ctrl = QtWidgets.QPushButton("+ Nạp / Clone")
        self.btn_refresh_ctrl = QtWidgets.QPushButton("Refresh")
        ctrl_btns.addWidget(self.btn_build_ctrl)
        ctrl_btns.addWidget(self.btn_add_ctrl)
        ctrl_btns.addWidget(self.btn_refresh_ctrl)
        gpl.addLayout(ctrl_btns)

        self.chk_gz_gui = QtWidgets.QCheckBox("Mở Gazebo 3D (chạy đơn 1 lượt)")
        gpl.addWidget(self.chk_gz_gui)
        self.chk_opencv_hud = QtWidgets.QCheckBox("OpenCV ArUco HUD trong Gazebo 3D")
        self.chk_opencv_hud.setChecked(True)
        self.chk_opencv_hud.setEnabled(self.chk_gz_gui.isChecked())
        self.chk_opencv_hud.setToolTip(
            "Đẩy ảnh OpenCV nhận tag ArUco + quỹ đạo MPC trực tiếp vào panel ImageDisplay của Gazebo 3D "
            "(topic /xb_drone/aruco_hud/image, không làm chậm GUI Tab 3)."
        )
        gpl.addWidget(self.chk_opencv_hud)
        self.chk_active_cut = QtWidgets.QCheckBox("Cắt motor tại h_cut")
        self.chk_active_cut.setToolTip("Mặc định tắt — để ArduPilot tự chạm sàn và disarm.")
        self.chk_active_cut.setChecked(False)
        gpl.addWidget(self.chk_active_cut)
        left.addWidget(grp_pl)
        self._refresh_controllers()

        # 2. Realistic ambient wind settings (AmbientWindPlugin)
        grp_wind = QtWidgets.QGroupBox("2. Kịch bản Gió môi trường (AmbientWindPlugin)")
        gw = QtWidgets.QVBoxLayout(grp_wind)
        self.chk_wind_en = QtWidgets.QCheckBox("Bật gió môi trường (XB_WIND_ENABLED)")
        self.chk_wind_en.setChecked(True)
        gw.addWidget(self.chk_wind_en)
        self.chk_rand_seed = QtWidgets.QCheckBox("Seed ngẫu nhiên mỗi lượt")
        self.chk_rand_seed.setChecked(True)
        gw.addWidget(self.chk_rand_seed)
        self.chk_rand_dir = QtWidgets.QCheckBox("Hướng gió ngẫu nhiên (0–360°)")
        self.chk_rand_dir.setChecked(True)
        gw.addWidget(self.chk_rand_dir)

        grid_b = QtWidgets.QGridLayout()
        for idx, (label, en, spd, gst, trb) in enumerate((
            ("Lặng gió 0", False, 0.0, 0.0, 0.0),
            ("B3 Nhẹ 3.5+1.2", True, 3.5, 1.2, 0.14),
            ("B4 Vừa 6.0+2.2", True, 6.0, 2.2, 0.18),
            ("B5 Mạnh 8.5+3.5", True, 8.5, 3.5, 0.22),
        )):
            b = QtWidgets.QPushButton(label)
            b.clicked.connect(lambda _c, e=en, s=spd, g=gst, t=trb: self._apply_wind_preset(e, s, g, t))
            grid_b.addWidget(b, idx // 2, idx % 2)
        gw.addLayout(grid_b)

        fw = QtWidgets.QFormLayout()
        self.spn_wspd = self._make_double(0.0, 12.0, 0.5, 6.0, " m/s")
        self.spn_wdir = self._make_double(0.0, 360.0, 15.0, 90.0, " °")
        self.spn_wdir.setToolTip(
            "Khi bật 'Hướng gió ngẫu nhiên (0–360°)', mỗi lần bấm Start sẽ tự rút hướng mới "
            "và cập nhật tại đây; bỏ tích để giữ cố định góc này khi chạy lại."
        )
        self.spn_wgst = self._make_double(0.0, 6.0, 0.2, 2.2, " m/s")
        self.spn_wper = self._make_double(2.0, 20.0, 0.5, 6.0, " s")
        self.spn_wtrb = self._make_double(0.0, 0.6, 0.02, 0.18, "")
        self.spn_wseed = QtWidgets.QSpinBox()
        self.spn_wseed.setRange(0, 99999)
        self.spn_wseed.setValue(42)
        self.spn_wseed.setToolTip(
            "Khi bật 'Seed ngẫu nhiên mỗi lượt', mỗi lần bấm Start sẽ sinh seed mới và hiện tại đây; "
            "bỏ tích để tái lập chính xác cùng kịch bản gió."
        )
        fw.addRow("Gió nền V_ref:", self.spn_wspd)
        fw.addRow("Hướng gió (° FLU):", self.spn_wdir)
        fw.addRow("Gió giật 1-cos:", self.spn_wgst)
        fw.addRow("Chu kỳ giật:", self.spn_wper)
        fw.addRow("Nhiễu loạn Dryden:", self.spn_wtrb)
        fw.addRow("Seed gió:", self.spn_wseed)
        gw.addLayout(fw)
        left.addWidget(grp_wind)

        # 3. Ground effect & dock settings (grouped cleanly)
        grp_ge = QtWidgets.QGroupBox("3. Gió phản lực && Bệ đáp (Ground Effect && Dock)")
        gge = QtWidgets.QVBoxLayout(grp_ge)
        self.chk_ge_en = QtWidgets.QCheckBox("Bật gió phản lực (XB_GROUND_EFFECT)")
        self.chk_ge_en.setChecked(True)
        gge.addWidget(self.chk_ge_en)
        row_gp = QtWidgets.QHBoxLayout()
        row_gp.addWidget(QtWidgets.QLabel("Mức preset:"))
        self.cmb_ge_preset = QtWidgets.QComboBox()
        self.cmb_ge_preset.addItems(["nominal", "strong", "off"])
        row_gp.addWidget(self.cmb_ge_preset)
        row_gp.addWidget(QtWidgets.QLabel("Seed:"))
        self.spn_ge_seed = QtWidgets.QSpinBox()
        self.spn_ge_seed.setRange(0, 99999)
        self.spn_ge_seed.setValue(42)
        row_gp.addWidget(self.spn_ge_seed)
        gge.addLayout(row_gp)
        self.chk_ge_ige = QtWidgets.QCheckBox("IGE — Đệm khí gần sàn (XB_GE_IGE)")
        self.chk_ge_recirc = QtWidgets.QCheckBox("Recirc — Quẩn phễu chữ V (XB_GE_RECIRC)")
        self.chk_ge_turb = QtWidgets.QCheckBox("Turb — Nhiễu loạn gió OU (XB_GE_TURB)")
        self.chk_ge_ige.setChecked(True)
        self.chk_ge_recirc.setChecked(True)
        self.chk_ge_turb.setChecked(True)
        gge.addWidget(self.chk_ge_ige)
        gge.addWidget(self.chk_ge_recirc)
        gge.addWidget(self.chk_ge_turb)

        ga = QtWidgets.QFormLayout()
        self.spn_happ = self._make_double(0.80, 3.00, 0.10, 1.50, " m")
        self.spn_hcut = self._make_double(0.02, 0.12, 0.005, 0.045, " m")
        self.spn_mu = self._make_double(0.05, 0.85, 0.02, 0.22, "")
        self.spn_hcut.setDecimals(3)
        self.spn_hcut.setEnabled(False)
        ga.addRow("Độ cao tiếp cận:", self.spn_happ)
        ga.addRow("Cắt motor h_cut:", self.spn_hcut)
        ga.addRow("Hệ số ma sát μ:", self.spn_mu)
        gge.addLayout(ga)
        left.addWidget(grp_ge)

        left.addStretch(1)
        root.addWidget(left_scroll)

        # ---------------- Right observation area ----------------
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(4)

        self.lbl_verdict = QtWidgets.QLabel("Trạng thái: Sẵn sàng. Nhấn Start để chạy Precision Landing (SITL -I 2).")
        self.lbl_verdict.setFrameStyle(QtWidgets.QFrame.StyledPanel | QtWidgets.QFrame.Plain)
        self.lbl_verdict.setContentsMargins(8, 4, 8, 4)
        self.lbl_verdict.setWordWrap(True)
        self.lbl_verdict.setStyleSheet("background-color: #f4f4f4; font-weight: bold;")
        right.addWidget(self.lbl_verdict)

        # Compact live vision/MPC telemetry readout strip (works headless & with Gazebo 3D)
        self.lbl_vision_live = QtWidgets.QLabel(
            "OpenCV: ids=— | reproj=— px | FP=0 | FSM=— | d_hat=(—) m/s² | QP=— ms"
        )
        self.lbl_vision_live.setWordWrap(True)
        self.lbl_vision_live.setStyleSheet("font-family: monospace; font-size: 9.5px; color: #223344;")
        right.addWidget(self.lbl_vision_live)

        # Spacious plots area: V-funnel Y-Z cross section on top, 2x2 diagnostics grid below
        self.fig_yz = Figure(figsize=(8.0, 2.0), facecolor="white")
        self.canvas_yz = FigureCanvas(self.fig_yz)
        self.canvas_yz.setMinimumHeight(155)
        self.ax_yz = self.fig_yz.add_subplot(1, 1, 1)
        self.fig_yz.subplots_adjust(left=0.08, right=0.97, top=0.86, bottom=0.22)
        right.addWidget(self.canvas_yz, stretch=3)

        # Expanded 2x2 live diagnostics grid
        self.fig = Figure(figsize=(8.0, 2.9), facecolor="white")
        self.canvas = FigureCanvas(self.fig)
        self.canvas.setMinimumHeight(215)
        self.ax_xy = self.fig.add_subplot(2, 2, 1)
        self.ax_hyaw = self.fig.add_subplot(2, 2, 2)
        self.ax_yaw_twin = self.ax_hyaw.twinx()
        self.ax_att = self.fig.add_subplot(2, 2, 3)
        self.ax_force = self.fig.add_subplot(2, 2, 4)
        self.fig.subplots_adjust(left=0.07, right=0.93, top=0.89, bottom=0.17, wspace=0.28, hspace=0.58)
        right.addWidget(self.canvas, stretch=4)

        self.canvas_yz.mpl_connect("resize_event", self._on_canvas_resize)
        self.canvas.mpl_connect("resize_event", self._on_canvas_resize)

        self.lbl_wind_live = QtWidgets.QLabel(
            "Wind: V_w = — m/s | F_w = — N | τ_z = — N·m | gust = — | mode = —"
        )
        self.lbl_wind_live.setWordWrap(True)
        self.lbl_wind_live.setStyleSheet("font-family: monospace; font-size: 10.5px; color: #333333;")
        right.addWidget(self.lbl_wind_live)

        self.lbl_ge_live = QtWidgets.QLabel(
            "GE:   Fz_ige = — N | F_rec_y = — N | tau_rec_x = — N·m | max_omega = — rad/s"
        )
        self.lbl_ge_live.setWordWrap(True)
        self.lbl_ge_live.setStyleSheet("font-family: monospace; font-size: 10.5px; color: #333333;")
        right.addWidget(self.lbl_ge_live)

        self.lbl_batch_summary = QtWidgets.QLabel(format_summary_lines({}, max_ctrls=3))
        self.lbl_batch_summary.setWordWrap(True)
        self.lbl_batch_summary.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.lbl_batch_summary.setStyleSheet(
            "font-family: monospace; font-size: 9px; color: #0f172a; "
            "background-color: #f8fafc; border: 1px solid #cbd5e1; padding: 3px;"
        )
        right.addWidget(self.lbl_batch_summary)

        hist_hdr = QtWidgets.QHBoxLayout()
        hist_hdr.addWidget(QtWidgets.QLabel("Lịch sử & Đánh giá thử nghiệm (Precision Landing)"))
        hist_hdr.addStretch(1)
        self.btn_export_csv = QtWidgets.QPushButton("Xuất Báo cáo (CSV+MD)")
        self.btn_clear_hist = QtWidgets.QPushButton("Xóa bảng")
        hist_hdr.addWidget(self.btn_export_csv)
        hist_hdr.addWidget(self.btn_clear_hist)
        right.addLayout(hist_hdr)

        self.tbl = QtWidgets.QTableWidget(0, 12)
        self.tbl.setHorizontalHeaderLabels([
            "Dock", "Controller", "Gió (m/s)", "Hướng", "Seed", "GE",
            "Kết quả", "dx (mm)", "dy (mm)", "yaw f/max (°)", "tilt (°)", "t (s)",
        ])
        self.tbl.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        self.tbl.horizontalHeader().setStretchLastSection(True)
        self.tbl.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.tbl.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.tbl.setMinimumHeight(96)
        right.addWidget(self.tbl, stretch=2)

        root.addLayout(right, stretch=1)

        # Wire signals
        self.btn_start.clicked.connect(self.start_trial)
        self.btn_autotest.clicked.connect(self.start_autotest)
        self.btn_stop.clicked.connect(self.stop_trial)
        self.btn_reset.clicked.connect(self.reset_state)
        self.btn_build_ctrl.clicked.connect(self._build_selected_controller)
        self.btn_add_ctrl.clicked.connect(self._open_add_controller_dialog)
        self.btn_refresh_ctrl.clicked.connect(lambda: self._refresh_controllers())
        self.cmb_fb.currentIndexChanged.connect(self._update_ctrl_buttons)
        self.btn_export_csv.clicked.connect(self._export_csv)
        self.btn_clear_hist.clicked.connect(self._clear_history)
        self.chk_active_cut.toggled.connect(self.spn_hcut.setEnabled)
        self.chk_gz_gui.toggled.connect(self.chk_opencv_hud.setEnabled)
        self.spn_wdir.valueChanged.connect(lambda _v: self._rebuild_static_scene(None))
        self.spn_wspd.valueChanged.connect(lambda _v: self._rebuild_static_scene(None))
        self.chk_wind_en.stateChanged.connect(lambda _s: self._rebuild_static_scene(None))

        self._rebuild_static_scene(None)

    @staticmethod
    def _make_double(lo: float, hi: float, step: float, val: float, suffix: str) -> QtWidgets.QDoubleSpinBox:
        sp = QtWidgets.QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setSingleStep(step)
        sp.setValue(val)
        sp.setSuffix(suffix)
        sp.setDecimals(2 if abs(step) < 0.1 else 1)
        return sp

    def _refresh_controllers(self, select_key: str | None = None) -> None:
        cur_data = self.cmb_fb.currentData()
        self.ctrl_registry.refresh()
        self.cmb_fb.blockSignals(True)
        self.cmb_fb.clear()
        for name in self.ctrl_registry.list_names():
            spec = self.ctrl_registry.get(name)
            if spec is None:
                continue
            tag = "OK" if spec.built else "chưa build"
            self.cmb_fb.addItem(f"[{spec.short_tag}] {spec.name} ({tag})", f"ext:{spec.name}")
            self.cmb_fb.setItemData(
                self.cmb_fb.count() - 1,
                f"{spec.display_name}\n{spec.description}\nmode={spec.control_mode}\npath={spec.rel_path_str}",
                QtCore.Qt.ToolTipRole,
            )
        self.cmb_fb.addItem("[Python Ref] aruco_2k (Core 2K)", "aruco_2k")
        self.cmb_fb.addItem("[Sim Baseline] gt_ekf (Lý tưởng)", "gt_ekf")

        target = select_key or cur_data
        if target is not None:
            idx = self.cmb_fb.findData(target)
            if idx >= 0:
                self.cmb_fb.setCurrentIndex(idx)
        self.cmb_fb.blockSignals(False)
        self._update_ctrl_buttons()

    def _selected_ext_controller(self) -> ControllerSpec | None:
        data = str(self.cmb_fb.currentData() or "")
        if data.startswith("ext:"):
            return self.ctrl_registry.get(data[4:])
        return None

    def _update_ctrl_buttons(self) -> None:
        spec = self._selected_ext_controller()
        self.btn_build_ctrl.setEnabled(spec is not None and spec.kind == "cpp_cmake")
        if hasattr(self, "lbl_ctrl_info"):
            if spec is not None:
                cfg_txt = spec.config_file or "—"
                status_txt = "Sẵn sàng" if spec.built else "Chưa build"
                self.lbl_ctrl_info.setText(
                    f"Mode: {spec.control_mode} | Trạng thái: {status_txt}\n"
                    f"Thư mục: {spec.rel_path_str}\n"
                    f"Config: {cfg_txt}"
                )
            elif str(self.cmb_fb.currentData()) == "aruco_2k":
                self.lbl_ctrl_info.setText(
                    "Mode: precland_target (Python Reference)\n"
                    "Thư mục: precision_landing_core/"
                )
            else:
                self.lbl_ctrl_info.setText(
                    "Mode: ground-truth EKF baseline (không dùng camera)\n"
                    "Dùng để kiểm chứng nhanh kịch bản gió & hình học dock."
                )

    def _open_add_controller_dialog(self) -> None:
        dlg = AddControllerDialog(self.ctrl_registry, self)
        if dlg.exec_() == QtWidgets.QDialog.Accepted and dlg.created_name:
            self._refresh_controllers(select_key=f"ext:{dlg.created_name}")
            self.status_message.emit(f"Đã nạp controller: {dlg.created_name}")

    def _build_selected_controller(self) -> None:
        spec = self._selected_ext_controller()
        if spec is None or (self._build_worker is not None and self._build_worker.isRunning()):
            return
        self.btn_build_ctrl.setEnabled(False)
        self.btn_start.setEnabled(False)
        self.lbl_verdict.setText(f"Đang biên dịch C++/Qt '{spec.name}' (cmake)...")
        self.lbl_verdict.setStyleSheet("background-color: #eef2f5; font-weight: bold; color: #222;")
        self._build_worker = _BuildControllerWorker(self.ctrl_registry, spec)
        self._build_worker.finished_build.connect(lambda ok, log, nm=spec.name: self._on_build_finished(nm, ok, log))
        self._build_worker.start()

    def _on_build_finished(self, name: str, ok: bool, log: str) -> None:
        self.btn_start.setEnabled(True)
        self._refresh_controllers(select_key=f"ext:{name}")
        if ok:
            self.lbl_verdict.setText(f"Build thành công: {name} (sẵn sàng bay vòng kín).")
            self.lbl_verdict.setStyleSheet("background-color: #e6f4ea; color: #145a32; font-weight: bold;")
            self.status_message.emit(f"Build thành công controller '{name}'.")
        else:
            self.lbl_verdict.setText(f"Build thất bại: {name} (xem hộp thoại log).")
            self.lbl_verdict.setStyleSheet("background-color: #fdecea; color: #782020; font-weight: bold;")
            dlg = QtWidgets.QMessageBox(self)
            dlg.setIcon(QtWidgets.QMessageBox.Warning)
            dlg.setWindowTitle(f"Lỗi build C++: {name}")
            dlg.setText(f"Biên dịch controller '{name}' thất bại.")
            dlg.setDetailedText(log)
            dlg.exec_()

    def _apply_wind_preset(self, enabled: bool, speed: float, gust: float, turb: float) -> None:
        self.chk_wind_en.setChecked(enabled)
        self.spn_wspd.setValue(speed)
        self.spn_wgst.setValue(gust)
        self.spn_wtrb.setValue(turb)

    def set_appearance(self, skin_id: str, show_logos: bool) -> None:
        self.skin_id = skin_id
        self.show_logos = show_logos

    def set_models(self, drone: ModelSpec | None, dock: ModelSpec | None) -> None:
        self.drone_spec = drone
        self.dock_spec = dock
        if dock is not None:
            self.spn_mu.setValue(dock.mu_wing_default)
        self._rebuild_static_scene(None)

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
        self._traj_x_mm.clear()
        self._traj_y_mm.clear()
        self._traj_z_mm.clear()
        self._traj_h_m.clear()
        self._traj_roll.clear()
        self._traj_pitch.clear()
        self._traj_yaw.clear()
        self._traj_vw.clear()
        self._traj_fw.clear()
        self._traj_fz_ige.clear()
        self._traj_dhat_xy.clear()
        self._last_plot_t = 0.0

        if self.chk_rand_seed.isChecked():
            rolled_seed = random.randint(1, 99999)
            self.spn_wseed.setValue(rolled_seed)
            self.spn_ge_seed.setValue(rolled_seed)
        if self.chk_rand_dir.isChecked() and self.chk_wind_en.isChecked():
            rolled_dir = round(random.uniform(0.0, 360.0), 1)
            self.spn_wdir.setValue(rolled_dir)

        ext_spec = self._selected_ext_controller()
        fb_mode = "external_ctrl" if ext_spec is not None else str(self.cmb_fb.currentData())

        cfg = WindLandingConfig(
            drone=self.drone_spec,
            dock=self.dock_spec,
            feedback_mode=fb_mode,
            controller_spec=ext_spec,
            h_approach_m=self.spn_happ.value(),
            h_cut_m=self.spn_hcut.value(),
            active_h_cut=self.chk_active_cut.isChecked(),
            mu=self.spn_mu.value(),
            wind_enabled=self.chk_wind_en.isChecked(),
            wind_speed_mps=self.spn_wspd.value(),
            wind_dir_deg=self.spn_wdir.value(),
            wind_gust_mps=self.spn_wgst.value(),
            wind_gust_period_s=self.spn_wper.value(),
            wind_gust_jitter=0.35,
            wind_turb=self.spn_wtrb.value(),
            wind_seed=self.spn_wseed.value(),
            ge_enabled=self.chk_ge_en.isChecked(),
            ge_preset=self.cmb_ge_preset.currentText(),
            ge_ige=self.chk_ge_ige.isChecked(),
            ge_recirc=self.chk_ge_recirc.isChecked(),
            ge_turb=self.chk_ge_turb.isChecked(),
            ge_seed=self.spn_ge_seed.value(),
            open_gz_gui=self.chk_gz_gui.isChecked(),
            skin_id=self.skin_id,
            show_logos=self.show_logos,
            enable_hud_preview=self.chk_opencv_hud.isChecked(),
        )

        self._reset_plot_lims()
        self._rebuild_static_scene(None)
        self.lbl_vision_live.setText("OpenCV: ids=— | reproj=— px | FP=0 | FSM=— | d_hat=(—) m/s² | QP=— ms")

        self.btn_start.setEnabled(False)
        self.btn_autotest.setEnabled(False)
        self.btn_stop.setEnabled(True)
        self.lbl_verdict.setText("Đang khởi chạy SITL Precision Landing...")
        self.lbl_verdict.setStyleSheet("background-color: #eef2f5; font-weight: bold; color: #222;")

        self.worker = _WindTrialWorker(self.runner, cfg)
        self.worker.sample_ready.connect(self._on_sample)
        self.worker.status_changed.connect(self._on_status)
        self.worker.ready_to_release.connect(self._on_ready_to_release)
        self.worker.finished_trial.connect(lambda res, c=cfg: self._on_finished(c, res))
        self.worker.start()

    def start_autotest(self) -> None:
        if self.drone_spec is None or self.dock_spec is None:
            QtWidgets.QMessageBox.warning(self, "Thiếu model", "Vui lòng chọn cả Drone và Dock version.")
            return
        if (self.worker is not None and self.worker.isRunning()) or (
            self._batch_worker is not None and self._batch_worker.isRunning()
        ):
            return
        ext_spec = self._selected_ext_controller()
        if ext_spec is not None and ext_spec.kind != "python" and not ext_spec.built:
            QtWidgets.QMessageBox.warning(
                self, "Chưa biên dịch", f"Controller '{ext_spec.name}' chưa được build. Hãy bấm nút 'Build' trước."
            )
            return

        fb_mode = "external_ctrl" if ext_spec is not None else str(self.cmb_fb.currentData())
        num_trials = int(self.spn_autotest_n.value())
        base_cfg = WindLandingConfig(
            drone=self.drone_spec,
            dock=self.dock_spec,
            feedback_mode=fb_mode,
            controller_spec=ext_spec,
            h_approach_m=self.spn_happ.value(),
            h_cut_m=self.spn_hcut.value(),
            active_h_cut=self.chk_active_cut.isChecked(),
            mu=self.spn_mu.value(),
            wind_enabled=self.chk_wind_en.isChecked(),
            wind_speed_mps=self.spn_wspd.value(),
            wind_dir_deg=self.spn_wdir.value(),
            wind_gust_mps=self.spn_wgst.value(),
            wind_gust_period_s=self.spn_wper.value(),
            wind_gust_jitter=0.35,
            wind_turb=self.spn_wtrb.value(),
            wind_seed=self.spn_wseed.value(),
            ge_enabled=self.chk_ge_en.isChecked(),
            ge_preset=self.cmb_ge_preset.currentText(),
            ge_ige=self.chk_ge_ige.isChecked(),
            ge_recirc=self.chk_ge_recirc.isChecked(),
            ge_turb=self.chk_ge_turb.isChecked(),
            ge_seed=self.spn_ge_seed.value(),
            open_gz_gui=False,
            skin_id=self.skin_id,
            show_logos=self.show_logos,
            enable_hud_preview=False,
        )
        batch_seed, schedule = generate_trial_schedule(
            base_cfg,
            num_trials=num_trials,
            randomize_seed=self.chk_rand_seed.isChecked(),
            randomize_dir=self.chk_rand_dir.isChecked(),
        )
        self._gz_watch_timer.stop()
        self._batch_records = []
        self._batch_id = f"b_{datetime.now().strftime('%H%M%S')}_{batch_seed}"
        self.prg_autotest.setRange(0, len(schedule))
        self.prg_autotest.setValue(0)
        self.prg_autotest.setFormat(f"Auto Test: đang chạy (%v/{len(schedule)})")
        self.btn_start.setEnabled(False)
        self.btn_autotest.setEnabled(False)
        self.btn_stop.setEnabled(True)
        ctrl_lbl = ext_spec.name if ext_spec is not None else fb_mode
        self.lbl_verdict.setText(
            f"Auto Test ({len(schedule)} lượt headless) — '{ctrl_lbl}' | batch_seed={batch_seed} | "
            f"gió {base_cfg.wind_speed_mps:.1f}+{base_cfg.wind_gust_mps:.1f} m/s"
        )
        self.lbl_verdict.setStyleSheet("background-color: #eef2f5; font-weight: bold; color: #0f172a;")

        self._batch_worker = _BatchAutoTestWorker(self.runner, schedule)
        self._batch_worker.trial_started.connect(self._on_batch_trial_started)
        self._batch_worker.sample_ready.connect(self._on_sample)
        self._batch_worker.status_changed.connect(self._on_status)
        self._batch_worker.trial_finished.connect(self._on_batch_trial_finished)
        self._batch_worker.batch_finished.connect(self._on_batch_finished)
        self._batch_worker.start()

    def _clear_live_traj(self) -> None:
        self._traj_t.clear()
        self._traj_x_mm.clear()
        self._traj_y_mm.clear()
        self._traj_z_mm.clear()
        self._traj_h_m.clear()
        self._traj_roll.clear()
        self._traj_pitch.clear()
        self._traj_yaw.clear()
        self._traj_vw.clear()
        self._traj_fw.clear()
        self._traj_fz_ige.clear()
        self._traj_dhat_xy.clear()
        self._last_plot_t = 0.0

    def _on_batch_trial_started(self, idx: int, total: int, cfg: WindLandingConfig) -> None:
        self._clear_live_traj()
        self.spn_wseed.setValue(cfg.wind_seed)
        self.spn_ge_seed.setValue(cfg.ge_seed)
        self.spn_wdir.setValue(cfg.wind_dir_deg)
        self._reset_plot_lims()
        self._rebuild_static_scene(None)
        self.lbl_vision_live.setText("OpenCV: ids=— | reproj=— px | FP=0 | FSM=— | d_hat=(—) m/s² | QP=— ms")
        self.prg_autotest.setFormat(f"Auto Test: lượt {idx}/{total} (seed={cfg.wind_seed}, {cfg.wind_dir_deg:.0f}°)")

    def _on_batch_trial_finished(
        self, idx: int, total: int, cfg: WindLandingConfig, res: WindLandingResult
    ) -> None:
        self.prg_autotest.setValue(idx)
        rec = self._record_and_append_result(cfg, res, batch_id=self._batch_id, trial_idx=idx)
        if rec is not None:
            self._batch_records.append(rec)
        if res.outcome not in ("ERROR", "STOPPED"):
            self._fit_plot_lims_tight()
            self._rebuild_static_scene((res.y_f_m * 1000.0, res.z_f_m * 1000.0, res.roll_f_deg))
        self.lbl_verdict.setText(
            f"[Auto Test {idx}/{total}] {res.outcome} | dx={res.x_f_m*1000:+.1f} dy={res.y_f_m*1000:+.1f} mm "
            f"| yaw={res.yaw_f_deg:+.1f}° | t={res.land_time_s:.1f}s | FP={res.aruco_fp}"
        )

    def _on_batch_finished(self, completed: int, total: int, stopped_early: bool) -> None:
        self.btn_start.setEnabled(True)
        self.btn_autotest.setEnabled(True)
        self.btn_stop.setEnabled(False)
        stats = compute_controller_stats(self._batch_records)
        summary_txt = format_summary_lines(stats)
        if stopped_early:
            self.prg_autotest.setFormat(f"Auto Test: đã dừng ({completed}/{total})")
            self.lbl_verdict.setText(f"Auto Test đã dừng tại {completed}/{total} lượt.")
            self.lbl_verdict.setStyleSheet("background-color: #fef5e7; color: #7d5100; font-weight: bold;")
        else:
            self.prg_autotest.setFormat(f"Auto Test: hoàn tất {completed}/{total}")
            self.lbl_verdict.setText(f"Hoàn tất Auto Test {completed}/{total} lượt! {summary_txt.splitlines()[0] if stats else ''}")
            self.lbl_verdict.setStyleSheet("background-color: #e6f4ea; color: #145a32; font-weight: bold;")
        if len(self._batch_records) >= 2:
            csv_p, _json_p, md_p = export_evaluation_bundle(
                self._batch_records, SIM_ROOT / "tests/gui_captures", prefix="wind_autotest"
            )
            self.status_message.emit(f"Auto Test lưu báo cáo: {md_p.name} + {csv_p.name}")

    def _check_live_gz(self) -> None:
        busy = (self.worker is not None and self.worker.isRunning()) or (
            self._batch_worker is not None and self._batch_worker.isRunning()
        )
        if not busy and not self.runner.has_active_gz():
            self._gz_watch_timer.stop()
            self.btn_stop.setEnabled(False)
            self.status_message.emit("Cửa sổ Gazebo 3D (Tab 3) đã đóng.")

    def stop_trial(self) -> None:
        self._gz_watch_timer.stop()
        self._awaiting_release = False
        self.btn_start.setText("Start")
        running_batch = self._batch_worker is not None and self._batch_worker.isRunning()
        running_worker = self.worker is not None and self.worker.isRunning()
        if running_batch and self._batch_worker is not None:
            self._batch_worker.request_stop()
        else:
            self.runner.stop()
        self.btn_stop.setEnabled(False)
        if running_batch:
            self.lbl_verdict.setText("Đang dừng chuỗi Auto Test Tab 3...")
        elif running_worker:
            self.lbl_verdict.setText("Đang dừng tiến trình Tab 3...")
        else:
            self.status_message.emit("Đã đóng cửa sổ Gazebo 3D (Tab 3).")

    def reset_state(self) -> None:
        self._gz_watch_timer.stop()
        self._awaiting_release = False
        self.btn_start.setText("Start")
        if self._batch_worker is not None and self._batch_worker.isRunning():
            self._batch_worker.request_stop()
            self._batch_worker.wait(4000)
        self.runner.stop()
        if self.worker is not None and self.worker.isRunning():
            self.worker.wait(3000)
        self.btn_start.setEnabled(True)
        self.btn_autotest.setEnabled(True)
        self.btn_stop.setEnabled(False)
        self.prg_autotest.setValue(0)
        self.prg_autotest.setRange(0, int(self.spn_autotest_n.value()))
        self.prg_autotest.setFormat("Auto Test: sẵn sàng (%v/%m)")
        self._clear_live_traj()
        self.lbl_vision_live.setText("OpenCV: ids=— | reproj=— px | FP=0 | FSM=— | d_hat=(—) m/s² | QP=— ms")
        self.chk_wind_en.setChecked(True)
        self.chk_rand_seed.setChecked(True)
        self.chk_rand_dir.setChecked(True)
        self.spn_wspd.setValue(6.0)
        self.spn_wdir.setValue(90.0)
        self.spn_wgst.setValue(2.2)
        self.spn_wper.setValue(6.0)
        self.spn_wtrb.setValue(0.18)
        self.spn_wseed.setValue(42)
        self.chk_ge_en.setChecked(True)
        self.cmb_ge_preset.setCurrentText("nominal")
        self.chk_ge_ige.setChecked(True)
        self.chk_ge_recirc.setChecked(True)
        self.chk_ge_turb.setChecked(True)
        self.spn_ge_seed.setValue(42)
        self.spn_happ.setValue(1.50)
        self.spn_hcut.setValue(0.045)
        self.chk_active_cut.setChecked(False)
        self.spn_hcut.setEnabled(False)
        self.spn_mu.setValue(self.dock_spec.mu_wing_default if self.dock_spec is not None else 0.22)
        self.lbl_verdict.setText("Đã reset thông số & đồ thị Tab 3.")
        self.lbl_verdict.setStyleSheet("background-color: #f4f4f4; font-weight: bold;")
        self.lbl_wind_live.setText("Wind: V_w = — m/s | F_w = — N | τ_z = — N·m | gust = — | mode = —")
        self.lbl_ge_live.setText("GE:   Fz_ige = — N | F_rec_y = — N | tau_rec_x = — N·m | max_omega = — rad/s")
        self._reset_plot_lims()
        self._rebuild_static_scene(None)

    def shutdown(self) -> None:
        self._gz_watch_timer.stop()
        if self._batch_worker is not None and self._batch_worker.isRunning():
            self._batch_worker.request_stop()
            self._batch_worker.wait(4000)
        self.runner.stop()
        if self.worker is not None and self.worker.isRunning():
            self.worker.wait(3000)

    def _on_status(self, msg: str) -> None:
        self.status_message.emit(msg)
        self.lbl_verdict.setText(msg)

    def _on_sample(self, smp: dict[str, Any]) -> None:
        t, x, y, z, roll, pitch, yaw = smp["pose"]
        floor_z = self.dock_spec.floor_z_m if self.dock_spec is not None else 0.012
        yaw_err = ((yaw + 180.0) % 360.0) - 180.0
        self._traj_t.append(t)
        self._traj_x_mm.append(x * 1000.0)
        self._traj_y_mm.append(y * 1000.0)
        self._traj_z_mm.append(z * 1000.0)
        self._traj_h_m.append(max(0.0, z - floor_z))
        self._traj_roll.append(roll)
        self._traj_pitch.append(pitch)
        self._traj_yaw.append(yaw_err)

        w = smp.get("wind") or []
        vw_mag = 0.0
        fw_mag = 0.0
        if len(w) >= 12:
            vw_mag = math.sqrt(w[2] * w[2] + w[3] * w[3] + w[4] * w[4])
            fw_mag = math.sqrt(w[5] * w[5] + w[6] * w[6] + w[7] * w[7])
            tau_z = w[12] if len(w) >= 13 else 0.0
            self.lbl_wind_live.setText(
                f"Wind: V_w={vw_mag:.2f} m/s ({w[2]:+.1f}X,{w[3]:+.1f}Y) | F_w={fw_mag:.2f} N | "
                f"τ_z={tau_z:+.3f} N·m | gust={w[10]:.2f} | mode={smp.get('mode', '')}"
            )
        self._traj_vw.append(vw_mag)
        self._traj_fw.append(fw_mag)

        ge = smp.get("ge") or []
        fz_ige = 0.0
        if len(ge) >= 14:
            fz_ige = float(ge[5])
            self.lbl_ge_live.setText(
                f"GE:   Fz_ige={fz_ige:+.2f} N | F_rec_y={ge[7]:+.2f} N | "
                f"tau_rec_x={ge[8]:+.3f} N·m | max_omega={ge[13]:.0f} rad/s"
            )
        self._traj_fz_ige.append(fz_ige)

        ext = smp.get("ext") or {}
        dh = ext.get("d_hat") or (0.0, 0.0, 0.0)
        dhat_xy = math.hypot(float(dh[0]), float(dh[1]))
        self._traj_dhat_xy.append(dhat_xy)
        ids_txt = str(ext.get("ids") or smp.get("ids") or [])
        fsm_txt = ext.get("fsm") or smp.get("mode") or "—"
        self.lbl_vision_live.setText(
            f"OpenCV: ids={ids_txt} | reproj={float(ext.get('reproj', 0.0)):.2f} px | "
            f"FP={int(ext.get('fp', 0))} | FSM={fsm_txt} | "
            f"d_hat=({dh[0]:+.2f},{dh[1]:+.2f}) m/s² | QP={float(ext.get('qp_ms', 0.0)):.2f} ms"
        )

        # Fast blitted plot refresh up to 10 Hz during live flight (stays < 5 ms)
        now_wall = time.monotonic()
        if (now_wall - self._last_plot_t) >= 0.10:
            self._last_plot_t = now_wall
            self._update_plots_fast((y * 1000.0, z * 1000.0, roll))

    def _refresh_summary_box(self) -> None:
        stats = compute_controller_stats(self.history)
        self.lbl_batch_summary.setText(format_summary_lines(stats))

    def _record_and_append_result(
        self,
        cfg: WindLandingConfig,
        res: WindLandingResult,
        batch_id: str = "",
        trial_idx: int = 0,
    ) -> dict[str, Any] | None:
        if res.outcome == "STOPPED":
            return None
        rec = make_trial_record(cfg, res, batch_id=batch_id, trial_idx=trial_idx)
        self.history.append(rec)
        row = self.tbl.rowCount()
        self.tbl.insertRow(row)
        vals = [
            rec["dock"], rec["controller"], rec["wind_mps"], f"{rec['wind_dir_deg']:.0f}°",
            str(rec["wind_seed"]), rec["ge"], rec["outcome"],
            f"{rec['err_x_mm']:+.1f}", f"{rec['err_y_mm']:+.1f}",
            f"{rec['yaw_f_deg']:+.1f}/{rec['max_yaw_err_deg']:.1f}",
            f"{rec['max_tilt_deg']:.1f}", f"{rec['land_time_s']:.1f}",
        ]
        for col, txt in enumerate(vals):
            item = QtWidgets.QTableWidgetItem(txt)
            if col == 6:
                if rec["outcome"] == "SUCCESS_CENTERED":
                    item.setForeground(QtCore.Qt.darkGreen)
                elif rec["outcome"] == "WEDGED_WALL":
                    item.setForeground(QtCore.Qt.darkYellow)
                else:
                    item.setForeground(QtCore.Qt.darkRed)
            self.tbl.setItem(row, col, item)
        self.tbl.scrollToBottom()
        self._refresh_summary_box()
        return rec

    def _on_finished(self, cfg: WindLandingConfig, res: WindLandingResult) -> None:
        self._awaiting_release = False
        self.btn_start.setText("Start")
        self.btn_start.setEnabled(True)
        self.btn_autotest.setEnabled(True)
        gz_open = self.runner.has_active_gz()
        self.btn_stop.setEnabled(gz_open)
        if gz_open:
            self._gz_watch_timer.start()
            self.status_message.emit(
                f"Hoàn tất Tab 3 ({res.outcome}) — Cửa sổ Gazebo 3D đang giữ mở (nhấn Stop để đóng)."
            )
        else:
            self._gz_watch_timer.stop()
            self.status_message.emit(f"Hoàn tất Tab 3: {res.outcome}")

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
            f"{res.outcome}  |  err=({res.x_f_m*1000:+.1f}, {res.y_f_m*1000:+.1f}) mm  "
            f"yaw={res.yaw_f_deg:+.1f}° (max {res.max_yaw_err_deg:.1f}°)  tilt_max={res.max_tilt_deg:.1f}°  "
            f"|  V_max={res.peak_wind_mps:.1f} m/s  F_w={res.peak_wind_force_n:.2f} N  "
            f"seed={cfg.wind_seed} dir={cfg.wind_dir_deg:.0f}°  t={res.land_time_s:.1f} s  "
            f"tgt={res.targets_sent}  FP={res.aruco_fp}"
        )
        self.lbl_verdict.setStyleSheet(f"background-color: {bg}; color: {fg}; font-weight: bold;")
        self._fit_plot_lims_tight()
        self._rebuild_static_scene((res.y_f_m * 1000.0, res.z_f_m * 1000.0, res.roll_f_deg))
        self._record_and_append_result(cfg, res)

    def _on_canvas_resize(self, _event: Any) -> None:
        self._bg_dirty = True

    def _reset_plot_lims(self) -> None:
        h_top = max(2.0, self.spn_happ.value() + 0.30)
        self._plot_lims = {
            "t": (0.0, 15.0),
            "xy": (-120.0, 120.0),
            "h": (0.0, h_top),
            "yaw": (-25.0, 25.0),
            "att": (-20.0, 20.0),
            "force": (-2.0, 8.0),
        }

    def _fit_plot_lims_tight(self) -> None:
        if not self._traj_t:
            self._reset_plot_lims()
            return

        def _pad(vals: list[float], min_span: float, lo_clamp: float | None = None) -> tuple[float, float]:
            vmin = min(vals)
            vmax = max(vals)
            span = max(vmax - vmin, min_span)
            mid = 0.5 * (vmin + vmax)
            lo = min(vmin, mid - 0.5 * span) - 0.12 * span
            hi = max(vmax, mid + 0.5 * span) + 0.12 * span
            if lo_clamp is not None:
                lo = max(lo_clamp, lo)
            return (lo, hi)

        t_lo = min(self._traj_t)
        t_hi = max(self._traj_t)
        if t_hi <= t_lo:
            t_hi = t_lo + 1.0
        self._plot_lims = {
            "t": (t_lo, t_hi + 0.04 * (t_hi - t_lo)),
            "xy": _pad(self._traj_y_mm + self._traj_x_mm, 80.0),
            "h": _pad(self._traj_h_m, 0.5, lo_clamp=0.0),
            "yaw": _pad(self._traj_yaw, 10.0),
            "att": _pad(self._traj_roll + self._traj_pitch + self._traj_vw, 10.0),
            "force": _pad(self._traj_fw + self._traj_fz_ige + self._traj_dhat_xy, 4.0),
        }

    def _apply_plot_lims(self) -> None:
        if not self._plot_lims:
            self._reset_plot_lims()
        t_lo, t_hi = self._plot_lims["t"]
        for ax in (self.ax_xy, self.ax_hyaw, self.ax_att, self.ax_force):
            ax.set_xlim(t_lo, t_hi)
        self.ax_xy.set_ylim(*self._plot_lims["xy"])
        self.ax_hyaw.set_ylim(*self._plot_lims["h"])
        self.ax_yaw_twin.set_ylim(*self._plot_lims["yaw"])
        self.ax_att.set_ylim(*self._plot_lims["att"])
        self.ax_force.set_ylim(*self._plot_lims["force"])

    def _maybe_expand_limits(self) -> bool:
        if not self._traj_t:
            return False
        if not self._plot_lims:
            self._reset_plot_lims()
        changed = False

        t_cur = self._traj_t[-1]
        t_lo, t_hi = self._plot_lims["t"]
        if t_cur < t_lo:
            self._plot_lims["t"] = (t_cur, t_hi)
            changed = True
        elif t_cur > t_hi:
            self._plot_lims["t"] = (t_lo, t_hi + max(10.0, t_cur - t_hi + 5.0))
            changed = True

        def _check_axis(key: str, val: float, margin: float = 0.28, lo_clamp: float | None = None) -> None:
            nonlocal changed
            lo, hi = self._plot_lims[key]
            span = max(hi - lo, 1.0)
            if val < lo:
                new_lo = val - margin * span
                if lo_clamp is not None:
                    new_lo = max(lo_clamp, new_lo)
                self._plot_lims[key] = (new_lo, hi)
                changed = True
            elif val > hi:
                self._plot_lims[key] = (lo, val + margin * span)
                changed = True

        _check_axis("xy", self._traj_y_mm[-1])
        _check_axis("xy", self._traj_x_mm[-1])
        _check_axis("h", self._traj_h_m[-1], lo_clamp=0.0)
        _check_axis("yaw", self._traj_yaw[-1])
        _check_axis("att", self._traj_roll[-1])
        _check_axis("att", self._traj_pitch[-1])
        _check_axis("att", self._traj_vw[-1])
        _check_axis("force", self._traj_fw[-1])
        _check_axis("force", self._traj_fz_ige[-1])
        _check_axis("force", self._traj_dhat_xy[-1])

        if changed:
            self._apply_plot_lims()
        return changed

    def _drone_polygon_pts(self, drone_pose_yzr: tuple[float, float, float]) -> list[tuple[float, float]]:
        dy_mm, dz_mm, roll_deg = drone_pose_yzr
        w_mm = (self.drone_spec.lower_width_m if self.drone_spec else 0.08124) * 1000.0
        h_mm = (self.drone_spec.lower_height_m if self.drone_spec else 0.04352) * 1000.0
        rect_pts = [(-w_mm / 2, 0.0), (w_mm / 2, 0.0), (w_mm / 2, h_mm), (-w_mm / 2, h_mm)]
        r_rad = math.radians(roll_deg)
        cr, sr = math.cos(r_rad), math.sin(r_rad)
        return [(-(dy_mm + cr * py_b - sr * pz_b), dz_mm + sr * py_b + cr * pz_b) for py_b, pz_b in rect_pts]

    def _sync_dynamic_data(self, drone_pose_yzr: tuple[float, float, float] | None) -> None:
        if not hasattr(self, "_line_yz_traj"):
            return
        t_arr = self._traj_t
        if self._traj_y_mm:
            self._line_yz_traj.set_data([-v for v in self._traj_y_mm], self._traj_z_mm)
        else:
            self._line_yz_traj.set_data([], [])

        if drone_pose_yzr is not None:
            self._poly_drone.set_xy(self._drone_polygon_pts(drone_pose_yzr))
            self._poly_drone.set_visible(True)
        else:
            self._poly_drone.set_visible(False)

        self._line_y.set_data(t_arr, self._traj_y_mm)
        self._line_x.set_data(t_arr, self._traj_x_mm)
        self._line_h.set_data(t_arr, self._traj_h_m)
        self._line_yaw.set_data(t_arr, self._traj_yaw)
        self._line_roll.set_data(t_arr, self._traj_roll)
        self._line_pitch.set_data(t_arr, self._traj_pitch)
        self._line_vw.set_data(t_arr, self._traj_vw)
        self._line_fw.set_data(t_arr, self._traj_fw)
        self._line_fz_ige.set_data(t_arr, self._traj_fz_ige)
        self._line_dhat.set_data(t_arr, self._traj_dhat_xy)

    def _rebuild_static_scene(self, drone_pose_yzr: tuple[float, float, float] | None) -> None:
        self.ax_yz.clear()
        self.ax_xy.clear()
        self.ax_hyaw.clear()
        self.ax_yaw_twin.clear()
        self.ax_att.clear()
        self.ax_force.clear()

        # --- 1. Static V-funnel Y-Z cross section ---
        y_lim = 260.0
        slot_hw_mm = 43.0
        if self.dock_spec is not None:
            y_lim = max(210.0, self.dock_spec.dock_bbox_y_half_m * 1000.0 * 0.95)
            slot_hw_mm = self.dock_spec.slot_width_m * 500.0
            for seg in self.dock_spec.yz_segments:
                y0, z0 = -seg.p0[0] * 1000.0, seg.p0[1] * 1000.0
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

        if self.chk_wind_en.isChecked() and self.spn_wspd.value() > 0.0:
            vy = self.spn_wspd.value() * math.sin(math.radians(self.spn_wdir.value()))
            if abs(vy) > 0.2:
                x_start = 120.0 if vy > 0 else -120.0
                dx_arr = -110.0 if vy > 0 else 110.0
                self.ax_yz.annotate(
                    f"Gió {vy:+.1f} m/s",
                    xy=(x_start + dx_arr, 185.0),
                    xytext=(x_start, 185.0),
                    arrowprops=dict(arrowstyle="->", color="#2e6f95", lw=1.8),
                    fontsize=7.5,
                    color="#2e6f95",
                    va="center",
                    ha="left" if vy > 0 else "right",
                )

        self.ax_yz.set_title("Mặt cắt Y–Z & gió ngang", fontsize=9)
        self.ax_yz.set_xlabel("+Y (Trái) ← mm → -Y (Phải)", fontsize=7.5)
        self.ax_yz.set_ylabel("Z (mm)", fontsize=7.5)
        self.ax_yz.tick_params(labelsize=7.5)
        self.ax_yz.set_xlim(-y_lim, y_lim)
        self.ax_yz.set_ylim(-5, 220)
        self.ax_yz.grid(True, linestyle=":", linewidth=0.6, color="#cccccc")
        self.ax_yz.set_aspect("equal", adjustable="box")

        # --- 2. Static 2x2 Diagnostics Grid ---
        self.ax_xy.axhline(0, color="#aaaaaa", linewidth=0.6, linestyle="--")
        self.ax_xy.axhline(slot_hw_mm, color="#d4a373", linewidth=0.6, linestyle=":")
        self.ax_xy.axhline(-slot_hw_mm, color="#d4a373", linewidth=0.6, linestyle=":")
        self.ax_xy.set_title("Độ lệch ngang y(t) & dọc x(t) (mm)", fontsize=8.5, pad=4)
        self.ax_xy.set_ylabel("mm", fontsize=7.5)
        self.ax_xy.tick_params(labelsize=7, labelbottom=False)
        self.ax_xy.grid(True, linestyle=":", linewidth=0.6, color="#cccccc")

        self.ax_hyaw.set_title("Độ cao h(t) & Góc lệch Yaw(t)", fontsize=8.5, pad=4)
        self.ax_hyaw.set_ylabel("h (m)", fontsize=7.5, color="#1b7a5c")
        self.ax_yaw_twin.set_ylabel("yaw (°)", fontsize=7.5, color="#c0392b")
        self.ax_yaw_twin.axhline(0, color="#e0b4b0", linewidth=0.5, linestyle="--")
        self.ax_hyaw.tick_params(labelsize=7, labelbottom=False)
        self.ax_yaw_twin.tick_params(labelsize=7, labelcolor="#c0392b")
        self.ax_yaw_twin.yaxis.set_label_position("right")
        self.ax_yaw_twin.yaxis.tick_right()
        self.ax_hyaw.grid(True, linestyle=":", linewidth=0.6, color="#cccccc")

        self.ax_att.axhline(0, color="#aaaaaa", linewidth=0.6, linestyle="--")
        self.ax_att.set_title("Roll / Pitch (°) & Tốc độ gió V_w (m/s)", fontsize=8.5, pad=4)
        self.ax_att.set_xlabel("Thời gian sim (s)", fontsize=7.5)
        self.ax_att.tick_params(labelsize=7)
        self.ax_att.grid(True, linestyle=":", linewidth=0.6, color="#cccccc")

        self.ax_force.axhline(0, color="#aaaaaa", linewidth=0.6, linestyle="--")
        self.ax_force.set_title("Lực gió F_w, Đệm khí IGE & Bù LESO |d_hat|", fontsize=8.5, pad=4)
        self.ax_force.set_xlabel("Thời gian sim (s)", fontsize=7.5)
        self.ax_force.tick_params(labelsize=7)
        self.ax_force.grid(True, linestyle=":", linewidth=0.6, color="#cccccc")

        # --- 3. Persistent animated artists (legends stay baked into static background) ---
        self._line_yz_traj, = self.ax_yz.plot([], [], color="#666666", linestyle="--", linewidth=1.1, animated=True)
        self._poly_drone = patches.Polygon(
            [(0.0, 0.0), (0.0, 0.0), (0.0, 0.0)],
            closed=True,
            facecolor="#d9e2ec",
            edgecolor="#1f3a5f",
            linewidth=1.4,
            animated=True,
            visible=False,
        )
        self.ax_yz.add_patch(self._poly_drone)

        self._line_y, = self.ax_xy.plot([], [], color="#1f3a5f", linewidth=1.3, label="y ngang", animated=True)
        self._line_x, = self.ax_xy.plot([], [], color="#c06c2b", linestyle="--", linewidth=1.1, label="x dọc", animated=True)
        self.ax_xy.legend(loc="upper right", fontsize=6.5, frameon=False, ncol=2)

        self._line_h, = self.ax_hyaw.plot([], [], color="#1b7a5c", linewidth=1.3, label="h (m)", animated=True)
        self._line_yaw, = self.ax_yaw_twin.plot([], [], color="#c0392b", linestyle="--", linewidth=1.1, label="yaw (°)", animated=True)
        self.ax_hyaw.legend([self._line_h, self._line_yaw], ["h (m)", "yaw (°)"], loc="upper right", fontsize=6.5, frameon=False, ncol=2)

        self._line_roll, = self.ax_att.plot([], [], color="#1f3a5f", linewidth=1.2, label="roll (°)", animated=True)
        self._line_pitch, = self.ax_att.plot([], [], color="#7f5539", linestyle="-.", linewidth=1.0, label="pitch (°)", animated=True)
        self._line_vw, = self.ax_att.plot([], [], color="#2e86ab", linestyle="--", linewidth=1.1, label="V_w (m/s)", animated=True)
        self.ax_att.legend(loc="upper right", fontsize=6.5, frameon=False, ncol=3)

        self._line_fw, = self.ax_force.plot([], [], color="#2e6f95", linewidth=1.2, label="F_w (N)", animated=True)
        self._line_fz_ige, = self.ax_force.plot([], [], color="#5c6b73", linestyle=":", linewidth=1.2, label="Fz_ige (N)", animated=True)
        self._line_dhat, = self.ax_force.plot([], [], color="#d97706", linewidth=1.2, label="|d_hat_xy| (m/s²)", animated=True)
        self.ax_force.legend(loc="upper right", fontsize=6.5, frameon=False, ncol=3)

        self._dyn_yz_artists = [self._line_yz_traj, self._poly_drone]
        self._dyn_main_artists = [
            (self.ax_xy, self._line_y),
            (self.ax_xy, self._line_x),
            (self.ax_hyaw, self._line_h),
            (self.ax_yaw_twin, self._line_yaw),
            (self.ax_att, self._line_roll),
            (self.ax_att, self._line_pitch),
            (self.ax_att, self._line_vw),
            (self.ax_force, self._line_fw),
            (self.ax_force, self._line_fz_ige),
            (self.ax_force, self._line_dhat),
        ]

        if not self._plot_lims:
            self._reset_plot_lims()
        self._apply_plot_lims()
        self._sync_dynamic_data(drone_pose_yzr)
        self._bg_dirty = True
        self._bg_yz = None
        self._bg_main = None
        self._update_plots_fast(drone_pose_yzr)

    def _rebuild_backgrounds(self) -> None:
        show_drone = self._poly_drone.get_visible()
        for art in self._dyn_yz_artists:
            art.set_visible(False)
        for _ax, art in self._dyn_main_artists:
            art.set_visible(False)

        self.canvas_yz.draw()
        self.canvas.draw()
        self._bg_yz = self.canvas_yz.copy_from_bbox(self.fig_yz.bbox)
        self._bg_main = self.canvas.copy_from_bbox(self.fig.bbox)

        self._line_yz_traj.set_visible(True)
        self._poly_drone.set_visible(show_drone)
        for _ax, art in self._dyn_main_artists:
            art.set_visible(True)
        self._bg_dirty = False

    def _update_plots_fast(self, drone_pose_yzr: tuple[float, float, float] | None) -> None:
        self._sync_dynamic_data(drone_pose_yzr)
        lims_changed = self._maybe_expand_limits()
        if self._bg_dirty or self._bg_yz is None or self._bg_main is None or lims_changed:
            self._rebuild_backgrounds()

        self.canvas_yz.restore_region(self._bg_yz)
        self.ax_yz.draw_artist(self._line_yz_traj)
        if self._poly_drone.get_visible():
            self.ax_yz.draw_artist(self._poly_drone)
        self.canvas_yz.blit(self.fig_yz.bbox)

        self.canvas.restore_region(self._bg_main)
        for ax, art in self._dyn_main_artists:
            ax.draw_artist(art)
        self.canvas.blit(self.fig.bbox)

    def _redraw_plots(self, drone_pose_yzr: tuple[float, float, float] | None) -> None:
        self._rebuild_static_scene(drone_pose_yzr)

    def _export_csv(self) -> None:
        if not self.history:
            return
        csv_p, json_p, md_p = export_evaluation_bundle(
            self.history, SIM_ROOT / "tests/gui_captures", prefix="wind_precland_report"
        )
        self.status_message.emit(f"Đã xuất báo cáo: {csv_p.name}, {json_p.name}, {md_p.name}")

    def _clear_history(self) -> None:
        self.history.clear()
        self.tbl.setRowCount(0)
        self._refresh_summary_box()

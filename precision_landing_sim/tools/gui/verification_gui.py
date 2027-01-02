#!/usr/bin/env python3
"""Minimalist Multi-Version Verification GUI for precision_landing_sim.

Run via:
    ./precision_landing_sim/run_verification_gui.sh
"""

from __future__ import annotations

import os
import signal
import sys
import warnings
from pathlib import Path

warnings.filterwarnings("ignore", message="Unable to import Axes3D.*", category=UserWarning)

# Capture clean environment and sanitize OpenCV Qt plugin path BEFORE QApplication.
_REPO_ROOT = Path(__file__).resolve().parent.parent.parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from precision_landing_sim.tools.gui.sim_backends import sanitize_qt_env_in_process

sanitize_qt_env_in_process()

from PyQt5 import QtCore, QtGui, QtWidgets

from precision_landing_sim.tools.gui.model_registry import ModelRegistry
from precision_landing_sim.tools.gui.skin_manager import SKIN_PRESETS
from precision_landing_sim.tools.gui.tab_aruco_altitude import ArucoAltitudeTab
from precision_landing_sim.tools.gui.tab_dock_mechanics import DockMechanicsTab
from precision_landing_sim.tools.gui.tab_wind_landing import WindLandingTab


class AddVersionDialog(QtWidgets.QDialog):
    """Minimal dialog to clone an existing version or import an external model folder."""

    def __init__(self, registry: ModelRegistry, parent: QtWidgets.QWidget | None = None) -> None:
        super().__init__(parent)
        self.registry = registry
        self.setWindowTitle("Thêm Version Model mới")
        self.setMinimumWidth(420)
        self.created_name: str | None = None
        self._build_ui()

    def _build_ui(self) -> None:
        lay = QtWidgets.QVBoxLayout(self)
        tabs = QtWidgets.QTabWidget()

        # Tab A: Clone existing model
        w_clone = QtWidgets.QWidget()
        fc = QtWidgets.QFormLayout(w_clone)
        self.cmb_src = QtWidgets.QComboBox()
        for n in self.registry.list_docks() + self.registry.list_drones():
            self.cmb_src.addItem(n)
        self.txt_new = QtWidgets.QLineEdit()
        self.txt_new.setPlaceholderText("vd: landing_dock_v2 hoặc xb_drone_v2")
        self.txt_desc = QtWidgets.QLineEdit()
        self.spn_mass_scale = QtWidgets.QDoubleSpinBox()
        self.spn_mass_scale.setRange(0.2, 5.0)
        self.spn_mass_scale.setSingleStep(0.05)
        self.spn_mass_scale.setValue(1.00)
        self.spn_mu_wing = QtWidgets.QDoubleSpinBox()
        self.spn_mu_wing.setRange(0.0, 0.90)
        self.spn_mu_wing.setSingleStep(0.02)
        self.spn_mu_wing.setValue(0.0)
        self.spn_mu_wing.setSpecialValueText("giữ nguyên")
        self.spn_mu_floor = QtWidgets.QDoubleSpinBox()
        self.spn_mu_floor.setRange(0.0, 0.90)
        self.spn_mu_floor.setSingleStep(0.02)
        self.spn_mu_floor.setValue(0.0)
        self.spn_mu_floor.setSpecialValueText("giữ nguyên")

        fc.addRow("Model gốc:", self.cmb_src)
        fc.addRow("Tên version mới:", self.txt_new)
        fc.addRow("Ghi chú:", self.txt_desc)
        fc.addRow("Hệ số khối lượng (drone):", self.spn_mass_scale)
        fc.addRow("Ghi đè μ_wing (dock):", self.spn_mu_wing)
        fc.addRow("Ghi đè μ_floor (dock):", self.spn_mu_floor)
        btn_clone = QtWidgets.QPushButton("Tạo bản sao & ghi model_meta.json")
        btn_clone.clicked.connect(self._do_clone)
        fc.addRow("", btn_clone)
        tabs.addTab(w_clone, "Nhân bản từ có sẵn")

        # Tab B: Import folder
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
        fi.addRow("Thư mục chứa model.sdf:", dir_row)
        fi.addRow("Tên đích:", self.txt_imp_name)
        btn_imp = QtWidgets.QPushButton("Import vào models/ & kiểm tra gz sdf -k")
        btn_imp.clicked.connect(self._do_import)
        fi.addRow("", btn_imp)
        tabs.addTab(w_imp, "Import thư mục model")

        lay.addWidget(tabs)
        btn_close = QtWidgets.QPushButton("Đóng")
        btn_close.clicked.connect(self.reject)
        lay.addWidget(btn_close, alignment=QtCore.Qt.AlignRight)

    def _browse_dir(self) -> None:
        d = QtWidgets.QFileDialog.getExistingDirectory(self, "Chọn thư mục model Gazebo")
        if d:
            self.txt_dir.setText(d)

    def _do_clone(self) -> None:
        try:
            ms = self.spn_mass_scale.value() if abs(self.spn_mass_scale.value() - 1.0) > 1e-4 else None
            mw = self.spn_mu_wing.value() if self.spn_mu_wing.value() > 0 else None
            mf = self.spn_mu_floor.value() if self.spn_mu_floor.value() > 0 else None
            spec = self.registry.clone_version(
                self.cmb_src.currentText(),
                self.txt_new.text(),
                description=self.txt_desc.text().strip(),
                mass_scale=ms,
                mu_wing_override=mw,
                mu_floor_override=mf,
            )
            ok, out = self.registry.validate_sdf(spec.sdf_path)
            if not ok:
                QtWidgets.QMessageBox.warning(self, "Cảnh báo SDF", f"Đã tạo nhưng gz sdf -k báo:\n{out}")
            self.created_name = spec.name
            self.accept()
        except Exception as exc:
            QtWidgets.QMessageBox.critical(self, "Lỗi", str(exc))

    def _do_import(self) -> None:
        try:
            spec = self.registry.import_folder(Path(self.txt_dir.text().strip()), self.txt_imp_name.text().strip())
            ok, out = self.registry.validate_sdf(spec.sdf_path)
            if not ok:
                QtWidgets.QMessageBox.warning(self, "Cảnh báo SDF", f"Đã import nhưng gz sdf -k báo:\n{out}")
            self.created_name = spec.name
            self.accept()
        except Exception as exc:
            QtWidgets.QMessageBox.critical(self, "Lỗi", str(exc))


class VerificationWindow(QtWidgets.QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.registry = ModelRegistry()
        self.setWindowTitle("Precision Landing — GUI Kiểm chứng Mô phỏng")
        self.resize(1340, 820)
        self._build_ui()
        self._populate_models()
        self._on_appearance_changed()

    def _build_ui(self) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        main = QtWidgets.QVBoxLayout(central)
        main.setContentsMargins(8, 8, 8, 6)
        main.setSpacing(6)

        # Shared minimalist top bar: Drone / Dock version + Skin / Logos selectors
        top = QtWidgets.QHBoxLayout()
        top.addWidget(QtWidgets.QLabel("Drone version:"))
        self.cmb_drone = QtWidgets.QComboBox()
        self.cmb_drone.setMinimumWidth(165)
        top.addWidget(self.cmb_drone)

        top.addSpacing(10)
        top.addWidget(QtWidgets.QLabel("Dock version:"))
        self.cmb_dock = QtWidgets.QComboBox()
        self.cmb_dock.setMinimumWidth(195)
        top.addWidget(self.cmb_dock)

        self.btn_refresh = QtWidgets.QPushButton("Refresh")
        self.btn_add = QtWidgets.QPushButton("+ Add Version")
        top.addWidget(self.btn_refresh)
        top.addWidget(self.btn_add)

        top.addSpacing(16)
        top.addWidget(QtWidgets.QLabel("Skin:"))
        self.cmb_skin = QtWidgets.QComboBox()
        self.cmb_skin.setMinimumWidth(180)
        for skin_id, label in SKIN_PRESETS:
            self.cmb_skin.addItem(label, skin_id)
        top.addWidget(self.cmb_skin)

        self.chk_logos = QtWidgets.QCheckBox("Hiện logo (XB · DUT · Cơ khí)")
        self.chk_logos.setChecked(True)
        top.addWidget(self.chk_logos)

        top.addStretch(1)
        main.addLayout(top)

        self.lbl_model_info = QtWidgets.QLabel("")
        self.lbl_model_info.setStyleSheet("color: #444444; font-size: 11px; padding-left: 2px;")
        main.addWidget(self.lbl_model_info)

        # Thin separator line
        sep = QtWidgets.QFrame()
        sep.setFrameShape(QtWidgets.QFrame.HLine)
        sep.setFrameShadow(QtWidgets.QFrame.Sunken)
        main.addWidget(sep)

        # Three functional tabs
        self.tabs = QtWidgets.QTabWidget()
        self.tab_dock = DockMechanicsTab()
        self.tab_aruco = ArucoAltitudeTab()
        self.tab_wind = WindLandingTab()
        self.tabs.addTab(self.tab_dock, "1. Cơ học Bệ đáp (Góc lệch · Lệch ngang · Độ nhám)")
        self.tabs.addTab(self.tab_aruco, "2. Camera 2K && ArUco (Chọn && Kiểm chứng Độ cao)")
        self.tabs.addTab(self.tab_wind, "3. Hạ cánh trong Nhiễu gió (ArduPilot Precision Landing)")
        main.addWidget(self.tabs, stretch=1)

        # Status bar
        self.statusBar().showMessage("Sẵn sàng.")

        # Signals
        self.cmb_drone.currentTextChanged.connect(self._on_model_changed)
        self.cmb_dock.currentTextChanged.connect(self._on_model_changed)
        self.cmb_skin.currentIndexChanged.connect(self._on_appearance_changed)
        self.chk_logos.stateChanged.connect(self._on_appearance_changed)
        self.btn_refresh.clicked.connect(self._refresh_models)
        self.btn_add.clicked.connect(self._open_add_dialog)
        self.tab_dock.status_message.connect(self.statusBar().showMessage)
        self.tab_aruco.status_message.connect(self.statusBar().showMessage)
        self.tab_wind.status_message.connect(self.statusBar().showMessage)

    def _populate_models(self, select_name: str | None = None) -> None:
        cur_dr = self.cmb_drone.currentText()
        cur_dk = self.cmb_dock.currentText()

        self.cmb_drone.blockSignals(True)
        self.cmb_dock.blockSignals(True)
        self.cmb_drone.clear()
        self.cmb_dock.clear()
        drones = self.registry.list_drones()
        docks = self.registry.list_docks()
        self.cmb_drone.addItems(drones)
        self.cmb_dock.addItems(docks)

        if select_name in drones:
            self.cmb_drone.setCurrentText(select_name)
        elif cur_dr in drones:
            self.cmb_drone.setCurrentText(cur_dr)

        if select_name in docks:
            self.cmb_dock.setCurrentText(select_name)
        elif cur_dk in docks:
            self.cmb_dock.setCurrentText(cur_dk)

        self.cmb_drone.blockSignals(False)
        self.cmb_dock.blockSignals(False)
        self._on_model_changed()

    def _refresh_models(self) -> None:
        self.registry.refresh()
        self._populate_models()
        self.statusBar().showMessage(
            f"Đã quét lại models/: {len(self.registry.drones)} drone, {len(self.registry.docks)} dock."
        )

    def _open_add_dialog(self) -> None:
        dlg = AddVersionDialog(self.registry, self)
        if dlg.exec_() == QtWidgets.QDialog.Accepted and dlg.created_name:
            self._populate_models(select_name=dlg.created_name)
            self.statusBar().showMessage(f"Đã thêm version mới: {dlg.created_name}")

    def _on_appearance_changed(self) -> None:
        skin_id = str(self.cmb_skin.currentData() or "default")
        show_logos = self.chk_logos.isChecked()
        self.tab_dock.set_appearance(skin_id, show_logos)
        self.tab_aruco.set_appearance(skin_id, show_logos)
        self.tab_wind.set_appearance(skin_id, show_logos)
        skin_label = self.cmb_skin.currentText()
        logo_str = "bật" if show_logos else "tắt"
        self.statusBar().showMessage(
            f"Skin: {skin_label} | Logo XB/DUT/Cơ khí: {logo_str} (áp dụng ở lượt Start tiếp theo)."
        )

    def _on_model_changed(self) -> None:
        dr = self.registry.drones.get(self.cmb_drone.currentText())
        dk = self.registry.docks.get(self.cmb_dock.currentText())
        self.tab_dock.set_models(dr, dk)
        self.tab_aruco.set_models(dr, dk)
        self.tab_wind.set_models(dr, dk)
        parts = []
        if dr:
            parts.append(f"Drone: {dr.total_mass_kg:.2f} kg | W={dr.lower_width_m*1000:.1f} mm")
        if dk:
            parts.append(
                f"Dock: slot={dk.slot_width_m*1000:.1f} mm, α={dk.wing_angle_deg:.1f}°, "
                f"μ_w={dk.mu_wing_default:.2f}, tags={len(dk.aruco_tags)}"
            )
        self.lbl_model_info.setText("  |  ".join(parts))

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        self.tab_dock.shutdown()
        self.tab_aruco.shutdown()
        self.tab_wind.shutdown()
        event.accept()


def main() -> int:
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    # Clean neutral light palette — minimalist, high legibility
    pal = QtGui.QPalette()
    pal.setColor(QtGui.QPalette.Window, QtGui.QColor(246, 246, 246))
    pal.setColor(QtGui.QPalette.WindowText, QtGui.QColor(28, 28, 28))
    pal.setColor(QtGui.QPalette.Base, QtGui.QColor(255, 255, 255))
    pal.setColor(QtGui.QPalette.AlternateBase, QtGui.QColor(242, 242, 242))
    pal.setColor(QtGui.QPalette.Text, QtGui.QColor(28, 28, 28))
    pal.setColor(QtGui.QPalette.Button, QtGui.QColor(238, 238, 238))
    pal.setColor(QtGui.QPalette.ButtonText, QtGui.QColor(28, 28, 28))
    app.setPalette(pal)

    win = VerificationWindow()

    def _sig_handler(_signum: int, _frame: object) -> None:
        win.close()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    win.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())

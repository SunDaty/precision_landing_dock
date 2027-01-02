# Precision Landing Simulation (`precision_landing_sim`)

Mô phỏng hạ cánh chính xác cho quadrotor **`xb_drone`** trong **Gazebo Harmonic 8.15.0 + ArduPilot SITL**, tích hợp hệ thị giác **ArUco 7-tag 3-tầng (`DICT_ARUCO_MIP_36h12` + `SOLVEPNP_SQPNP`)**, **bệ đáp tối ưu (`landing_dock_optimal`)**, **hiệu ứng mặt đất (`RotorGroundEffectPlugin`)**, **nhiễu gió môi trường thực tế (`AmbientWindPlugin`)**, và **GUI kiểm chứng 3 tab**.

> **Tách mã nguồn thực tế:** Phần thuật toán dùng chung cho drone thật (ArUco `SQPNP`, chuyển hệ tọa độ `FLU↔FRD`, cấu hình YAML, driver camera UVC/RTSP/CSI và MAVLink `LANDING_TARGET`) đã được tách sang gói độc lập **[`../precision_landing_core/`](file:///home/nxd/precision_landing_project_docs/precision_landing_core/README.md)**. Thư mục `precision_landing_sim/` chỉ chứa phần mô phỏng và nối vào core thông qua [gazebo_camera.py](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/adapters/gazebo_camera.py) và `tools/gui/sim_backends.py`.

## Tài liệu chính
- **Hướng dẫn sử dụng giao diện kiểm chứng (GUI 3 tab):** [GUI_USER_GUIDE.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/GUI_USER_GUIDE.md)
- **Hiệu ứng mặt đất & gió phản cánh quạt (A/B/C):** [GROUND_EFFECT_REPORT.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/GROUND_EFFECT_REPORT.md)
- **So sánh Dock cũ PLA vs Dock tối ưu PLA (`1.800 kg`, dock xéo):** [DOCK_COMPARISON_1P8KG_REPORT.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/DOCK_COMPARISON_1P8KG_REPORT.md)
- **Tổng hợp kết quả đầu ra:** [FINAL_OUTPUTS_SUMMARY.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/FINAL_OUTPUTS_SUMMARY.md)
- **Quá trình tính toán & thiết kế:** [DESIGN_AND_CALCULATION_PROCESS.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/DESIGN_AND_CALCULATION_PROCESS.md)
- **CAD bệ đáp tối ưu (AP214):** [landing_dock_optimized.STEP](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/cad/landing_dock_optimized.STEP)
- **Lộ trình tách module phần cứng thật (RPi + Pixhawk):** [TODO_HARDWARE_MODULES.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/TODO_HARDWARE_MODULES.md)

## Chạy nhanh
```bash
# Entry point chính
./precision_landing_sim/run_verification_gui.sh               # Mở GUI kiểm chứng 3 tab
./precision_landing_sim/run_sim.sh                            # World Gazebo tĩnh (bãi H + dock tối ưu)

# Launcher CLI demo & nhiệm vụ hợp nhất (scripts/)
./precision_landing_sim/scripts/run_demo_output1_aruco.sh       # Demo riêng Đầu ra 1 (ArUco 3 tầng + HUD)
./precision_landing_sim/scripts/run_demo_output2_dock_flight.sh # Demo riêng Đầu ra 2 (PTFE + Dashboard)
./precision_landing_sim/scripts/run_optimal_mission.sh          # Chạy hợp nhất đầy đủ Đầu ra 1 + 2
XB_GROUND_EFFECT=off ./precision_landing_sim/scripts/run_optimal_mission.sh
XB_GROUND_EFFECT=strong ./precision_landing_sim/scripts/run_optimal_mission.sh
```

## Cấu trúc thư mục
- `adapters/` — Cầu nối `GazeboCamera` (`BaseCamera`) sang gói dùng chung `../precision_landing_core/`.
- `run_verification_gui.sh`, `run_sim.sh` — 2 entry point chính.
- `scripts/` — 3 launcher CLI demo/mission (`run_demo_output1_aruco.sh`, `run_demo_output2_dock_flight.sh`, `run_optimal_mission.sh`).
- `plugins/` — Plugin C++17 (`rotor_ground_effect/`, `ambient_wind/`, `CMakeLists.txt`, `build/`).
- `models/` — `xb_drone/` (`1.800 kg` PROVISIONAL), `landing_dock_optimal/`, `landing_dock_baseline/`, `ADDING_VERSIONS.md`.
- `worlds/` — `precision_landing.sdf`.
- `tools/` — `gui/` (PyQt5 3 tab), `validation/` (kiểm thử & unit test plugin), `comparison/` (so sánh dock).
- `docs/` — Báo cáo kỹ thuật, `GUI_USER_GUIDE.md` và `figures/`.
- `cad/` — `landing_dock_optimized.STEP`.
- `tests/` — Kết quả JSON/CSV & ảnh chụp kiểm chứng (`mission/`, `ground_effect/`, `comparison_1p8kg/`, `gui_captures/`).

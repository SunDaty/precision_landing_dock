# Precision Landing Simulation (`precision_landing_sim`)

Mô phỏng hạ cánh chính xác cho quadrotor **`xb_drone`** trong **Gazebo Harmonic 8.15.0 + ArduPilot SITL**, tích hợp cả hệ thị giác **ArUco 7-tag 3-tầng (`DICT_ARUCO_MIP_36h12` + `SOLVEPNP_SQPNP`)** và **bệ đáp tối ưu phủ PTFE (`landing_dock_optimal`)**.

## Tài liệu chính
- **Tổng hợp kết quả đầu ra:** [FINAL_OUTPUTS_SUMMARY.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/FINAL_OUTPUTS_SUMMARY.md)
- **Quá trình tính toán & thiết kế:** [DESIGN_AND_CALCULATION_PROCESS.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/DESIGN_AND_CALCULATION_PROCESS.md)
- **CAD bệ đáp tối ưu (AP214):** [landing_dock_optimized.STEP](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/cad/landing_dock_optimized.STEP)
- **Lộ trình tách module cho phần cứng thật (RPi + Pixhawk):** [TODO_HARDWARE_MODULES.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/TODO_HARDWARE_MODULES.md)

## Chạy nhanh (Gazebo GUI + HUD)
```bash
./precision_landing_sim/run_sim.sh                    # World tĩnh (bãi H + dock tối ưu)
./precision_landing_sim/run_demo_output1_aruco.sh       # Demo riêng Đầu ra 1 (ArUco 3 tầng + HUD)
./precision_landing_sim/run_demo_output2_dock_flight.sh # Demo riêng Đầu ra 2 (PTFE + Dashboard)
./precision_landing_sim/run_optimal_mission.sh          # Chạy hợp nhất đầy đủ Đầu ra 1 + 2
```

## Cấu trúc thư mục
- `cad/landing_dock_optimized.STEP` — File CAD tối ưu bệ đáp (`86 mm / 42°`, loe `±X`, hốc gimbal `7 mm`, bệ góc `Z = 80.36 mm`).
- `docs/` — 2 báo cáo chính (`FINAL_OUTPUTS_SUMMARY.md`, `DESIGN_AND_CALCULATION_PROCESS.md`) và `figures/`.
- `models/` — `xb_drone/` và `landing_dock_optimal/`.
- `worlds/precision_landing.sdf` — File world mặc định duy nhất (bãi đáp chữ H `(0, 0)` → dock tối ưu `(3.0, 0)`).
- `tools/validation/` — 3 script chạy mô phỏng vòng kín (`run_demo_output1_aruco.py`, `run_demo_output2_dock_flight.py`, `run_optimal_h_to_dock_mission.py`).
- `tests/` — `world_overview.png`, báo cáo JSON & ảnh kiểm chứng (`mission/`).

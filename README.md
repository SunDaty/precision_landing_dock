# Precision Landing Dock — Real-Hardware Core & Gazebo Simulation

Repository được tách rõ thành **2 khối ngang hàng** để dùng chung thuật toán nhận diện ArUco 3 tầng (`SOLVEPNP_SQPNP`) và giao tiếp MAVLink `LANDING_TARGET` giữa **mô phỏng** và **drone thật (Pixhawk ArduPilot + máy tính nhúng Linux)**:

- **`precision_landing_core_cpp/`** — Mã nguồn **C++17 + Qt6/5 (`QUdpSocket`/`QTimer`) + OpenCV C++ 4.5.4+ (`SQPNP` / `MIP_36h12`) + MAVLink v2.0 C** theo kiến trúc NotebookLM (`ardupilot-precision-landing-XBDev`). Hỗ trợ nạp/Clone/Build/so sánh nhiều version ngay trên Tab 3 GUI và build `-DENABLE_GZ_CAMERA=OFF` (0 phụ thuộc Gazebo) cho phần cứng thật.
- **`precision_landing_core/`** — Mã nguồn Python độc lập (**0 phụ thuộc** Gazebo, `PyQt5`, `matplotlib`), dùng song song để đối chiếu thuật toán với bản C++.
- **`precision_landing_sim/`** — Môi trường mô phỏng **Gazebo Harmonic 8.15.0 + ArduPilot SITL + PyQt5 Verification GUI** (kết nối vào core qua `adapters/gazebo_camera.py`).

## Cấu trúc thư mục

```text
precision_landing_project_docs/
├── Drone.STEP                         # CAD drone gốc (chỉ đọc)
├── Be_dap_chinh_goc.STEP              # CAD bệ đáp gốc (chỉ đọc)
├── Be_dap_chinh_goc.SLDPRT            # SolidWorks part gốc (chỉ đọc)
├── precision_landing_core_cpp/        # MÃ NGUỒN C++17 / Qt / OpenCV C++ / MAVLink v2.0 C (độc lập 100%)
│   ├── config/                        # YAML camera/dock/runtime + ardupilot_precland.parm dùng riêng
│   ├── scripts/build_all.sh           # Build sim + ctest + standalone versions + kiểm tra --hardware
│   ├── cmake/, include/, src/, tests/ # Thư viện xb_precland_core (-DENABLE_GZ_CAMERA=ON|OFF)
│   └── versions/                      # Các version controller chuẩn hóa config/ include/ src/
│       ├── cpp_mpc_v1/                # Eigen3 Riccati-ADMM DOB-MPC (full_offboard @ 30 Hz)
│       └── cpp_precland_v1/           # Bridge OpenCV SQPNP -> LANDING_TARGET (precland_target)
├── precision_landing_core/            # MÃ NGUỒN PYTHON ĐỘC LẬP (0 phụ thuộc Gazebo/Qt)
│   ├── pyproject.toml
│   ├── requirements-onboard.txt
│   ├── config/                        # YAML camera/dock/runtime + ardupilot_precland.parm
│   ├── scripts/run_onboard_precland.sh
│   ├── src/precision_landing_core/    # transforms, vision, drivers/camera, flight, controller, apps
│   └── tests/                         # Unit test thuần phần mềm (pytest)
└── precision_landing_sim/             # CHỈ MÔ PHỎNG (Gazebo Harmonic + SITL + GUI)
    ├── adapters/gazebo_camera.py      # Cầu nối Gazebo -> BaseCamera của core
    ├── run_verification_gui.sh        # Entry point chính: GUI kiểm chứng 3 tab
    ├── run_sim.sh                     # Entry point chính: Gazebo world tĩnh
    ├── scripts/                       # Launcher CLI demo & nhiệm vụ hợp nhất
    ├── models/                        # xb_drone, landing_dock_optimal, landing_dock_baseline
    ├── worlds/                        # precision_landing.sdf
    ├── plugins/                       # Plugin C++17 (RotorGroundEffectPlugin, AmbientWindPlugin)
    ├── tools/                         # gui/, validation/, comparison/
    ├── docs/                          # Báo cáo kỹ thuật & GUI_USER_GUIDE.md
    ├── cad/                           # landing_dock_optimized.STEP
    └── tests/                         # Kết quả JSON/CSV & ảnh chụp kiểm chứng
```

## Chạy nhanh

```bash
# Chạy GUI kiểm chứng mô phỏng 3 tab
./precision_landing_sim/run_verification_gui.sh

# Chạy unit test thuần phần mềm của core (không cần Gazebo/Pixhawk)
python3 -m pytest -v precision_landing_core/tests

# Bench-test core ở chế độ --dry-run (không gửi MAVLink)
./precision_landing_core/scripts/run_onboard_precland.sh --source image --image <anh.png> --dry-run --max-frames 3
```

Xem chi tiết tại [STUDY_GUIDE_REAL_SYSTEM.md](file:///home/nxd/precision_landing_project_docs/STUDY_GUIDE_REAL_SYSTEM.md) *(giáo trình học code thực tế từng bước cho người mới)*, [precision_landing_core/README.md](file:///home/nxd/precision_landing_project_docs/precision_landing_core/README.md), [precision_landing_sim/README.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/README.md), và [GUI_USER_GUIDE.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/GUI_USER_GUIDE.md).

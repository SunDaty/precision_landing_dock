# `precision_landing_core_cpp` — Lõi C++17 / Qt / OpenCV C++ / MAVLink v2.0 C

Gói C++17 triển khai theo kiến trúc tham khảo từ NotebookLM (`ardupilot-precision-landing-XBDev`): **Qt6/Qt5** hướng sự kiện bất đồng bộ (`QUdpSocket`, `QTimer`), **OpenCV C++ 4.5.4+** (`solvePnP` `SQPNP` / `IPPE_SQUARE` + bảng bit chính xác `DICT_ARUCO_MIP_36h12`), **`yaml-cpp`**, và **MAVLink v2.0 C headers**.

Chạy được cho cả **mô phỏng Gazebo Harmonic** (`-DENABLE_GZ_CAMERA=ON`) lẫn **phần cứng thật** (**`-DENABLE_GZ_CAMERA=OFF`**, 0 phụ thuộc Gazebo).

## Build & Kiểm thử

```bash
# 1. Build trọn bộ (superbuild ENABLE_GZ_CAMERA=ON + ctest + standalone versions/*/build cho Tab 3 GUI)
./precision_landing_core_cpp/scripts/build_all.sh

# 2. Kiểm tra build phần cứng thật (ZERO thư viện libgz-*)
./precision_landing_core_cpp/scripts/build_all.sh --hardware

# 3. Bench-test ảnh tĩnh (không cần Gazebo/SITL)
./precision_landing_core_cpp/versions/cpp_precland_v1/build/xb_ctrl_precland_v1 \
  --camera-config precision_landing_core_cpp/config/camera_xb_2k.yaml \
  --dock-config precision_landing_core_cpp/config/dock_optimal_aruco.yaml \
  --landing-config precision_landing_core_cpp/config/landing_precland.yaml \
  --camera-source image --image <anh.png> --dry-run --max-frames 3
```

## Cấu trúc thư mục (độc lập 100%)
- `config/`: 4 file YAML/parm dùng chung cho test & bench-test (`camera_xb_2k.yaml`, `dock_optimal_aruco.yaml`, `landing_precland.yaml`, `ardupilot_precland.parm`).
- `scripts/build_all.sh`: script build hợp nhất (`sim` mặc định và `--hardware`).
- `include/xb_precland/`, `src/`, `tests/`: thư viện lõi `xb_precland_core` và unit test.
- `versions/`: mỗi controller được chuẩn hóa theo `config/`, `include/`, `src/`, `controller_meta.json`, `CMakeLists.txt`.

## Các phiên bản controller (`versions/`)
- **`cpp_precland_v1`** (`control_mode: precland_target`): Bridge OpenCV C++ `SQPNP` → `LANDING_TARGET` (`BODY_FRD`) vào chế độ `LAND` nguyên bản của ArduPilot.
- **`cpp_mpc_v1`** (`control_mode: full_offboard`): **Eigen3 Riccati-ADMM Linear DOB-MPC** (`30 Hz` `GUIDED` `SET_POSITION_TARGET_LOCAL_NED` `Vel+Accel+Yaw`, `type_mask = 0x0807`, `GUID_OPTIONS = 16`) + hợp nhất ArUco `SQPNP` với EKF3 + **LESO 3 trục** ước lượng nhiễu gió (`d_hat`) + hành lang nón phễu V + khóa Yaw `0°` + phục hồi 3 bước khi mất tag, tự chuyển `LAND` khi đã căn lọt rãnh sát đáy (`h ≤ 0.085 m`). Toàn bộ tham số tinh chỉnh nằm trong `versions/cpp_mpc_v1/config/mpc_params.yaml` (không cần build lại C++); hỗ trợ `--mpc-config <path>`, `--hud-gz-topic <topic>` và `--show-hud`.

## Ghi chú tương thích OpenCV 4.5.4 C++
- OpenCV 4.5.4 chưa có enum `DICT_ARUCO_MIP_36h12` (chỉ có từ 4.7+), nên lõi nhúng sẵn bảng bit chuẩn `include/xb_precland/mip_36h12_dict.hpp` khớp từng bit với Python OpenCV `5.0.0` và mô hình `landing_dock_optimal`. Trên OpenCV >= 4.7 tự động dùng enum gốc.
- Thư mục `config/` của bản C++ hiện **độc lập hoàn toàn** (không phụ thuộc đường dẫn cứng sang gói Python).

Xem thêm [versions/ADDING_CONTROLLERS.md](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/versions/ADDING_CONTROLLERS.md) để tạo thêm nhiều version so sánh trên Tab 3 GUI.

# Thêm & So sánh Nhiều Version Controller C++/Qt trong GUI

Mọi thư mục con trong `precision_landing_core_cpp/versions/` có file `controller_meta.json` sẽ tự động xuất hiện trong ô **`Mã nguồn bay:`** trên **Tab 3** của `Verification GUI`.

## Cách nhanh nhất (ngay trên GUI)
1. Mở `./precision_landing_sim/run_verification_gui.sh` → **Tab 3**.
2. Bấm **`+ Nạp / Clone`**:
   - **Nhân bản từ version có sẵn:** Sao chép `cpp_precland_v1` sang tên mới (vd: `cpp_v2_guided`), tự đổi target trong `CMakeLists.txt` và `controller_meta.json`.
   - **Import thư mục C++/CMake/Binary:** Nhập code từ repo ngoài (vd: `ardupilot-precision-landing-XBDev`).
3. Sửa mã nguồn C++ trong `precision_landing_core_cpp/versions/<ten_version>/src/main.cpp` (header đặt trong `include/`, tham số YAML đặt trong `config/`).
4. Bấm **`Build`** ngay trên GUI (chạy nền bằng `QThread`, hiện log lỗi nếu biên dịch hỏng).
5. Chọn version mới → bấm **`Start`** → so sánh trực tiếp trong bảng lịch sử 12 cột (`Controller`, `Seed`, `dx`, `dy`, `yaw f/max`, `tilt`, `t`) hoặc **`Xuất CSV`**.

## Hợp đồng CLI chuẩn (cho các version tự viết hoặc import)

GUI sẽ gọi binary với các cờ sau (và truyền `GZ_PARTITION` cách ly của Tab 3 qua môi trường):

```text
--camera-source gazebo
--gazebo-topic /gui/tab3_cam/image
--gazebo-partition <partition>
--mavlink-udp-port 14560
--camera-config /tmp/xb_gui_tab3/camera.yaml
--dock-config /tmp/xb_gui_tab3/dock.yaml
--landing-config /tmp/xb_gui_tab3/landing.yaml
```

*(SITL `-I 2` mở sẵn `SERIAL2` ở chế độ `udpclient:127.0.0.1:14560` với `SERIAL2_PROTOCOL=2`, `SERIAL2_BAUD=921` để controller C++/Qt `QUdpSocket` kết nối song song, không đụng kênh giám sát `SERIAL0` TCP `:5780` của GUI.)*

## Định dạng log chuẩn ra `stdout` (để GUI đếm telemetry live)

```text
[CTRL] frames=42 tgt=40 fp=0 ids=[0,5,6] reproj=0.38 frd=(+0.01,-0.02,1.10) status=sent
```

## 2 chế độ điều khiển (`control_mode` trong `controller_meta.json`)

- **`precland_target`** (mặc định, như `cpp_precland_v1`): GUI cất cánh lên `h_approach`, đợi controller gửi gói `LANDING_TARGET` đầu tiên rồi chuyển sang chế độ `LAND` nguyên bản của ArduPilot.
- **`full_offboard`** (như **`cpp_mpc_v1`** — `Eigen3` Riccati-ADMM DOB-MPC + OpenCV ArUco `SQPNP` @ 30 Hz): GUI cất cánh lên `h_approach`, cấu hình `GUID_OPTIONS=16`, `GUID_TIMEOUT=2.0`, `WP_YAW_BEHAVIOR=0`, `SR2_POSITION=50`, `SR2_EXTRA1=50`, khởi chạy binary C++ và **nhường toàn quyền MAVLink** trên cổng UDP `14560`.

## Tham số MPC không cần build lại (`cpp_mpc_v1`)
Chỉnh trực tiếp tại `precision_landing_core_cpp/versions/cpp_mpc_v1/config/mpc_params.yaml` (`Q/R`, `horizon_steps`, `omega_o_xy`, `v_xy_max`, `h_handoff_land_m`, `failsafe`) rồi bấm `Start` lại trên Tab 3 (hoặc truyền `--mpc-config <path>` / `--hud-gz-topic <topic>` / `--show-hud` khi chạy CLI).

## Auto-Test hàng loạt (mặc định 10 lượt)
```bash
./precision_landing_sim/scripts/run_controller_autotest.sh --controller cpp_mpc_v1,cpp_precland_v1 --trials 10 --wind-preset B4 --seed 42
```

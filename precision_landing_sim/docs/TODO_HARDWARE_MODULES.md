# Ghi chú Tiếp theo — Tách Module Độc lập cho Phần cứng Thật (Raspberry Pi + Pixhawk ArduPilot)

> [!IMPORTANT]
> **Trạng thái (30/12/2026):** Đã hoàn tất tách mã nguồn phần mềm độc lập sang **[`precision_landing_core/`](file:///home/nxd/precision_landing_project_docs/precision_landing_core/README.md)** (0 phụ thuộc Gazebo/Qt, gồm `config/*.yaml`, `ardupilot_precland.parm`, `transforms.py`, `vision/aruco_estimator.py`, `drivers/camera/*`, `flight/mavlink_client.py`, `controller/precland_bridge.py`, `apps/run_onboard_precland.py`, và unit test `pytest`). GUI Tab 2 & Tab 3 trong `precision_landing_sim/` đã gọi chung nhân từ `precision_landing_core/`.
> Phần còn lại bên dưới là các mục cần kiểm chứng khi đã **chốt phần cứng thật**.

> Tài liệu này lưu lại lộ trình tách code để làm ở phiên tiếp theo, giúp **tái sử dụng cùng một core code** cho cả mô phỏng Gazebo/SITL lẫn drone thật (**Pixhawk ArduPilot + Raspberry Pi**, đổi camera linh hoạt qua file YAML).

---

## 1. Mục tiêu
Tách hoàn toàn logic nhận diện ArUco, ước lượng pose 6-DoF và điều khiển hạ cánh khỏi `gz.transport13` / `arducopter` subprocess để:
- Chạy trực tiếp trên **Raspberry Pi 4/5** nối **Pixhawk (ArduPilot)** qua UART/USB.
- **Đổi camera** (SIYI A8 Mini RTSP, USB UVC, CSI Picamera2, hoặc Gazebo) chỉ bằng sửa config, **không sửa logic**.
- Giữ mô phỏng Gazebo như một **adapter cắm-rút** (`sim` vs `real`).

---

## 2. Kiến trúc Module Đề xuất (`precision_landing_core/`)

```text
precision_landing_core/
├── config/
│   ├── camera_profile.yaml     # source (rtsp/uvc/csi/gazebo), WxH, K, dist_coeffs, T_body_cam, fps, shutter_us, gimbal_mode
│   ├── dock_aruco.yaml         # DICT_ARUCO_MIP_36h12, tọa độ 7 tag (ID, x, y, z, black_side_m), minMarkerPerimeterRate=0.006
│   └── landing_params.yaml     # v_z=-0.25, v_xy<=0.25, h_cut=0.04, LAND_SPEED=25, ATC_ANGLE_MAX=20, link (serial/tcp)
├── drivers/camera/
│   ├── base.py                 # Interface BaseCamera.read() -> (timestamp_s, frame_bgr)
│   ├── opencv_camera.py        # USB UVC / RTSP (SIYI A8 Mini) có luồng grabber riêng tránh trễ buffer
│   ├── picamera2_driver.py     # Raspberry Pi CSI camera
│   └── gazebo_camera.py        # Adapter gz.transport13 (/xb_drone/camera/image)
├── vision/
│   └── aruco_estimator.py      # Thuần OpenCV + NumPy: DICT_ARUCO_MIP_36h12 + SUBPIX + SQPNP (+ bù góc gimbal/IMU)
├── flight/
│   └── mavlink_client.py       # Thuần pymavlink (/dev/ttyAMA0:921600, /dev/ttyACM0 hoặc tcp:127.0.0.1:5760)
├── controller/
│   └── landing_fsm.py          # FSM: IDLE -> ACQUIRE -> VISUAL_SERVO -> TERMINAL_DESCENT -> CUTOFF_SETTLE -> ABORT/FAILSAFE
└── apps/
    ├── run_onboard_rpi.py      # Entry chạy trên Raspberry Pi + Pixhawk (tùy chọn tắt HUD, ghi log nhẹ)
    └── run_sim_adapter.py      # Entry cắm vào Gazebo Harmonic + SITL
```

### Giao tiếp chuẩn giữa các tầng
- **`drivers/camera/*` → `vision/aruco_estimator.py`:** `(timestamp_s: float, frame_bgr: np.ndarray)`
- **`vision/aruco_estimator.py` → `controller/landing_fsm.py`:** `PoseEstimate(err_fwd, err_left, h_floor, yaw_err, detected_ids, reproj_px, timestamp_s)`
- **`controller/landing_fsm.py` → `flight/mavlink_client.py`:**
  - Gửi `LANDING_TARGET` (nếu dùng `PLND_ENABLED=1` gốc của ArduPilot), **hoặc**
  - Gửi `SET_POSITION_TARGET_LOCAL_NED` (vận tốc `(vn, ve, vd, yaw)`).
  - Đọc `ATTITUDE` và `RANGEFINDER` / `DISTANCE_SENSOR` từ Pixhawk.

---

## 3. Lưu ý Quan trọng Khi Chạy Thật trên Raspberry Pi + Pixhawk

1. **Hiệu năng trên Raspberry Pi 4/5:**
   - Phát hiện `detectMarkers` trên khung giảm tỷ lệ (hoặc ROI bám đuổi theo vị trí frame trước), sau đó tinh chỉnh góc `CORNER_REFINE_SUBPIX` trên ảnh gốc 2K để giữ tốc độ xử lý `≥ 15–30 Hz`.
2. **Cảm biến độ cao dự phòng ở `< 10 cm`:**
   - Nên gắn thêm **LiDAR 1D (TFmini-S / Benewake)** làm nguồn xác nhận độ cao dự phòng cho điểm ngắt `h_cut = 0.04 m`, tránh phụ thuộc tuyệt đối vào 1 tag micro `ID 0` (có thể mờ nét cận tiêu ở `1–3 cm`).
3. **Điều kiện an toàn cho `force-disarm` (`21196`) trên drone thật:**
   - Chỉ kích hoạt khi **đồng thời** thỏa mãn:
     - `|err_xy| ≤ 0.05 m`
     - `h_vision ≤ 0.05 m`
     - Xác nhận độ cao thấp từ LiDAR / barometer
     - Không có lệnh can thiệp (pilot override) từ tay điều khiển RC.
4. **Đổi camera & đồng bộ thời gian:**
   - Khi thay camera, chỉ cần hiệu chuẩn ChArUco (`K`, `dist_coeffs`, `T_body_cam`), cập nhật `camera_profile.yaml`, và dùng `timestamp_s` từng khung để bù trễ RTSP/UVC (`~60–180 ms`).
   - Nếu camera gắn gimbal ổn định 3 trục, cần đọc góc encoder gimbal thời gian thực để cập nhật `R_body_cam`.
5. **Tham khảo số liệu & cấu hình hiện tại:**
   - [FINAL_OUTPUTS_SUMMARY.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/FINAL_OUTPUTS_SUMMARY.md)
   - [DESIGN_AND_CALCULATION_PROCESS.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/DESIGN_AND_CALCULATION_PROCESS.md)

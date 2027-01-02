# `precision_landing_core` — Mã nguồn chạy thực tế (Companion Computer + Pixhawk)

Gói Python độc lập, **không phụ thuộc** vào Gazebo Harmonic (`gz.*`), `PyQt5`, `matplotlib`, hay thư mục mô phỏng `precision_landing_sim/`. Có thể chép trực tiếp thư mục này sang máy tính nhúng Linux (**Raspberry Pi / Jetson / Mini PC**) nối với **Pixhawk (ArduPilot)** để thực hiện **Precision Landing nguyên bản** (`LAND` + `PLND_TYPE=1` MAVLink `LANDING_TARGET`).

## 1. Cấu trúc thư mục

```text
precision_landing_core/
├── pyproject.toml
├── requirements-onboard.txt
├── config/
│   ├── camera_xb_2k.yaml          # Nội/ngoại tham số camera (PROVISIONAL)
│   ├── dock_optimal_aruco.yaml    # 7 tag 3 tầng DICT_ARUCO_MIP_36h12
│   ├── landing_precland.yaml      # Cổng MAVLink, tần số gửi, ngưỡng an toàn
│   └── ardupilot_precland.parm    # Tham số nạp vào Pixhawk (PLND_*, LAND_*)
├── scripts/
│   └── run_onboard_precland.sh    # Launcher CLI chạy trực tiếp không cần cài
├── src/precision_landing_core/
│   ├── transforms.py              # FLU <-> FRD <-> ENU <-> NED, LANDING_TARGET
│   ├── config_loader.py           # Đọc & kiểm tra YAML
│   ├── vision/                    # ArucoPoseEstimator (SQPNP) + HUD tùy chọn
│   ├── drivers/camera/            # BaseCamera, OpenCVCamera (UVC/RTSP), StaticImageCamera, PiCamera2Driver
│   ├── flight/                    # MavlinkClient (UART/USB/UDP/TCP)
│   ├── controller/                # BaseLandingController + PrecLandBridge (+ chỗ cắm GUIDED sau này)
│   └── apps/run_onboard_precland.py
└── tests/                         # Unit test thuần phần mềm (chạy pytest không cần Gazebo)
```

## 2. Cài đặt nhanh trên máy tính nhúng Linux

```bash
pip install -r precision_landing_core/requirements-onboard.txt
# Hoặc cài editable kèm lệnh CLI `xb-precland`:
pip install -e ./precision_landing_core
```

*(Trên Raspberry Pi OS dùng camera CSI, cài thêm `sudo apt install -y python3-picamera2`. Khi cần xem `--hud`, thay `opencv-python-headless` bằng `opencv-python`.)*

## 3. Chạy thử & triển khai

```bash
# 1. Unit test thuần phần mềm (không cần Gazebo / Pixhawk)
python3 -m pytest -v precision_landing_core/tests

# 2. Bench-test với ảnh tĩnh (chế độ --dry-run không gửi MAVLink)
./precision_landing_core/scripts/run_onboard_precland.sh --source image --image dock_test.png --dry-run --max-frames 3

# 3. Camera USB UVC + Pixhawk qua USB
./precision_landing_core/scripts/run_onboard_precland.sh --source uvc --device 0 --mavlink /dev/ttyACM0 --baud 115200

# 4. Camera RTSP (vd: SIYI) + Pixhawk qua UART TELEM
./precision_landing_core/scripts/run_onboard_precland.sh --source rtsp --rtsp-url rtsp://192.168.144.25:8554/main.264 --mavlink /dev/ttyAMA0 --baud 921600

# 5. Camera CSI trên Raspberry Pi
./precision_landing_core/scripts/run_onboard_precland.sh --source csi --mavlink /dev/ttyAMA0 --baud 921600
```

## 4. Checklist an toàn trước khi bay thật

1. **Hiệu chuẩn camera thực tế:** Đo `fx, fy, cx, cy, dist_coeffs` bằng bảng ChArUco và đo lại `position_m`, `R_body_to_cam` trong `config/camera_xb_2k.yaml` (hiện đang là **`PROVISIONAL`** theo mô phỏng).
2. **Nạp tham số ArduPilot:** Nạp `config/ardupilot_precland.parm` qua Mission Planner/QGC, cấu hình `SERIALx_PROTOCOL=2`, `SERIALx_BAUD=921`, rồi **khởi động lại Pixhawk** (`AC_PrecLand::init()` chỉ đọc `PLND_ENABLED` và `PLND_TYPE` lúc boot).
3. **Bench-test khi chưa lắp cánh:** Cắm Pixhawk (disarmed), di chuyển bảng ArUco dưới camera, xác nhận `LANDING_TARGET` cập nhật mượt không nhảy dấu (`angle_x`, `angle_y`, `distance`).
4. **Cơ chế dự phòng an toàn:** Mặc định giữ `safety.enable_active_cutoff: false` cho đến khi có LiDAR 1D và hoàn tất kiểm chứng thực tế; cấu hình kênh công tắc RC tạm dừng gửi (`rc_override_channel: 7`) để phi công giành lại quyền bất cứ lúc nào.

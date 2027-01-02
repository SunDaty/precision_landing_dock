# Hướng dẫn Học Code Hệ thống Thực tế — Precision Landing (`STUDY_GUIDE_REAL_SYSTEM.md`)

Tài liệu này được viết riêng cho người **chưa vững nền tảng lập trình**, giúp bạn đọc hiểu **đúng trình tự code chạy** trên drone thật (`precision_landing_core/` bằng **Python** và `precision_landing_core_cpp/` bằng **C++17 / Qt6 / OpenCV C++**), nắm chắc:
- Nguyên lý hoạt động và cấu trúc toàn hệ thống
- Ý nghĩa từng file, từng hàm và từng tham số (YAML + ArduPilot `PLND_*`)
- 12 lỗi thực tế hay gặp nhất và cách tự chẩn đoán / xử lý

> [!TIP]
> Trong các file code chính, mình đã gắn sẵn nhãn **`[BƯỚC 2]` → `[BƯỚC 7]`** bằng tiếng Việt khớp với tài liệu này. Bạn chỉ cần mở song song file `.md` này và từng file code theo đúng thứ tự là theo dõi được toàn bộ luồng dữ liệu.

---

## Phần 0 — Khởi động nhanh cho người mới lập trình (Đọc trước 5 phút)

Nếu mới làm quen với code, bạn chỉ cần nắm **9 khái niệm** xuất hiện xuyên suốt dự án:

| Khái niệm | Ví dụ đời thường | Xuất hiện ở đâu trong dự án |
| --- | --- | --- |
| **File cấu hình (`YAML`, `.parm`)** | Tờ phiếu thông số gắn bên ngoài máy móc (chỉnh không cần viết lại code). | `camera_xb_2k.yaml`, `dock_optimal_aruco.yaml`, `landing_precland.yaml`, `ardupilot_precland.parm` |
| **`dataclass` (Python) / `struct` (C++)** | Một "hộp đựng hồ sơ" gom các biến có liên quan lại với nhau (ví dụ: `width`, `height`, `fps` của camera). | `CameraConfig`, `ArucoEstimate`, `VehicleState`, `LandingTargetMeasurement` |
| **`class` / `object`** | `class` là bản thiết kế; `object` là một "nhân viên" cụ thể được tạo ra từ bản thiết kế đó để làm việc. | `ArucoPoseEstimator` (chuyên gia đọc ArUco), `MavlinkClient` (nhân viên liên lạc Pixhawk) |
| **`function` / `method` (hàm)** | Một "công đoạn" nhận dữ liệu đầu vào → xử lý → trả về kết quả đầu ra. | `estimate(frame)` nhận ảnh → trả về vị trí 3D của drone so với dock |
| **`pipeline` / `loop` (vòng lặp chính)** | Dây chuyền lặp đi lặp lại ~15 lần/giây: lấy ảnh → tính vị trí → kiểm tra an toàn → gửi Pixhawk. | `while not stop:` (Python) và `QTimer` (C++/Qt) |
| **`NumPy array` (Python) / `cv::Mat` (C++)** | Ma trận / bảng số dùng để chứa ảnh (pixel) và ma trận xoay 3×3. | Khung hình `frame`, ma trận nội tại camera `K`, ma trận quay `R_body_to_cam` |
| **`thread` + `mutex`** | Cho một "phụ việc" chạy ngầm chuyên đọc ảnh mới nhất; `mutex` là ổ khóa tránh 2 người đọc/ghi ảnh cùng lúc gây lỗi. | `grabLoop()` trong `opencv_camera_source.cpp` |
| **`QTimer` / `QUdpSocket` (Qt)** | `QTimer` = đồng hồ báo thức cứ mỗi ~66 ms gọi hàm xử lý 1 lần; `QUdpSocket` = hộp thư mạng UDP nhận/gửi gói MAVLink. | `mavlink_udp_client.cpp`, `versions/cpp_precland_v1/src/main.cpp` |
| **Cờ dòng lệnh (CLI flags)** | Tùy chọn gõ kèm khi chạy chương trình để đổi nguồn camera hoặc bật chế độ chạy thử không gửi lệnh. | `--source image`, `--dry-run`, `--max-frames 3`, `--mavlink /dev/ttyAMA0` |

### Hai phiên bản code thực tế trong repo

Dự án tách hẳn **mã nguồn bay thật** khỏi thư mục mô phỏng `precision_landing_sim/`. Cả 2 phiên bản đều **không phụ thuộc Gazebo** và **dùng chung bộ file YAML** trong `precision_landing_core/config/`:

| Tiêu chí | `precision_landing_core/` (Python) | `precision_landing_core_cpp/` (C++17 / Qt6 / OpenCV C++) |
| --- | --- | --- |
| **Ưu điểm** | Rất dễ đọc, dễ thử nghiệm nhanh trên bàn và hiểu thuật toán. | Tốc độ cao, ít tốn CPU/RAM, phù hợp máy tính nhúng (Raspberry Pi / Jetson) và so sánh nhiều version trên GUI Tab 3. |
| **Giao tiếp Pixhawk** | `pymavlink` (UART `/dev/ttyAMA0`, USB `/dev/ttyACM0`, TCP/UDP SITL). | `QUdpSocket` + MAVLink v2 C headers (`mavlink_udp_client.cpp`). |
| **Thư viện OpenCV** | OpenCV Python (`cv2.aruco.ArucoDetector`). | OpenCV C++ (hỗ trợ cả bản 4.5.4 trên Ubuntu 22.04 lẫn bản >= 4.7). |
| **Tệp thực thi chính** | `scripts/run_onboard_precland.sh` → `run_onboard_precland.py` | `versions/cpp_precland_v1/src/main.cpp` (build ra `xb_ctrl_precland_v1`) |

> [!NOTE]
> Bạn nên đọc **Python trước** để nắm ý tưởng từng bước cho nhẹ đầu, rồi đối chiếu sang **C++** ngay cùng bước đó — logic toán học và 6 cổng an toàn của 2 bản giống hệt nhau!

---

## Phần 1 — Nguyên lý tổng thể & Luồng chạy thực tế

### 1.1. Sơ đồ luồng dữ liệu từ Camera đến Pixhawk

```mermaid
flowchart TD
    CFG["Bước 1 & 2: 4 file YAML / .parm<br/>(Camera, 7 tag ArUco, Ngưỡng an toàn, PLND_*)"] --> INIT["Khởi tạo Estimator + Camera + MAVLink"]
    CAM["Bước 5: Camera 2K hướng xuống<br/>(USB UVC / RTSP / CSI / Ảnh tĩnh)"] --> LOOP["Bước 7: Vòng lặp chính (~15 Hz)"]
    INIT --> LOOP
    LOOP --> EST["Bước 4: ArucoPoseEstimator<br/>Xám hóa -> detectMarkers -> Lọc ID lạ -> SOLVEPNP_SQPNP"]
    EST --> TR["Bước 3: Chuyển hệ trục tọa độ<br/>OpenCV Camera -> Body FLU -> Body FRD (angle_x, angle_y, dist)"]
    TR --> GATE["Bước 7: 6 Cổng An Toàn<br/>(pnp_ok, reproj, z_frd, range, LAND/RC ch7, rate_limit)"]
    GATE -- "Chặn (gửi lý do lên log)" --> LOG["In log trạng thái [F=...] / [CTRL]"]
    GATE -- "Hợp lệ & không --dry-run" --> MAV["Bước 6: Gửi MAVLink v2 LANDING_TARGET<br/>(MAV_FRAME_BODY_FRD=12, position_valid=1)"]
    MAV --> FC["Pixhawk / ArduPilot (chế độ LAND)<br/>AC_PrecLand_MAVLink + Bộ lọc Kalman lái về tâm dock"]
```

### 1.2. Bắt tay giữa Máy tính nhúng (Companion) và Pixhawk

```mermaid
sequenceDiagram
    participant CC as Máy tính nhúng (sysid=245)
    participant FC as Pixhawk / ArduPilot (LAND)
    FC->>CC: HEARTBEAT (mode, armed, sysid/compid)
    CC-->>FC: HEARTBEAT (1 Hz, MAV_TYPE_ONBOARD_CONTROLLER)
    FC->>CC: ATTITUDE, GLOBAL_POSITION_INT, RC_CHANNELS (ch7)
    loop Mỗi khung hình hợp lệ (~15 Hz)
        Note over CC: Đọc ảnh -> ArUco SQPNP -> 6 Cổng an toàn
        CC->>FC: LANDING_TARGET (angle_x, angle_y, dist, x/y/z FRD)
        Note over FC: EKF/Kalman kết hợp IMU + mục tiêu -> Lái drone về giữa rãnh
    end
```

### 1.3. Bản đồ học 7 bước theo đúng trình tự code chạy

| Thứ tự | Nội dung cần nắm | File cấu hình / Python (`precision_landing_core/`) | File C++17 / Qt6 (`precision_landing_core_cpp/`) |
| :---: | --- | --- | --- |
| **Bước 1** | **4 file thông số gốc** (không chứa logic) | [camera_xb_2k.yaml](file:///home/nxd/precision_landing_project_docs/precision_landing_core/config/camera_xb_2k.yaml), [dock_optimal_aruco.yaml](file:///home/nxd/precision_landing_project_docs/precision_landing_core/config/dock_optimal_aruco.yaml), [landing_precland.yaml](file:///home/nxd/precision_landing_project_docs/precision_landing_core/config/landing_precland.yaml), [ardupilot_precland.parm](file:///home/nxd/precision_landing_project_docs/precision_landing_core/config/ardupilot_precland.parm) | *(Dùng chung 4 file bên trái)* |
| **Bước 2** | **Đọc YAML vào biến trong code** | [config_loader.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/config_loader.py) | [config_types.cpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/src/config_types.cpp) |
| **Bước 3** | **Toán đổi hệ trục (FLU → FRD)** | [transforms.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/transforms.py) | [transforms.hpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/include/xb_precland/transforms.hpp) |
| **Bước 4** | **Nhận diện ArUco & giải 3D (SQPNP)** | [aruco_estimator.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/vision/aruco_estimator.py) | [aruco_estimator.cpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/src/aruco_estimator.cpp) |
| **Bước 5** | **Driver đọc ảnh Camera chống trễ** | [opencv_camera.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/drivers/camera/opencv_camera.py) | [opencv_camera_source.cpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/src/opencv_camera_source.cpp) |
| **Bước 6** | **Gửi / nhận MAVLink v2 với Pixhawk** | [mavlink_client.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/flight/mavlink_client.py) | [mavlink_udp_client.cpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/src/mavlink_udp_client.cpp) |
| **Bước 7** | **6 Cổng an toàn & Vòng lặp chính** | [precland_bridge.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/controller/precland_bridge.py) + [run_onboard_precland.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/apps/run_onboard_precland.py) | [main.cpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/versions/cpp_precland_v1/src/main.cpp) |

---

## Phần 2 — Giải thích chi tiết từng bước (Bước 1 → Bước 7)

### Bước 1 — 4 file cấu hình (Toàn bộ "sự thật vật lý" của hệ thống)

Thay vì giấu con số ở khắp nơi trong code, dự án tách ra 4 file cấu hình riêng:

1. **[camera_xb_2k.yaml](file:///home/nxd/precision_landing_project_docs/precision_landing_core/config/camera_xb_2k.yaml)** — *"Mắt của drone là camera gì và gắn ở đâu?"*
   - **Nội tại (`intrinsics`):** `fx, fy` (tiêu cự theo pixel), `cx, cy` (tâm ảnh), `dist_coeffs` (hệ số méo ống kính). Hiện đang đánh dấu **`provisional: true`** (tạm lấy theo mô hình lỗ kim `hfov = 80°`, **bắt buộc calib bằng bảng ChArUco trước khi bay thật**).
   - **Ngoại tại (`extrinsics_body_flu`):** camera nằm cách tâm drone (`base_link`) một đoạn **`position_m: [0.12261, 0.00090, 0.01128]`** (tức lệch **12.26 cm về phía trước** mũi drone!). Ma trận quay `R_body_to_cam` mô tả việc camera **chúc thẳng xuống đất** (`-Z_flu`).
2. **[dock_optimal_aruco.yaml](file:///home/nxd/precision_landing_project_docs/precision_landing_core/config/dock_optimal_aruco.yaml)** — *"Trên bệ đáp dán những thẻ ArUco nào?"*
   - Từ điển: `DICT_ARUCO_MIP_36h12` (36 bit dữ liệu, chống nhận nhầm cực tốt).
   - **Thiết kế 3 tầng (7 thẻ) không đồng phẳng** để dùng được từ lúc bay cao `> 3 m` tới khi gần chạm sàn `4 cm`:
     - **Tầng 1 (`tier1_corner`, ID `1, 2, 3, 4`):** 4 thẻ to ở 4 góc bệ đáp (`Z = 0.08056 m`, cạnh đen **`0.120 m`**) → nhìn rõ từ trên cao.
     - **Tầng 2 (`tier2_slot_med`, ID `5, 6`):** 2 thẻ vừa nằm trong rãnh hạ cánh (`Z = 0.00520 m`, cạnh đen **`0.042 m`** và **`0.024 m`**) → dùng ở tầm trung `~0.35–1.5 m`.
     - **Tầng 3 (`tier3_micro`, ID `0`):** 1 thẻ nhỏ nằm đúng trục dưới camera (`Z = 0.00520 m`, cạnh đen **`0.012 m`**) → dùng ở sát đáy `< 0.35 m`.
   - **Lưu ý sống còn:** `black_side_m` là kích thước **CHỈ PHẦN VIỀN ĐEN** (không tính viền trắng `quiet zone` bên ngoài). Đo sai `10%` thì khoảng cách/độ cao PnP cũng sai `10%`!
3. **[landing_precland.yaml](file:///home/nxd/precision_landing_project_docs/precision_landing_core/config/landing_precland.yaml)** — *"Cổng nối Pixhawk và ngưỡng an toàn nào được áp dụng?"*
   - `connection: "/dev/ttyAMA0"`, `baud: 921600`, `target_rate_hz: 15.0`.
   - Ngưỡng bảo vệ: `max_reproj_px: 4.5`, `min_range_m: 0.02`, `max_range_m: 8.0`, công tắc tạm dừng an toàn `rc_override_channel: 7` (`>= 1700 µs`).
   - `enable_active_cutoff: false` — **luôn giữ tắt** cho tới khi có LiDAR 1D đo cao sát sàn và thử nghiệm mặt đất xong.
4. **[ardupilot_precland.parm](file:///home/nxd/precision_landing_project_docs/precision_landing_core/config/ardupilot_precland.parm)** — *"Thông số nạp vào Pixhawk (Mission Planner / QGroundControl)"*
   - **`PLND_ENABLED = 1`**, **`PLND_TYPE = 1`** (nhận mục tiêu qua MAVLink `LANDING_TARGET`).
   - **QUAN TRỌNG:** `AC_PrecLand::init()` của ArduPilot chỉ đọc `PLND_ENABLED` và `PLND_TYPE` lúc **mới bật nguồn**, nên đổi xong **bắt buộc phải reboot Pixhawk**!

---

### Bước 2 — Nạp cấu hình từ YAML vào bộ nhớ

- Python: [config_loader.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/config_loader.py#L1-L222)
- C++: [config_types.cpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/src/config_types.cpp)

Khi chương trình khởi động, 3 hàm `load_camera_config`, `load_dock_config`, `load_landing_config` đọc text từ YAML rồi đóng gói thành `CameraConfig`, `DockArucoConfig`, `LandingRuntimeConfig`:
- Nếu file `camera_xb_2k.yaml` để `fx: 0`, code tự tính tiêu cự gần đúng theo góc mở ngang:
  $$f_x = \frac{W / 2}{\tan(\mathrm{HFOV} / 2)}$$
- Nếu `dock_optimal_aruco.yaml` không khai báo thẻ nào (`not tags`), code báo lỗi dừng ngay thay vì bay mù.

---

### Bước 3 — Toán học hệ trục tọa độ (`FLU` ↔ `FRD` ↔ `OpenCV`)

- Python: [transforms.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/transforms.py#L1-L91)
- C++: [transforms.hpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/include/xb_precland/transforms.hpp#L1-L50)

Đây là chỗ **người mới hay bị nhầm dấu nhất** (khiến drone bay lệch ngược ra xa thay vì bay vào dock!). Hãy ghi nhớ bảng 3 hệ trục chuẩn:

| Hệ trục | Trục X | Trục Y | Trục Z | Ai sử dụng? |
| --- | --- | --- | --- | --- |
| **OpenCV Camera** | Sang **phải** ảnh | Xuống **dưới** ảnh | Đi **thẳng ra ngoài** ống kính (xuống đất) | Hàm `cv2.solvePnP()` |
| **Body FLU** | Về **trước** mũi drone (`Forward`) | Sang **trái** (`Left`) | Lên **trên** (`Up`) | CAD, Gazebo, code nội bộ của mình |
| **Body FRD** | Về **trước** mũi drone (`Forward`) | Sang **phải** (`Right`) | Xuống **dưới** (`Down`) | **ArduPilot / MAVLink `LANDING_TARGET`** |

Công thức đổi từ **FLU → FRD** rất đơn giản (chỉ đổi dấu trục Y và Z):
$$(x_{\text{FRD}},\, y_{\text{FRD}},\, z_{\text{FRD}}) = (x_{\text{FLU}},\, -y_{\text{FLU}},\, -z_{\text{FLU}})$$

Và hai góc lệch mà ArduPilot cần trong `LANDING_TARGET`:
$$\text{angle\_x} = \operatorname{atan2}(y_{\text{FRD}},\, z_{\text{FRD}}), \qquad \text{angle\_y} = -\operatorname{atan2}(x_{\text{FRD}},\, z_{\text{FRD}})$$

> [!IMPORTANT]
> **Tự kiểm tra dấu bằng tay:**
> - Nếu bệ đáp nằm **bên phải** drone (`y_FRD > 0`), thì `angle_x > 0` → Pixhawk biết phải **nghiêng phải** để bay tới bệ đáp.
> - Nếu bệ đáp nằm **phía trước** mũi drone (`x_FRD > 0`), thì `angle_y < 0` → đúng quy ước `AC_PrecLand_MAVLink` (nhìn từ dưới thân drone).
> - Nếu `z_FRD <= 0.01 m` (bệ đáp không nằm dưới drone → lỗi giải PnP lật ngược), hàm `flu_to_landing_target_frd()` trả về `None` / `std::nullopt` để chặn ngay!

---

### Bước 4 — Nhận diện ArUco & giải tọa độ 3D (`SOLVEPNP_SQPNP`)

- Python: [aruco_estimator.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/vision/aruco_estimator.py#L1-L190)
- C++: [aruco_estimator.cpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/src/aruco_estimator.cpp#L1-L242)

Bên trong hàm `estimate()` diễn ra **7 bước con** rõ ràng:

1. **Chuyển sang ảnh xám (Grayscale):** ArUco chỉ dựa vào tương phản đen-trắng nên ảnh xám nhẹ hơn ảnh màu 3 lần (`is_rgb` phải đúng để không bị tráo kênh màu).
2. **Dò tìm ô vuông ArUco (`detectMarkers`):** tìm các tứ giác đen, giải mã ID theo từ điển `DICT_ARUCO_MIP_36h12`, rồi tinh chỉnh 4 góc đến mức dưới pixel (*sub-pixel*).
   - *Lưu ý riêng cho C++ trên Ubuntu 22.04 (OpenCV 4.5.4):* bản OpenCV 4.5.4 thiếu enum `DICT_ARUCO_MIP_36h12` nên dự án nhúng thẳng bảng bit chuẩn tại [mip_36h12_dict.hpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/include/xb_precland/mip_36h12_dict.hpp), và tự chuyển sang `CORNER_REFINE_APRILTAG` để nhận đủ 7/7 thẻ (vì `SUBPIX` của 4.5.4 dễ bỏ sót các thẻ lớn).
3. **Lọc ID hợp lệ vs nhận nhầm (`false_positive_ids`):** chỉ giữ các ID có khai báo trong `dock_optimal_aruco.yaml` (`0..6`). ID lạ được đếm vào `false_positive_ids` để đánh giá độ sạch của ảnh.
4. **Ghép cặp điểm 3D–2D:** mỗi thẻ hợp lệ cho 4 góc 3D đã biết (`tag_corners_dock`: TL→TR→BR→BL trong hệ dock FLU) và 4 góc 2D trên ảnh (pixel). Nhiều thẻ nhìn thấy cùng lúc (đặc biệt các thẻ ở độ cao khác nhau `Z = 0.08056 m` và `Z = 0.00520 m`) giúp lời giải 3D cực kỳ vững chắc!
5. **Giải bài toán PnP (`cv2.solvePnP`):**
   - Ưu tiên **`SOLVEPNP_SQPNP`** — tìm nghiệm toàn cục tốt nhất và rất ổn định cho tập điểm không đồng phẳng.
   - Nếu `SQPNP` thất bại hoặc ra `tvec_z <= 0` (vật ở sau lưng camera): Python chuyển sang **`ITERATIVE`** trên thẻ to nhất; C++ ưu tiên **`IPPE_SQUARE`** (tối ưu cho 1 thẻ vuông phẳng) rồi mới tới `ITERATIVE`.
6. **Tính sai số chiếu ngược (`reproj_px`):** chiếu ngược các góc 3D về ảnh bằng `projectPoints()` rồi đo khoảng cách pixel trung bình so với góc thật. **Số này càng nhỏ càng tin cậy** (mô phỏng sạch: `~0.3–0.5 px`; ngoài đời tốt: `< 1.5–2.0 px`; ngưỡng chặn an toàn: `4.5 px`).
7. **Đổi từ hệ Camera về hệ Thân drone (`p_dock_floor_in_body_flu`):**
   - Có `R_cd, tvec` (tâm dock trong hệ camera) → cộng thêm đoạn lệch gắn camera **`p_cam_in_body`** (`12.26 cm`!) → được vị trí **tâm sàn dock** (điểm `Z = 0.012 m`) tính từ **tâm drone**!

---

### Bước 5 — Driver đọc ảnh Camera (Chống trễ khung hình)

- Python: [opencv_camera.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/drivers/camera/opencv_camera.py)
- C++: [opencv_camera_source.cpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/src/opencv_camera_source.cpp#L1-L167)

Nếu camera xuất 30 FPS mà thuật toán xử lý 15 FPS, bộ đệm mặc định của OpenCV/USB có thể tích trữ 4–5 ảnh cũ → drone luôn "nhìn quá khứ" từ `0.3–0.5 s` trước và **lắc qua lắc lại (dao động)** khi hạ cánh!
Code xử lý vấn đề này bằng 2 kỹ thuật:
- Đặt **`cv::CAP_PROP_BUFFERSIZE = 1`** (không cho xếp hàng ảnh cũ).
- Chạy một **luồng nền (`grabLoop` + `std::mutex`)** liên tục hút ảnh mới nhất và ghi đè lên `latest_`, để vòng lặp điều khiển lúc nào cũng lấy **ảnh mới tinh**.
- Ngoài ra còn có `StaticImageCameraSource` (đọc 1 file ảnh tĩnh để test trên bàn) và `GzTransportCameraSource` (chỉ bật khi compile mô phỏng `-DENABLE_GZ_CAMERA=ON`).

---

### Bước 6 — Giao tiếp MAVLink v2 với Pixhawk

- Python: [mavlink_client.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/flight/mavlink_client.py#L1-L164)
- C++: [mavlink_udp_client.cpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/src/mavlink_udp_client.cpp#L1-L241)

Có **2 chiều dữ liệu**:
1. **Nhận từ Pixhawk (Telemetry):**
   - `HEARTBEAT`: biết `sysid`, `compid`, drone đang ở mode nào (`LAND` hay `GUIDED`...), đã `armed` chưa.
     - **Mẹo cực quan trọng:** Phải lọc `autopilot != MAV_AUTOPILOT_INVALID && type != MAV_TYPE_GCS` để không nhận nhầm nhịp tim của phần mềm trạm mặt đất (Mission Planner/QGC) hoặc của chính máy tính nhúng khác!
   - `ATTITUDE`: góc nghiêng Roll/Pitch/Yaw.
   - `GLOBAL_POSITION_INT`: độ cao tương đối `rel_alt_m` (chia `1000` để đổi từ `mm` → `m`).
   - `RC_CHANNELS`: đọc kênh **`ch7`** để phi công có công tắc tạm dừng gửi mục tiêu ngay lập tức.
   - `RANGEFINDER` / `DISTANCE_SENSOR` (Python): đọc LiDAR 1D đo cao sát sàn (nếu gắn).
2. **Gửi lên Pixhawk:**
   - **`HEARTBEAT` 1 Hz** (`MAV_TYPE_ONBOARD_CONTROLLER`): báo cho Pixhawk biết máy tính nhúng vẫn sống.
   - **`LANDING_TARGET`** (`MAV_FRAME_BODY_FRD`, `LANDING_TARGET_TYPE_VISION_FIDUCIAL`, `position_valid = 1`): gửi cả **góc lệch (`angle_x`, `angle_y`)**, **khoảng cách (`distance_m`)**, và **tọa độ 3D (`x, y, z` FRD)**.

---

### Bước 7 — 6 Cổng An Toàn & Vòng lặp chính

- Python: [precland_bridge.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/controller/precland_bridge.py#L1-L162) + [run_onboard_precland.py](file:///home/nxd/precision_landing_project_docs/precision_landing_core/src/precision_landing_core/apps/run_onboard_precland.py#L1-L200)
- C++: [main.cpp](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/versions/cpp_precland_v1/src/main.cpp#L1-L257)

Trước khi **bất kỳ gói `LANDING_TARGET` nào** được phép rời khỏi máy tính nhúng lên Pixhawk, nó phải đi qua **6 cổng an toàn** nối tiếp nhau. Nếu trượt bất kỳ cổng nào, gói tin bị chặn lại và in rõ lý do (`status=...`):

| Cổng | Điều kiện kiểm tra | Lý do báo ra log (`reason` / `status`) | Mục đích bảo vệ |
| :---: | --- | --- | --- |
| **1** | `pnp_ok` là `True` | `no_target` | Không tìm thấy thẻ hoặc PnP không hội tụ → không gửi dữ liệu rác. |
| **2** | `reproj_px <= max_reproj_px` (`4.5 px`) | `high_reproj` | Ảnh mờ, rung mạnh, hoặc sai góc thẻ → chặn tránh kéo drone bay bậy. |
| **3** | `flu_to_landing_target_frd(...)` hợp lệ (`z_FRD > min_range_m`) | `invalid_frd_z` | Chặn nghiệm PnP bị lật ngược lên trời. |
| **4** | `min_range_m <= dist <= max_range_m` (`0.02–8.0 m`) | `out_of_range` | Chặn khoảng cách phi lý (nhiễu quá xa hoặc quá sát cảm biến). |
| **5** | Mode `LAND` (nếu bật) & `RC ch7 < 1700` | `mode_gate` / `rc_override` | Cho phép phi công gạt công tắc tay cầm giành lại quyền ngay lập tức. |
| **6** | Chưa quá tần số `target_rate_hz` (`15 Hz`) | `rate_limited` | Tránh làm ngập đường truyền UART/MAVLink (Python có kiểm tra tường minh; C++ điều tiết bằng chu kỳ `QTimer`). |

*(Ngoài ra ở chế độ `--dry-run`, code chạy đầy đủ các cổng trên nhưng in `status=dry_run` và không gửi gì qua MAVLink; ở bản C++ nếu chưa thấy heartbeat từ Pixhawk sẽ in `status=wait_heartbeat`.)*

### Cách đọc 1 dòng log thực tế trên Terminal

```text
[F=1] ids=[0, 1, 2, 3, 4, 5, 6] [SQPNP] reproj=0.47px FRD=(-0.038,-0.023,1.000)m ang=(-0.023,+0.038)rad status=dry_run sent=0
```
- `[F=1]`: đã xử lý khung hình thứ 1.
- `ids=[0..6]`: nhận diện đủ cả 7 thẻ trên bệ đáp.
- `[SQPNP]`: thuật toán giải 3D đã dùng.
- `reproj=0.47px`: sai số chiếu ngược rất đẹp (`< 1 px`).
- `FRD=(-0.038, -0.023, 1.000)m`: tâm sàn dock đang cách tâm drone `-3.8 cm` theo trục trước/sau, `-2.3 cm` sang trái, và ở dưới `1.000 m`.
- `status=dry_run sent=0`: đang chạy thử an toàn (khi bay thật sẽ là `status=sent` và `sent` tăng dần!).

---

## Phần 3 — Bảng tra cứu tất cả tham số quan trọng

| Tham số | File | Mặc định | Ý nghĩa | Quá lớn → hậu quả | Quá nhỏ → hậu quả | Trạng thái |
| --- | --- | :---: | --- | --- | --- | :---: |
| `fx, fy, cx, cy` | `camera_xb_2k.yaml` | `1525.4, 1280, 720` | Nội tại ống kính camera | Sai lệch độ cao ước lượng | Méo biên, `reproj_px` tăng | `PROVISIONAL` (cần ChArUco) |
| `dist_coeffs` | `camera_xb_2k.yaml` | `[0,0,0,0,0]` | Độ méo ống kính | — | Bỏ qua méo thật ở rìa ảnh | `PROVISIONAL` (cần ChArUco) |
| `position_m` | `camera_xb_2k.yaml` | `[0.1226, 0.0009, 0.0113]` | Độ lệch từ tâm drone tới camera (m) | Drone đáp hụt khỏi tâm dock | Drone đáp lệch về phía trước | Đo từ CAD — đo lại khi lắp thật |
| `black_side_m` | `dock_optimal_aruco.yaml` | `0.120 / 0.042 / 0.024 / 0.012` | Cạnh **chỉ phần đen** của thẻ (m) | Ước lượng độ cao lớn giả | Ước lượng thấp giả | Khớp bệ đáp thật (in 100%) |
| `min_marker_perimeter_rate` | `dock_optimal_aruco.yaml` | `0.006` | Chu vi tối thiểu thẻ / chiều rộng ảnh | Mất thẻ nhỏ (`ID 0`) hoặc thẻ ở xa | Chậm CPU, tăng `false_positive` | Chốt qua test |
| `target_rate_hz` | `landing_precland.yaml` | `15.0 Hz` | Tần số gửi `LANDING_TARGET` | Tốn băng thông UART | Đáp chậm, bộ lọc lag | Chốt `15 Hz` |
| `max_reproj_px` | `landing_precland.yaml` | `4.5 px` | Sai số chiếu ngược tối đa cho phép | Cho lọt ảnh mờ/nhiễu | Mất tín hiệu khi rung nhẹ | `PROVISIONAL` |
| `rc_override_channel` | `landing_precland.yaml` | `7` (`>=1700`) | Kênh tay cầm tạm dừng precland | — | Không có công tắc cứu hộ | Chốt theo tay cầm thật |
| `enable_active_cutoff` | `landing_precland.yaml` | `false` | Cho phép chủ động cắt motor ở `h_cut` | Cắt sớm khi chưa có LiDAR! | — | **GIỮ `false`** tới khi có LiDAR |
| `PLND_ENABLED` | `ardupilot_precland.parm` | `1` | Bật Precision Landing trên Pixhawk | — | `0`: bỏ qua hoàn toàn | **Cần reboot FC** |
| `PLND_TYPE` | `ardupilot_precland.parm` | `1` | `1` = nhận MAVLink `LANDING_TARGET` | Sai nguồn cảm biến | Tắt nhận MAVLink | **Cần reboot FC** |
| `PLND_LAG` | `ardupilot_precland.parm` | `0.06 s` | Bù trễ từ lúc chụp ảnh → Pixhawk nhận | Dự đoán lố gây dao động | Đuổi theo vị trí cũ | `PROVISIONAL` (đo thực tế) |
| `PLND_XY_DIST_MAX` | `ardupilot_precland.parm` | `0.35 m` | Bán kính cho phép tiếp tục hạ xuống | Vẫn hạ dù lệch ngoài phễu | Dừng lơ lửng khi gió thổi | Theo bán kính miệng phễu |
| `PLND_STRICT` | `ardupilot_precland.parm` | `1` | Mất mục tiêu thì dừng hạ/chờ (nghiêm ngặt) | — | `0`: vẫn hạ mù khi mất tag | Khuyên dùng `1` |
| `LAND_SPEED` | `ardupilot_precland.parm` | `30 cm/s` | Tốc độ hạ đoạn cuối (`< LAND_ALT_LOW`) | Va đập mạnh / trượt khỏi phễu | Hao pin, dễ bị gió đẩy | `PROVISIONAL` |
| `SERIAL2_PROTOCOL` / `BAUD` | `ardupilot_precland.parm` | `2` / `921` | MAVLink 2 ở `921600 bps` | Không tương thích UART | Rớt gói tin khi thấp | Theo cổng Pixhawk |

---

## Phần 4 — Cẩm nang 12 lỗi hay gặp nhất & Cách xử lý

| # | Triệu chứng thấy được | Nguyên nhân gốc hay gặp | Cách kiểm tra & khắc phục ngay |
| :---: | --- | --- | --- |
| **1** | Drone bay **lệch ngược ra xa** bệ đáp khi bật `LAND` | Gắn camera ngược 90°/180° hoặc sai ma trận `R_body_to_cam` / đảo dấu `angle_x`, `angle_y` | Chạy `--dry-run`, cầm thẻ đặt lệch sang **phải** drone (`+Y` FRD) → kiểm tra `y_frd > 0` và `angle_x > 0`. |
| **2** | Log báo `high_reproj` (`> 4.5 px`) liên tục | Chưa calib camera thật (`dist_coeffs = 0`), in thẻ bị co giãn (Scale != 100%), hoặc gõ sai `black_side_m` | Đo lại cạnh **chỉ phần viền đen** bằng thước cặp; calib lại `fx, fy, cx, cy, dist_coeffs` bằng bảng ChArUco. |
| **3** | Log báo `no_target` dù thẻ nằm rõ trên ảnh | Sai `aruco_dict`, dùng OpenCV 4.5.4 với `CORNER_REFINE_SUBPIX`, hoặc truyền nhầm ảnh RGB/BGR | Kiểm tra `aruco_dict: DICT_ARUCO_MIP_36h12`; trên C++ OpenCV `< 4.7` giữ `CORNER_REFINE_APRILTAG` và kiểm tra cờ `is_rgb`. |
| **4** | C++ kẹt mãi ở `status=wait_heartbeat` (Python timeout) | Đấu nhầm TX/RX UART, sai `baud`, quên `SERIAL2_PROTOCOL=2`, hoặc user Linux chưa thuộc nhóm `dialout` | Đảo lại dây TX↔RX; kiểm tra `ls -l /dev/ttyAMA0`; chạy `sudo usermod -aG dialout $USER` rồi đăng xuất/vào lại. |
| **5** | Companion báo `status=sent` nhưng Pixhawk **đứng im không lái theo** | Chỉnh `PLND_ENABLED=1` / `PLND_TYPE=1` nhưng **chưa reboot Pixhawk** | Reboot nguồn Pixhawk và kiểm tra trên Mission Planner thông báo `Precland: OK` / dữ liệu `PLND`. |
| **6** | Drone **lắc qua lắc lại (dao động)** trên tâm bệ đáp | Hàng đợi ảnh camera cũ (lag cao) hoặc đặt `PLND_LAG` quá nhỏ/lớn | Đảm bảo `CAP_PROP_BUFFERSIZE = 1` + luồng nền `grabLoop`; đo độ trễ thật từ lúc chụp tới lúc nhận trên FC để chỉnh `PLND_LAG`. |
| **7** | Log báo `rc_override(ch7=...)` và không gửi mục tiêu | Công tắc cứu hộ trên tay cầm đang ở vị trí `>= 1700 µs` (đây là tính năng an toàn, không phải bug!) | Gạt công tắc `ch7` về vị trí tắt (`< 1700 µs`) khi muốn bật Precision Landing. |
| **8** | Log báo `invalid_frd_z` hoặc `out_of_range` | Chỉ thấy 1 thẻ ở góc nghiêng gắt khiến PnP lật nghiệm ra sau camera, hoặc drone bay cao quá `8 m` | Kiểm tra ánh sáng/chói lóa và đảm bảo các thẻ phẳng, không cong vênh; dùng `IPPE_SQUARE` fallback (đã có ở C++). |
| **9** | GUI/Controller báo nhầm `disarmed` hoặc sai `mode` | Không lọc `HEARTBEAT` của GCS (`MAV_TYPE_GCS`) hoặc của Companion khác (`MAV_AUTOPILOT_INVALID`) | Luôn giữ điều kiện `hb.autopilot != MAV_AUTOPILOT_INVALID && hb.type != MAV_TYPE_GCS` (đã sửa trong `mavlink_udp_client.cpp`). |
| **10** | Ở độ cao thấp `< 0.4 m`, sai số ngang tự tăng ~4 mm | Cánh tay đòn camera đặt lệch mũi `12.26 cm` + các thẻ trong rãnh (`ID 0, 5, 6`) gần đồng phẳng | Bình thường về mặt hình học! Đảm bảo `ID 0` sắc nét và `min_marker_perimeter_rate` đủ nhỏ; cân nhắc thêm đèn chiếu nhẹ nếu rãnh tối. |
| **11** | Build C++ trên Raspberry Pi / Jetson báo thiếu `gz-transport13` | Quên tắt cờ mô phỏng Gazebo khi biên dịch cho máy tính nhúng | Luôn truyền **`-DENABLE_GZ_CAMERA=OFF`** khi build cho phần cứng thật. |
| **12** | Nguy cơ drone tắt motor đột ngột khi còn ở trên cao | Bật `enable_active_cutoff: true` khi chưa có LiDAR 1D đo cao chính xác | Giữ **`enable_active_cutoff: false`** trong `landing_precland.yaml` để ArduPilot tự cảm nhận chạm đất và disarm. |

---

## Phần 5 — 4 Bài tập thực hành theo trình tự (Không cần drone trước!)

### Bài 1 — Chạy bộ test tự động Python & C++ (chỉ mất vài giây)
```bash
# 1. Test phần Python (không cần Gazebo, không cần Pixhawk)
/usr/bin/python3 -m pytest -v precision_landing_core/tests

# 2. Test phần C++ (bản thuần phần cứng, không liên kết Gazebo)
cmake -S precision_landing_core_cpp -B /tmp/xb_cpp_nogz -DENABLE_GZ_CAMERA=OFF
cmake --build /tmp/xb_cpp_nogz -j$(nproc)
ctest --test-dir /tmp/xb_cpp_nogz --output-on-failure
```
*Mục tiêu:* Cả Python (`12/12`) và C++ (`100%`) đều xanh — hiểu rằng các bài test này bảo vệ dấu góc, toán hệ trục và 6 cổng an toàn mỗi khi bạn sửa code.

### Bài 2 — Chạy thử `--dry-run` trên 1 bức ảnh tĩnh
```bash
# Bản Python
./precision_landing_core/scripts/run_onboard_precland.sh \
  --source image --image <duong_dan_anh_dock.png> --dry-run --max-frames 3

# Bản C++
./precision_landing_core_cpp/versions/cpp_precland_v1/build/xb_ctrl_precland_v1 \
  --camera-config precision_landing_core/config/camera_xb_2k.yaml \
  --dock-config precision_landing_core/config/dock_optimal_aruco.yaml \
  --landing-config precision_landing_core/config/landing_precland.yaml \
  --camera-source image --image <duong_dan_anh_dock.png> --dry-run --max-frames 3
```
*Mục tiêu:* Tự đọc được từng con số `ids=[...]`, `reproj=...px`, `frd=(x,y,z)`, và xác nhận bản Python và C++ cho kết quả trùng khớp nhau.

### Bài 3 — Thử nghiệm với Webcam USB & thẻ in ra giấy (Bench Test)
1. In thẻ ArUco `DICT_ARUCO_MIP_36h12` ở **tỷ lệ 100%** (tắt *Fit to page*).
2. Đo lại phần **viền đen** và cập nhật `black_side_m` trong một bản sao file YAML.
3. Chạy `--source uvc --device 0 --dry-run --hud` rồi dịch thẻ sang **trái / phải / trước / sau** so với webcam → quan sát dấu `FRD` và `ang` đổi đúng như lý thuyết Bước 3.

### Bài 4 — Checklist 8 điểm trước khi bay thử thực tế (Pre-flight)
- [ ] Đã calib camera thật bằng ChArUco (`provisional: false` trong `camera_xb_2k.yaml`).
- [ ] Đã đo thước cặp kích thước `black_side_m` và độ lệch `position_m` trên khung drone thật.
- [ ] Đã nạp `ardupilot_precland.parm` vào Pixhawk và **reboot nguồn**.
- [ ] Đã test công tắc **`RC ch7`** ngắt ngay `LANDING_TARGET` (`status=rc_override`).
- [ ] Đã xác nhận `enable_active_cutoff: false` trong `landing_precland.yaml`.
- [ ] Đã kiểm tra dấu `angle_x`, `angle_y` bằng tay trên bàn khi **tháo cánh quạt**.
- [ ] Đã kiểm tra `reproj_px < 2.0 px` và `fp == 0` dưới ánh sáng ngoài trời thật.
- [ ] Lần bay đầu: để ngón tay sẵn trên công tắc chuyển về `LOITER`/`STABILIZE` bất cứ lúc nào.

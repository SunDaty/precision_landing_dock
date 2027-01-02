# Tổng hợp Kết quả Đầu ra — Hệ thống Hạ cánh Chính xác (`xb_drone`)

Tài liệu ngắn gọn tổng hợp toàn bộ **thông số chốt cuối cùng** từ quá trình mô phỏng tối ưu hóa thị giác ArUco, hình học bệ đáp và tham số bay trong Gazebo Harmonic 8.15.0 + ArduPilot SITL.

> - **So sánh mới nhất (`mass = 1.800 kg`, Dock cũ PLA vs Dock tối ưu PLA, dock xéo `(3.20, 1.40, +30°)`):** [DOCK_COMPARISON_1P8KG_REPORT.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/DOCK_COMPARISON_1P8KG_REPORT.md)
> - Quá trình tính toán, lý thuyết & biểu đồ phân tích: [DESIGN_AND_CALCULATION_PROCESS.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/DESIGN_AND_CALCULATION_PROCESS.md)
> - CAD bệ đáp tối ưu (AP214): [landing_dock_optimized.STEP](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/cad/landing_dock_optimized.STEP)
> - Model hợp nhất Gazebo: [models/landing_dock_optimal/model.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/models/landing_dock_optimal/model.sdf)
> - World mặc định duy nhất: [worlds/precision_landing.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/worlds/precision_landing.sdf)

---

## 1. Đầu ra 1 — Camera 2K & Hệ ArUco Tối ưu (`L6`, 7 Tag 3 Tầng)

### 1.1. Camera 2K Cơ sở
- **Mẫu khuyến nghị:** **SIYI A8 Mini** — `2560×1440 @ 30 fps`, cảm biến `1/1.7"` Sony CMOS Rolling Shutter (`~16 ms`), `HFOV = 81.0°` (`fx = fy = 1498.69 px`, `cx = 1280, cy = 720`), méo thấp `k1 ∈ [-0.08, -0.02]`, nặng `95 g` (`55×55×70 mm`, khớp hốc gimbal mũi `xb_drone`), gimbal 3 trục `±0.01°`, Ethernet RTSP/ArduPilot.
- *Lưu ý mô phỏng:* [models/xb_drone/model.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/models/xb_drone/model.sdf) đang dùng thông số tạm `HFOV = 80°` (`fx = fy = 1525.44 px`), `15 Hz` (`PROVISIONAL`).

### 1.2. Cấu hình ArUco & Thuật toán 6-DoF
| Hạng mục | Giá trị chốt |
| :--- | :--- |
| **Từ điển** | **`cv2.aruco.DICT_ARUCO_MIP_36h12`** (`6×6` data, viền đen `8×8`, quiet-zone trắng `1` ô = `10×10`, **`black/quad = 0.80`**, sửa tối đa `5` bit) |
| **Số lượng & bố cục** | **`7` tag** (`ID 0..6`, phân 3 tầng kích thước), texture `1280×1280 px`, in mờ (`roughness = 0.92`, `<cast_shadows>false</cast_shadows>`) |
| **Nhận diện góc** | **`CORNER_REFINE_SUBPIX`**, `minMarkerPerimeterRate = 0.006` |
| **Giải pose 6-DoF** | **Board 3D không đồng phẳng (`ΔZ = 75.36 mm`) + `cv2.SOLVEPNP_SQPNP`** (dùng chung cho cả `1` tag và nhiều tag) |

### 1.3. Tọa độ 3D & Kích thước 7 Tag trên `landing_dock_optimal` (`dock_base` FLU, m)
> **Bắt buộc khi gọi `solvePnP`:** truyền **`black_side_m`** (`0.80 × quad_side_m`). Đỉnh ảnh hướng về `+X` (mũi drone).

| ID | Vị trí | Tâm `(x, y, z)` (m) | Cạnh đen (`solvePnP`) | Tổng quad | Vai trò |
| :---: | :--- | :---: | :---: | :---: | :--- |
| **`0`** | `SLOT_MICRO` (đáy hốc gimbal) | `(+0.12261, 0.00000, +0.00520)` | **`0.012 m`** | `0.01500 m` | Khóa cận đích `< 7.5 cm` xuống sát sàn |
| **`1`** | `FL` (bệ góc trước-trái) | `(+0.13500, +0.25700, +0.08056)` | **`0.120 m`** | `0.15000 m` | Tiếp cận cao & tạo bước cao 3D |
| **`2`** | `FR` (bệ góc trước-phải) | `(+0.13500, -0.25700, +0.08056)` | **`0.120 m`** | `0.15000 m` | Tiếp cận cao & tạo bước cao 3D |
| **`3`** | `RL` (bệ góc sau-trái) | `(-0.13500, +0.25700, +0.08056)` | **`0.120 m`** | `0.15000 m` | Tiếp cận cao & tạo bước cao 3D |
| **`4`** | `RR` (bệ góc sau-phải) | `(-0.13500, -0.25700, +0.08056)` | **`0.120 m`** | `0.15000 m` | Tiếp cận cao & tạo bước cao 3D |
| **`5`** | `SLOT_MED_FWD` (đáy hốc mũi) | `(+0.16800, 0.00000, +0.00520)` | **`0.042 m`** | `0.05250 m` | Cầu nối tầm trung `0.15–2.5 m` |
| **`6`** | `SLOT_MED_AFT` (đáy hốc sau) | `(+0.09800, 0.00000, +0.00520)` | **`0.024 m`** | `0.03000 m` | Cầu nối tầm trung `0.15–2.5 m` |

### 1.4. 10 Lưu ý Thực tế Khi Triển khai Ngoài trời
1. In bề mặt **mờ (matte)** chống lóa specular glare.
2. In **`≥ 600 DPI`** và giữ đủ **`1` ô quiet-zone trắng** (ô bit `ID 0` chỉ `1.50 mm`).
3. Tránh dùng PLA thuần ngoài trời nắng ($T_g \approx 60^\circ\text{C}$); nên làm tấm đỡ tag bằng **PETG / ASA / Nhôm Alu (ACM)**.
4. Khóa **màn trập tay nhanh `≤ 1/500–1/1000 s`** giảm mờ chuyển động & rolling-shutter skew (`16 ms`).
5. Nếu bật ổn định gimbal 3 trục, phải **đọc góc encoder** để cập nhật `R_body_cam`.
6. **Hiệu chuẩn ChArUco** thật cho `(K, D, T_body_cam)`.
7. Bổ sung **LED khuếch tán** (hoặc IR `850 nm`) khi thiếu sáng / bóng đổ gắt.
8. Bảo vệ/vệ sinh **bụi, mưa, lá** do gió đập cánh 12".
9. Hạn chế nén & đo bù **độ trễ RTSP/H.265** (`60–180 ms`).
10. Kiểm tra **lấy nét cận trường (`1–3 cm`)** trên SIYI A8 Mini thật cho tag `ID 0`.

---

## 2. Đầu ra 2 — Hình học Bệ đáp Tối ưu, Giới hạn & Tham số Bay

### 2.1. Thông số Bệ đáp Tối ưu (`landing_dock_optimal` / `landing_dock_optimized.STEP`)
| Thông số | Gốc (`landing_dock`) | Tối ưu (`landing_dock_optimal`) | Ghi chú |
| :--- | :---: | :---: | :--- |
| Rộng rãnh đáy `W_slot` | `78.26 mm` | **`86.00 mm`** | Khe hở thân `asbuilt`: `+2.38 mm/bên` |
| Độ cao đáy sàn chính `Z_floor` | `7.55 mm` | **`12.00 mm`** | Đủ chiều dày tạo hốc thoát gimbal |
| Hốc thoát gimbal (`X ≥ +0.082 m`) | Không có | **Sâu `7.0 mm` (`Z = 5.0 mm`)** | Chỗ đặt 3 tag đáy rãnh phẳng |
| Cánh phễu dẫn | `30°` + gối cong `34°/50.5°/63.5°` | **1 tầng phẳng `42.0°`** | Bỏ hoàn toàn gối kẹt 2 điểm |
| Nửa bề rộng đón `Y_cap` | `157.58 mm` | **`180.00 mm`** | `+22.4 mm/bên` |
| Chiều dài tổng `L` | `380 mm` | **`510 mm`** | `420 mm` thẳng + loe `45 mm @ 25°` hai đầu `±X` |
| 4 bệ góc ArUco (`150×150 mm`) | `Z = 99.0 mm` | **`Z = 80.36 mm`** | Khe hở cánh 12": **`+108.12 mm`** (`+25.39 mm`) |
| Ma sát bề mặt (**PROVISIONAL**) | PLA `μ = 0.40` | Cánh **PTFE `μ = 0.22`**, sàn **PLA `μ = 0.45`**, `e = 0.05` | DART dùng `μ_eff = min(μ_drone, μ_dock)` |

### 2.2. Giới hạn An toàn 1D (`v_z = -0.3 m/s`, cơ sở `asbuilt 81.24 mm`)
| Biến quét | Gốc (`μ = 0.40`) | Opt. **PLA** (`μ_w = 0.40`) | Opt. **PTFE** (`μ_w = 0.22`) | Cải thiện |
| :--- | :---: | :---: | :---: | :---: |
| Lệch ngang `dy` (`±150 mm`) | `[-10, +10] mm` | **`[-120, +120] mm`** | **`[-140, +140] mm`** | **`12×` / `14×`** |
| Lệch dọc `dx` (`±150 mm`) | `[-60, +60] mm` | `[-60, +60] mm` | `[-60, +60] mm` | Có loe `±X` |
| Góc yaw `ψ` (`±25°`) | `[-7.5°, +7.5°]` | **`[-10.0°, +10.0°]`** | **`[-15.0°, +15.0°]`** | **`1.33×` / `2.0×`** |
| Góc roll `φ` (`±30°`, `dy=0`) | `[-25.0°, +25.0°]` | `[-25.0°, +25.0°]` | `[-25.0°, +25.0°]` | Chạm cánh `20.66°` |
| Giới hạn cứng chúc mũi gimbal | `+10.93°` (gác) / `+8.86°` (phẳng) | **`+13.57°`** | **`+13.57°`** | **`+2.64°` / `+4.71°`** |
| Vận tốc `v_x` / `v_y` / `v_z` (`dy=0`) | `±1.2` / `±1.2` / `[-2.5, -0.1] m/s` | `±0.8` / `±1.2` / `[-2.5, -0.1] m/s` | `±0.8` / `±1.2` / `[-2.5, -0.1] m/s` | Ổn định tại tâm |

### 2.3. Bộ Góc, Vị trí, Vận tốc Tối ưu & Tham số ArduPilot
| Tham số bay | Tối ưu | Hành lang an toàn | Tham số ArduPilot | Giá trị | Mặc định |
| :--- | :---: | :---: | :--- | :---: | :---: |
| **Roll `φ`** | **`0.0°`** | `|φ| ≤ 5.0°` | `LAND_SPEED` | **`25 cm/s`** | `50` |
| **Pitch `θ` (FLU)** | **`-1.0°..-2.0°`** | `θ ≤ +5.0°` (cứng `+13.57°`) | `LAND_SPEED_HIGH` | **`50 cm/s`** | `0` |
| **Yaw `ψ`** | **`0.0°`** | `|ψ| ≤ 5°` (PLA) / `±15°` (PTFE) | `LAND_ALT_LOW` | **`100 cm`** | `1000` |
| **Vị trí `(dx, dy)`** | **`(0, 0) m`** | `|dx| ≤ 60 mm`; `|dy| ≤ 120–140 mm` | `LAND_REPOSITION` | **`0`** | `1` |
| **Vận tốc dọc `v_z`** | **`-0.25 m/s`** | `≤ -0.40 m/s` | `ATC_ANGLE_MAX` | **`20 deg`** | `30` |
| **Vận tốc ngang `v_xy`** | **`0.0 m/s`** | `≤ 0.25 m/s` | `WPNAV_SPEED_DN` | **`35 cm/s`** | `150` |
| **Cắt motor `h_cut`** | **`0.04 m`** (`21196`) | Triệt tiêu lệch PWM `221–380 → 0 µs` | `DISARM_DELAY` | **`2 s`** (`10 s` khi cất cánh) | `10` |

### 2.4. Độ tin cậy Đã Kiểm chứng (`SITL -I 2` & Monte Carlo `10,000` mẫu/ô)
- **SITL `-I 2` (29 chuyến):** bệ gốc `9/17` (`52.9%`, `8` ca kẹt tường) → bệ tối ưu **`12/12 (100.0%)`**, tất cả đạt `roll = pitch = 0.00°`, `pwm_spread = 0 µs` khi cắt motor tại `h_cut = 0.04 m`.
- **Monte Carlo `10,000` mẫu:**
  - *Tight* (`σ_xy=15 mm, σ_ψ=2°, σ_rp=1.5°`): Gốc `63.88%` → Opt. PLA `95.65%` → **Opt. PTFE `99.98%`**
  - *Moderate* (`σ_xy=35 mm, σ_ψ=4°, σ_rp=3.0°`): Gốc `34.61%` → Opt. PLA `84.67%` → **Opt. PTFE `91.31%`**
  - *Windy* (`σ_xy=60 mm, σ_ψ=7°, σ_rp=5.5°`): Gốc `11.57%` → Opt. PLA `50.83%` → **Opt. PTFE `55.27%`**

---

## 3. Kiểm chứng Hợp nhất & Lệnh Chạy Trực tiếp (Bãi H `(0,0)` → Dock `(3.0,0)`)

| Kịch bản | Kết quả thực tế đã đo | Báo cáo / Ảnh |
| :--- | :--- | :--- |
| **Hợp nhất (Đầu ra 1 + 2, headless)** | **`mission_pass = true`**: khóa đủ **7/7 tag**, `126` frame, **`0` FP**, cắt tại `h_pnp = 0.0502 m` (`GT z = 0.0438 m`), đậu **`err_x = -1.2 mm, err_y = -2.2 mm, err_z = 0.0 mm`**, `roll = pitch = 0.0°` | [mission_05_docked_3rdperson.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/mission/captures/mission_05_docked_3rdperson.png) |
| **Demo riêng Đầu ra 1 (GUI)** | Khóa đủ **3 tầng & 7/7 tag**, `300` frame, **`0` FP**, đáp `x = 3.0131, y = 0.0023, z = 0.0120 m`, `reproj = 0.28–0.50 px` ở 4 điểm dừng *(cờ `pass` JSON là `false` chỉ do gộp cả lúc phanh gấp Pha 2 làm `mean_xy = 35.4 mm` > ngưỡng `25 mm`)* | [output1_aruco_demo_report.json](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/mission/output1_aruco_demo_report.json) · [stage2](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/mission/captures/output1_stage2_overlap_1p1m.png) · [stage4](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/mission/captures/output1_stage4_micro_008m.png) |
| **Demo riêng Đầu ra 2 (GUI)** | **`pass = true`**: thả lệch `dy = +39.2 mm` ở `v_z = -0.25 m/s`, cắt tại `h = 40.5 mm`, `pwm_spread: 29 → 0 µs`, **tự định tâm `+41.5 mm`** (`+39.2 → -2.4 mm`), `err_x = -3.9 mm, err_y = -2.4 mm, roll = pitch = 0.0°` | [output2_dock_flight_report.json](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/mission/output2_dock_flight_report.json) · [settled](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/mission/captures/output2_stage2_settled_dock.png) |

### Lệnh chạy 1 dòng
```bash
./precision_landing_sim/run_sim.sh                    # Mở world tĩnh (bãi H + dock tối ưu)
./precision_landing_sim/scripts/run_demo_output1_aruco.sh       # Demo riêng Đầu ra 1 (ArUco 3 tầng + HUD)
./precision_landing_sim/scripts/run_demo_output2_dock_flight.sh # Demo riêng Đầu ra 2 (PTFE + Dashboard)
./precision_landing_sim/scripts/run_optimal_mission.sh          # Chạy hợp nhất đầy đủ Đầu ra 1 + 2
```

*(Ghi chú cập nhật `28/12/2026`: [models/xb_drone/model.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/models/xb_drone/model.sdf) đã được nâng lên **`mass = 1.800 kg`** (ga treo `~38.8%`) và [worlds/precision_landing.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/worlds/precision_landing.sdf) đã đặt dock xéo tại **`(3.20, 1.40, 0.0, yaw = +30.0°)`**. Số liệu so sánh PLA vs PLA đầy đủ ở `1.800 kg` xem tại [DOCK_COMPARISON_1P8KG_REPORT.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/DOCK_COMPARISON_1P8KG_REPORT.md). Các tham số quán tính, ma sát `μ`, `e = 0.05`, `HFOV = 80°` đều là `PROVISIONAL`.)*

*(Cập nhật Hiệu ứng mặt đất `28/12/2026`: Đã tích hợp plugin C++ 1 kHz **`libRotorGroundEffectPlugin.so`** (3 thành phần độc lập: đệm khí IGE Sanchez-Cuevas 2017, gió phản phễu V `42°`, nhiễu OU seed cố định `42`; đều khóa cứng `0.0 N` khi dừng motor; bật/tắt bằng `XB_GROUND_EFFECT=off|nominal|strong`). A/B/C headless giữ nguyên `RTF = 0.96–0.98`, `0` FP; ở `nominal` (`IGE 17%`) vẫn `PASS` với `v_z = -0.25 m/s, h_cut = 0.04 m` (`ΔPWM ≈ 24–26 µs`). Ở `strong` (`IGE 28%`), tăng tốc hạ cuối lên **`v_z = -0.30 m/s`** giúp xuyên qua đệm khí (`(+1.3, +0.2, 0.0) mm`, `PASS`). Chi tiết & bảng `PROVISIONAL`: [GROUND_EFFECT_REPORT.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/GROUND_EFFECT_REPORT.md).)*

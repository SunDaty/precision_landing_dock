# Hướng dẫn sử dụng Giao diện Kiểm chứng (`Verification GUI` — 3 Tab)

Giao diện **PyQt5 + Gazebo Harmonic 8.15.0** gồm **3 tab tách bạch** để kiểm chứng hình học & độ nhám bệ đáp (Tab 1), Camera 2K & ArUco theo độ cao (Tab 2), và hạ cánh **ArduPilot Precision Landing nguyên bản** dưới **nhiễu gió thực tế + hiệu ứng mặt đất** (Tab 3).

## 1. Khởi chạy

Từ thư mục gốc repo:

```bash
./precision_landing_sim/run_verification_gui.sh
```

Script tự dọn biến môi trường Qt/OpenCV xung đột và ẩn cảnh báo `Axes3D` không liên quan của `matplotlib`.

## 2. Thanh trên cùng (dùng chung cho cả 3 tab)

| Điều khiển | Chức năng |
| --- | --- |
| **Drone version** | Chọn phiên bản drone trong `precision_landing_sim/models/` (mặc định `xb_drone`). |
| **Dock version** | Chọn phiên bản bệ đáp (mặc định `landing_dock_optimal`, có thể đổi sang `landing_dock_baseline` để so sánh). |
| **Refresh** | Quét lại thư mục `models/` sau khi thêm hoặc chỉnh sửa model. |
| **+ Add Version** | Nhân bản (clone) phiên bản hiện có hoặc nhập (import) thư mục model mới chứa `model.sdf`. |
| **Skin** | Chọn lớp phủ ngoại trang cho drone (`Mặc định (Gốc)`, **`Da beo (Leopard)`**, `Carbon đen (Twill)`, `Camo quân sự (Woodland)`, `Trắng – Xanh XB`, `Đỏ – Đen Racing`) — sinh texture + UV `.obj` động trong `/tmp/xb_gui_skins/`, không sửa file model gốc. |
| **Hiện logo (XB · DUT · Cơ khí)** | Bật/tắt 3 logo từ `img/` (mặc định **bật**): **Logo XB** gắn trên 2 hông thân và mặt trên hộp compute của drone; **Logo DUT** (`X = +0.005 m`) và **Logo Khoa Cơ Khí** (`X = -0.105 m`, đã cắt sát viền vuông) gắn trong rãnh sàn bệ đáp, tách biệt hoàn toàn khỏi vùng thẻ ArUco (`X ≥ +0.070 m`). |

*(Ghi chú: Báo cáo dự án gọi ArUco là Output 1 và Cơ học bệ đáp là Output 2; trong GUI các tab được đặt tên trực tiếp theo chức năng để tránh nhầm lẫn.)*

---

## 3. Tab 1 — `1. Cơ học Bệ đáp (Góc lệch · Lệch ngang · Độ nhám)`

Tab này **chuyên kiểm thử hình học & độ nhám bề mặt** (thả thụ động `Passive Drop`, không có gió môi trường hay gió phản lực).

- **Các nút chính:** `Start` (đổi thành **`Thả ngay`** trong lúc đếm ngược mở Gazebo 3D), `Stop`, `Reset`.
- **Thông số chính:** `Δy`, `Δx`, `Roll φ`, `Pitch θ` (`+` chúc mũi), `Yaw ψ`, độ cao thả **`h_drop = 1.00 m`** (`0.04–2.00 m`), `v_z`.
- **Độ nhám đồng bộ `μ`:** Một thanh trượt duy nhất (`0.05–0.85`) + 4 nút nhanh (`PTFE 0.22`, `PLA mịn 0.30`, `PLA 0.40`, `Nhám 0.55`) áp dụng đồng bộ cho cả cánh phễu và sàn đáy.
- **Cửa sổ 3D Gazebo:** Tự khởi chạy ở trạng thái **pause**, camera tự lùi xa theo `h_drop`, gắn kèm panel **`Drone 2K Camera`** (`ImageDisplay`), đếm ngược tối thiểu `16 s` (có thể bấm **`Thả ngay`** hoặc **Play `▶`** để thả sớm), và giữ cửa sổ mở sau khi chạy xong để xoay/zoom quan sát.
- **Bảng lịch sử:** 9 cột gọn (`Dock`, `Drone`, `Δy`, `R/P/Y`, `μ`, `Kết quả`, `err_y`, `roll_f`, `gimbal/prop`) + `Xuất CSV`.

---

## 4. Tab 2 — `2. Camera 2K & ArUco (Chọn & Kiểm chứng Độ cao)`

- Bấm **`Start`** để mở phiên Gazebo `ogre2` thường trú (`8 Hz` cho `/gui/aruco_cam/image` + `/gui/overview_cam/image`).
- Chọn **6 mốc độ cao nhanh** (`3.50`, `2.80`, `1.10`, `0.40`, `0.08`, `0.04 m`) hoặc thanh trượt `0.03–4.50 m` + `Δx/Δy/Roll/Pitch/Yaw` để di chuyển tức thời bằng `/set_pose`.
- **Cờ nhiễu thị giác (mặc định tắt):** `Motion Blur`, `Gaussian Noise`, `Giảm sáng / Chói specular`.
- Quan sát khung HUD 2K, `Zoom ID 0 / tâm`, `Góc nhìn 3D ngoài`, sai số `GT` vs `SOLVEPNP_SQPNP`. Khi tích **`Mở cửa sổ 3D Gazebo GUI`**, cửa sổ Gazebo cũng gắn sẵn panel **Drone 2K Camera**.
- **`Quét tự động độ cao (0.05 → 3.50 m)`** và **`Lưu ảnh kiểm chứng (2K + JSON)`** vào `tests/gui_captures/`.

---

## 5. Tab 3 — `3. Hạ cánh trong Nhiễu gió (ArduPilot Precision Landing)`

Tab này chạy **chế độ hạ cánh nguyên bản của ArduPilot (`LAND` + `AC_PrecLand_MAVLink`, `PLND_TYPE=1`)** trên SITL cô lập (`-I 2`, cổng `9022`/`5780`) với 2 lớp nhiễu gió đồng bộ 1 kHz trong Gazebo. **Không còn ô nhập tay `Δy`, `Δx`, `Yaw` ban đầu** — drone luôn cất cánh ổn định ngay trên tâm bệ đáp rồi để gió ngẫu nhiên tự tạo độ lệch ngang, dọc và góc yaw trong suốt pha hạ cánh:

1. **Gió môi trường thực tế (`libAmbientWindPlugin.so`):**
   - *Logarithmic wind shear* theo độ cao ($z_0 = 0.03\text{ m}$).
   - Che gió (*wind shadow*) tự động khi lọt vào khe phễu V `42°`.
   - Gió giật rời rạc **`1-cosine`** (*MIL-F-8785C*) có **jitter thời điểm/độ dài/hướng lệch ngẫu nhiên** (`gust_jitter = 0.35`), kèm nhiễu loạn **Dryden/OU 3 trục** (`seed` tái lập được).
   - **Mô-men Yaw khí động học (`PROVISIONAL`):** hiệu ứng chong chóng gió *weathercocking* (`r_cp_x = -0.004 m`) kết hợp nhiễu loạn xoáy trục Yaw kiểu *MIL-HDBK-1797 Dryden* (`yaw_turb_gain = 0.035`), xuất trực tiếp `τ_z` trên telemetry `/xb_drone/wind/state`.
   - Lực cản thân bậc 2 + *rotor drag* (*Faessler et al., IEEE RA-L 2018*), khóa cứng `0 N` / `0 N·m` khi tắt gió hoặc disarm.
   - 4 mức gió **Beaufort** thực tế: `Lặng gió 0`, `B3 Nhẹ 3.5+1.2 m/s`, `B4 Vừa 6.0+2.2 m/s`, `B5 Mạnh 8.5+3.5 m/s`.
   - **Ngẫu nhiên mặc định mỗi lượt (`Start`):** Hai ô **`Seed ngẫu nhiên mỗi lượt`** và **`Hướng gió ngẫu nhiên (0–360°)`** được **bật sẵn**. Mỗi lần bấm `Start`, giá trị `Seed` và `Hướng gió` mới tự hiện trên thanh bên và lưu trong bảng lịch sử — muốn **tái lập lại đúng lượt bay đó**, chỉ cần bỏ tích checkbox tương ứng rồi bấm `Start`.
2. **Gió phản cánh quạt (`libRotorGroundEffectPlugin.so`):** Đệm khí IGE, gió quẩn phễu chữ V `42°` và nhiễu OU gần sàn (preset `nominal` / `strong` / `off`).
3. **Mã nguồn bay vòng kín (`Mã nguồn bay:` — nạp & so sánh nhiều version C++/Qt):**
   - Chọn trực tiếp **`[C++/Qt] cpp_mpc_v1`** *(mới — **Eigen3 Riccati-ADMM DOB-MPC + OpenCV ArUco `SQPNP` @ 30 Hz** chạy `GUIDED` `Vel+Accel+Yaw` với hành lang phễu V, bù gió `LESO`, khóa Yaw `0°`, tự chuyển `LAND` khi `h ≤ 0.075 m`)*, **`[C++/Qt] cpp_precland_v1`** (gửi `LANDING_TARGET` vào `LAND` nguyên bản qua `SERIAL2` UDP `:14560`), **`[Built-in] Python Core ArUco 2K`**, hoặc **`[Built-in] GT / EKF (nhanh)`**.
   - Bấm **`+ Nạp / Clone`** để nhân bản `cpp_precland_v1` thành version mới (`cpp_v2_...`) hoặc import thư mục C++/CMake/binary ngoài; bấm **`Build`** để biên dịch ngay trong GUI (xem [ADDING_CONTROLLERS.md](file:///home/nxd/precision_landing_project_docs/precision_landing_core_cpp/versions/ADDING_CONTROLLERS.md)).
   - Cột **`Controller`** trong bảng lịch sử 12 cột và CSV ghi lại chính xác tên từng version để so sánh A/B trên cùng `(Seed, Hướng, Gió)`.
4. **Màn hình Camera OpenCV trong Gazebo 3D & 5 đồ thị Blitting tốc độ cao:**
   - Ô **`OpenCV ArUco HUD trong Gazebo 3D`** (mặc định **bật** khi mở `Mở Gazebo 3D`) đẩy trực tiếp khung hình OpenCV đã vẽ box ArUco, ID, tâm dock, vector gió **`d_hat`** và quỹ đạo dự đoán **20 bước MPC** lên panel **`ImageDisplay`** ngay trong cửa sổ **Gazebo 3D** qua topic **`/xb_drone/aruco_hud/image`** (hỗ trợ `topic_picker` để chuyển sang ảnh camera 2K gốc bất kỳ lúc nào). Không nhúng ảnh JPEG trên Tab 3 nên PyQt5 nhẹ và không còn giật lag.
   - Bên trong `cpp_mpc_v1`, luồng nhận diện OpenCV ArUco 2K chạy trên **`std::thread` riêng** nên vòng điều khiển **MPC + MAVLink luôn đều 30 Hz**, đồng thời camera Gazebo Tab 3 nâng lên **`15 Hz`** (và tắt copy dư `11 MB/frame` trong `gz_camera_source.cpp`).
   - **5 đồ thị trực tiếp** trên Tab 3 dùng kỹ thuật **Matplotlib Blitting** (giữ nguyên artist tĩnh, chỉ vẽ lại đường cong động — giảm từ `~298 ms` xuống **`< 5 ms`** mỗi lần cập nhật ở nhịp `10 Hz`): mặt cắt **`Y–Z`** đặt phía trên lưới **`2×2`** gồm: (1) `y(t)` & `x(t)` (mm, kèm biên khe `±43 mm`), (2) độ cao `h(t)` (m) & độ lệch `Yaw(t)` (°), (3) `Roll / Pitch (°)` & tốc độ gió `V_w(t)` (m/s), và (4) lực gió `F_w(t)` (N), đệm khí `Fz_ige(t)` (N) & bù nhiễu LESO `|d_hat_xy|` (m/s²). Dòng trạng thái `OpenCV: ids=...` ngay trên đồ thị luôn hiển thị số liệu thời gian thực kể cả khi chạy headless.
5. **Auto Test hàng loạt (mặc định 10 lượt) & Đánh giá thống kê:**
   - Chọn số lượt ở ô **`Auto Test`** (mặc định **`10 lượt`**, chỉnh được `2..50`) → bấm **`Chạy Auto Test (10)`**. Toàn bộ chuỗi chạy **headless** (`--headless-rendering`) tự dọn cổng socket giữa các lượt để tránh lỗi `Address already in use`, vẫn cập nhật đồ thị Blitting theo từng lượt và thanh tiến độ.
   - **Phân tầng hướng gió 0–360° tái lập được:** Khi bỏ tích **`Seed ngẫu nhiên mỗi lượt`**, các controller khác nhau (vd `cpp_mpc_v1` vs `cpp_precland_v1`) sẽ chạy trên **chính xác cùng 10 cặp `(seed, hướng gió)`** trải đều đủ 4 góc phần tư `0–360°`.
   - **Hộp tổng hợp thống kê ngay trên bảng lịch sử:** tự tính `Success Rate`, `|dy|` mean±std / RMS / max, `|dx|` mean±std, **`CEP50`** (trung vị sai số bán kính), `r_max`, `|yaw_f|`, `tilt_max`, `t_land`, và `ΣFP`. Khi hoàn tất Auto Test (hoặc bấm **`Xuất Báo cáo (CSV+MD)`**), hệ thống tự xuất đủ 3 file `.csv`, `_summary.json`, và `_report.md` vào `precision_landing_sim/tests/gui_captures/`.
   - **Chạy bằng CLI (không cần mở GUI):**
     ```bash
     ./precision_landing_sim/scripts/run_controller_autotest.sh --controller cpp_mpc_v1,cpp_precland_v1 --trials 10 --wind-preset B4 --seed 42
     ```
6. **Độ cao & cắt motor:** Chỉ cấu hình `Độ cao tiếp cận`, `Hệ số ma sát μ` và tùy chọn `Cắt motor tại h_cut` (mặc định **tắt**, ô `h_cut` tự khóa mờ khi chưa tích, để **ArduPilot tự chạm sàn & disarm**). Bảng lịch sử 12 cột và báo cáo CSV/JSON/MD ghi lại đầy đủ thông số để so sánh A/B.

*(Mọi hệ số khí động học chưa đo thực nghiệm đều đánh nhãn `PROVISIONAL`. Chế độ `GUIDED` tùy chỉnh chưa bật ở giai đoạn này theo yêu cầu.)*

---

## 6. Thêm phiên bản Drone / Dock mới

Dùng nút **`+ Add Version`** ngay trên thanh trên cùng, hoặc đặt thư mục model vào `precision_landing_sim/models/<ten_version>/` có `model.sdf` (xem [ADDING_VERSIONS.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/models/ADDING_VERSIONS.md)).

## 7. Xử lý sự cố nhanh

- **Xem log:** `/tmp/xb_gui_t1_gz.log`, `/tmp/xb_gui_t2_gz.log`, `/tmp/xb_gui_t3_gz.log`, `/tmp/xb_gui_t1_sitl.log`.
- **Tránh lỗi `libx264` trên WSL2:** Không mở rồi đóng plugin *Video Recorder* trong menu Gazebo.
- **Kiểm tra tiến trình còn sót:** `pgrep -af "gz sim|arducopter"`.
- **Lưu ý dữ liệu:** Khối lượng `xb_drone` (`1.800 kg`) vẫn mang nhãn `PROVISIONAL`. GUI không chỉnh sửa file `.STEP` hay model gốc nào.

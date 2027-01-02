# Quá trình Tính toán & Thiết kế Tối ưu Hệ thống Hạ cánh Chính xác

Tài liệu mô tả đầy đủ quy trình kỹ thuật, giả thuyết, phương trình và thực nghiệm từ file CAD gốc ([Drone.STEP](file:///home/nxd/precision_landing_project_docs/Drone.STEP), [Be_dap_chinh_goc.STEP](file:///home/nxd/precision_landing_project_docs/Be_dap_chinh_goc.STEP)) đến kết quả hợp nhất trong [FINAL_OUTPUTS_SUMMARY.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/FINAL_OUTPUTS_SUMMARY.md).

---

## Giai đoạn 1 — Khảo sát CAD & Xây dựng Mô hình Mô phỏng

### 1.1. Quy ước hệ tọa độ & thông số `xb_drone`
- **Hệ tọa độ thống nhất:** `FLU` (`+X` Forward / mũi drone, `+Y` Left / trái, `+Z` Up / lên, mét). Mặt đất `Z = 0.0 m`.
- **Thông số chính từ `Drone.STEP`:**
  - Khung X đối xứng `350 × 350 mm` (đường chéo `494.97 mm`), 4 cánh quạt 2 lá `12 inch` (`Ø0.3048 m`), trục cánh ở `Z = +0.17418 m`.
  - Khối lượng `1.651 kg` (**PROVISIONAL**), ga treo thực tế SITL `37.31%` (`T/W ≈ 2.6`).
  - Mặt thoát quang học `CAM_2K` nằm tại `(+0.12261, +0.00090, +0.01128) m` trong `base_link`, hướng thẳng xuống `-Z` (`rpy = (0, +π/2, 0)`), `near = 0.005 m`.
  - Bề rộng thân dưới có 2 tham chiếu: `asbuilt` (`81.24 mm`, hộp va chạm trong [xb_drone/model.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/models/xb_drone/model.sdf)) và `cadtrue` (`65.89 mm`, bề rộng thật đáy pin trong `Drone.STEP`).

### 1.2. Nguyên tắc xây dựng mô hình va chạm trong Gazebo Harmonic (`DART`)
- **Tách riêng visual và collision:** Hình học hiển thị dùng STL/OBJ xuất từ CAD; hình học va chạm dùng **100% khối hộp/trụ giải tích** (eliminates mesh-edge snagging trên thành phễu).
- **Quy tắc ma sát DART:** `μ_eff = min(μ_drone, μ_dock)`. Vì `xb_drone` đặt `μ = 1.0` (**PROVISIONAL**), ma sát tiếp xúc thực tế do bệ đáp quyết định (`μ_wing = 0.22` PTFE, `μ_floor = 0.45` PLA).
- **Hợp nhất khung ArUco trong `world`:** Bãi đáp chữ H + `xb_drone` ở `(0, 0, 0.002)`, bệ đáp tối ưu ở `(3.0, 0.0, 0.0)` trong [precision_landing.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/worlds/precision_landing.sdf).

---

## Giai đoạn 2 — Tính toán & Tối ưu Đầu ra 1 (Camera 2K & ArUco)

### 2.1. Chọn camera 2K phổ biến trên thị trường
So sánh 4 nhóm camera 2K/tham chiếu (xem biểu đồ [fig5_camera_fov_shutter_tradeoff.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/fig5_camera_fov_shutter_tradeoff.png)):
- **SIYI A8 Mini (được chọn):** `2560×1440 @ 30 fps`, `HFOV = 81.0°` (`fx = 1498.69 px`), méo rìa nhỏ (`k1 ∈ [-0.08, -0.02]`), `95 g` (`55×55×70 mm`), khớp hốc gimbal `solid 81` của `xb_drone`, tích hợp gimbal 3 trục (`±0.01°`) và luồng Ethernet RTSP/ArduPilot.
- **Sony IMX335 M12:** Phương án #2 (`15 g`, `60 fps`, dễ chỉnh AE tay qua V4L2 nhưng không có gimbal).
- **RunCam Thumb Pro / Thumb 2:** Loại vì góc siêu rộng `130°–145°` làm `fx` thấp (`403–597 px`), méo nặng `k1 ∈ [-0.30, -0.15]`, thiếu luồng trễ thấp.
- **OV9281 / IMX264:** Mốc tham chiếu Global Shutter (`0 ms` skew) cho hướng nâng cấp tương lai.

### 2.2. Mô hình gió Dryden, lực cản & suy giảm ảnh 2K
Áp dụng **MIL-HDBK-1797** cho tầng biên thấp (`h ≤ 1000 ft AGL`) với lực cản khí động học (`m = 1.651 kg, ρ = 1.2041 kg/m³, CdA = 0.060 m², c_ind = 0.24 N/(m/s)`):

$$F_{\text{drag}} = \frac{1}{2}\rho C_d A \, v^2 + c_{\text{ind}} \, v, \qquad \theta_{\text{tilt}} = \arctan\!\left(\frac{F_{\text{drag}}}{mg}\right)$$

Các yếu tố suy giảm đưa vào mô phỏng ảnh: mờ chuyển động PSF tuyến tính, méo **rolling shutter `~16 ms`**, rung góc, méo ống kính xuyên tâm `k1 = -0.045`, nhiễu cảm biến và bóng đổ thân drone (biểu đồ [fig3_wind_blur_noise_sensitivity.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/fig3_wind_blur_noise_sensitivity.png)).

### 2.3. Quy trình thực nghiệm 2 tầng (Monte Carlo → Gazebo `ogre2` & SITL có gió)
1. **Tầng 1 — Monte Carlo (4 thí nghiệm trên ảnh 2K):**
   - **Chọn từ điển** ([fig1_dictionary_benchmark.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/fig1_dictionary_benchmark.png)): **`DICT_ARUCO_MIP_36h12`** đứng #1 (`composite_score = 0.9198`, sửa `5` bit, `0.0%` FP nhiễu nền).
   - **Chọn bố cục & độ phủ độ cao** ([fig2_layout_altitude_coverage.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/fig2_layout_altitude_coverage.png)): **`L6` (7 tag 3 tầng)** tăng khóa tổng từ `61.3%` (`L4` gốc 5 tag `4x4_50`) lên **`90.2%`** (`+28.9 pp`), cận đích `≤ 8 cm` từ `16.7% → 82.0%`, dải khóa liên tục `[0.075, 12.0] m → [0.016, 12.0] m`.
   - **Chọn bộ giải PnP** ([fig4_pnp_pose_accuracy.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/fig4_pnp_pose_accuracy.png)): **`SOLVEPNP_SQPNP`** trên Board 3D không đồng phẳng triệt tiêu lật góc gương (`7.81% → 0.0%`).
   - **Chọn corner refinement:** `CORNER_REFINE_SUBPIX` (`18.68 ms/frame` @ 2K, đạt ngân sách `30 Hz`); `APRILTAG` chính xác hơn (`2.081` vs `4.623 mm`) nhưng chậm hơn (`34.07 ms/frame`).
2. **Tầng 2 — Gazebo Harmonic `ogre2` & SITL có gió `5.5 m/s @ 45°`, giật `1.5 m/s`** ([fig6_gazebo_wind_sitl_comparison.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/fig6_gazebo_wind_sitl_comparison.png), [fig7_optimal_dock_gazebo_views.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/fig7_optimal_dock_gazebo_views.png)):
   - Quét tĩnh 30 tư thế × 3 góc gió: khóa tổng `60.0% → 80.0%`, cận đích `≤ 8 cm` tăng `22.2% → 77.8%` (`3.5×`), sai số trung vị `12.68 → 7.982 mm`, `FP = 0`, thời gian xử lý `10.03 ms/frame`.
   - SITL có gió (`166` frame bay): khóa khi bay `99.4% → 100.0%`, đoạn thấp `0.015–0.30 m` tăng `83.3% → 100.0%`, độ cao khóa thấp nhất **`h_min: 6.65 → 3.18 cm`**.

---

## Giai đoạn 3 — Tính toán Cơ học Tiếp xúc & Tối ưu Đầu ra 2 (Bệ đáp & Tham số Bay)

### 3.1. Phân tích giải tích 3 điểm nghẽn của bệ đáp gốc (`landing_dock`)
Bệ đáp gốc (rãnh `78.26 mm`, cánh `30.0°`, gối cong `34.09° / 50.52° / 63.47°`, sàn góc `Z = 99.0 mm`, `μ = 0.40`) gặp 3 giới hạn vật lý:
1. **Trượt 1 điểm & tháp ma sát DART:**
   $$a_s = g(\sin\alpha - \mu\cos\alpha) > 0 \iff \mu_{\text{crit,1pt}} = \tan\alpha$$
   Với `α = 30.0°`, ngưỡng ngang thuần là `0.5773`, nhưng theo hướng chéo `45°` trong tháp ma sát DART giảm còn **`0.4082`** (chỉ dư `~2%` so với `μ = 0.40`). Nâng lên **`42.0°`** đưa biên an toàn lên `tan(42°)/0.40 = 2.251×` (PLA) và `4.093×` (PTFE).
2. **Kẹt 2 điểm (`WEDGED_WALL`, Whitney 1982):** Khi `asbuilt` (`81.24 mm > 78.26 mm`) gác kênh và chạm thành `50.52°` cùng lúc góc đối diện chạm đáy (`N_R ≈ 0.799 mg`), ma sát đáy kéo `μ_crit,lock` tụt xuống **`0.2045`** (`roll = 17.69°`) — dễ kẹt gấp ~6 lần so với mô hình 1 điểm.
3. **Giới hạn yaw, gimbal & xung roll lệch tâm (Stronge 2000/2018):**
   $$\psi_{\max} = \arcsin\!\left(\frac{W_{\text{slot}}}{\sqrt{L^2 + W^2}}\right) - \arctan\!\left(\frac{W}{L}\right)$$
   Rãnh gốc cho `ψ_max = 0.00°` (`asbuilt`) / `4.04°` (`cadtrue`); chúc mũi gimbal chạm đáy tại `+8.86°` (phẳng) / `+10.93°` (gác). Va chạm lệch tâm ở `v_z = 0.5 m/s` tạo xung quay `ω_x+ = +85.8°/s`, khiến drone lăn `17°–28°` và **quệt cánh 12" vào bệ góc `Z = 99 mm`**.

### 3.2. Quét biên Baseline & DoE Tối ưu Hình học
- **Baseline sweep (Gazebo DART, `real_time_factor = 0`):** quét **2,835 ca** trên `asbuilt` và `cadtrue`, cộng `788` ca độ nhạy ma sát `μ ∈ [0.20, 0.50]` — cho thấy hạ `μ` từ `0.50` xuống `0.20` mở rộng diện tích an toàn 2D `(dy, φ)` gấp **`6.1×`**.
- **Thiết kế thực nghiệm DoE (24 ứng viên: 18 Stage 1 + 6 Stage 1b):** đánh giá trên benchmark 44 ca (`22 asbuilt + 22 cadtrue`) và kiểm tra va chạm tĩnh toàn bộ khe hở → chọn `W_slot = 86.0 mm`, cánh phẳng đơn `42.0°`, `Y_cap = 180 mm`, hốc thoát gimbal `7 mm`, hạ 4 bệ góc xuống `Z = 80.36 mm`, phễu loe `±X` (`L = 510 mm`), phủ PTFE `μ_w = 0.22`.
  - Kết quả benchmark: Baseline `18/44` (`TIPPED = 14`) → Opt. PLA `29/44` (`TIPPED = 1`) → Opt. PTFE `32/44` (`TIPPED = 1`, **`-92.9%`**).
  - Xem biểu đồ so sánh hình học & biên an toàn: [dock_cross_section_comparison.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/dock_cross_section_comparison.png) và [before_vs_after_envelope.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/before_vs_after_envelope.png).

### 3.3. Phát hiện "Motor chống lại vách phễu" & Tối ưu Ngắt động cơ
Khi bay vòng kín **ArduPilot SITL `-I 2` (29 chuyến)**, nếu để động cơ chạy tới khi chạm hẳn (`h_cut = 0`), bộ điều khiển góc nghiêng liên tục bù ngược lại mặt phẳng cánh nghiêng, đẩy lệch PWM lên **`221–380 µs`** và làm kẹt thành (`9/17` ca bệ gốc thành công, `8` ca `WEDGED_WALL`).
- **Giải pháp:** Giảm tốc độ dọc cuối về `v_z = -0.25 m/s` (giảm `2×` xung quay lệch tâm) và **ngắt động cơ chủ động tại `h_cut = 0.04 m`** (MAVLink force-disarm `21196`) → `pwm_spread` tụt tức thời về **`0 µs`**, **`12/12` chuyến tối ưu đạt `0.00°` roll/pitch** ([sitl_cutoff_comparison.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/sitl_cutoff_comparison.png)).
- **Kiểm chứng độ tin cậy Monte Carlo `10,000` mẫu/ô** ([monte_carlo_reliability.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/monte_carlo_reliability.png)): chế độ *Tight* tăng từ `63.88% → 99.98%` (PTFE), *Moderate* `34.61% → 91.31%`, *Windy* `11.57% → 55.27%`.

---

## Giai đoạn 4 — Hợp nhất 2 Đầu ra & Các Lỗi Thực nghiệm Đã Xử lý

### 4.1. Ghép bộ tag `L6` lên hình học `landing_dock_optimal`
Sàn hốc thoát gimbal trên bệ tối ưu trải `X ∈ [+0.082, +0.210] m`, `|Y| ≤ 0.043 m`, `Z_top = 0.005 m`. Bố trí 3 tag đáy rãnh (`Z = 0.00520 m`) sao cho **không chồng lấn và không cắt mép bước `X = 0.082 m`**: `ID 6` (`30 mm` quad, `X ∈ [0.083, 0.113] m`), `ID 0` (`15 mm` quad, `X ∈ [0.11511, 0.13011] m`), `ID 5` (`52.5 mm` quad, `X ∈ [0.14175, 0.19425] m`). Bốn tag góc `ID 1..4` (`150 mm` quad) đặt khít trên 4 bệ góc hạ thấp `Z = 0.08056 m`.

### 4.2. Hai lỗi phần mềm thực tế phát hiện & xử lý khi chạy vòng kín
1. **OpenCV 5.0 `SOLVEPNP_IPPE_SQUARE` lỗi xoay ở góc thẳng đứng:** Khi chỉ còn thấy duy nhất `ID 0` ở `h < 5.5 cm`, `IPPE_SQUARE` trả ma trận quay sai (`pnp_h = -0.0029 m`). Chuyển sang **`cv2.SOLVEPNP_SQPNP`** cho cả 1 tag và nhiều tag → sai số unit test `< 1 µm` mọi góc nghiêng, sai số bay thực tế tại điểm ngắt **`< 1 mm`** (`0.8 mm / 0.5 mm`).
2. **OpenCV `cv2` gây crash Qt5 của Gazebo Harmonic:** `import cv2` tự chèn `QT_QPA_PLATFORM_PLUGIN_PATH=.../cv2/qt/plugins` khiến `gz sim -r` nạp nhầm `libqxcb.so` và bị `SIGABRT`. Sửa bằng cách lưu `ORIG_ENV` trước `import cv2` và lọc sạch biến Qt qua `make_gz_env()` trước khi gọi `gz sim`.

---

## Tài liệu Tham khảo Học thuật & Công nghiệp

1. Garrido-Jurado, S., et al. (2014). *Automatic generation and detection of highly reliable fiducial markers under occlusion.* Pattern Recognition, 47(6), 2280–2292. [doi:10.1016/j.patcog.2014.01.005](https://doi.org/10.1016/j.patcog.2014.01.005)
2. Garrido-Jurado, S., et al. (2016). *Generation of fiducial marker dictionaries using mixed integer linear programming.* Pattern Recognition, 51, 481–491. [doi:10.1016/j.patcog.2015.09.023](https://doi.org/10.1016/j.patcog.2015.09.023)
3. Romero-Ramirez, F. J., et al. (2018). *Speeded up detection of squared fiducial markers.* Image and Vision Computing, 76, 38–47. [doi:10.1016/j.imavis.2018.05.004](https://doi.org/10.1016/j.imavis.2018.05.004)
4. Wang, J., & Olson, E. (2016). *AprilTag 2: Efficient and robust fiducial detection.* IEEE/RSJ IROS. [doi:10.1109/IROS.2016.7759617](https://doi.org/10.1109/IROS.2016.7759617)
5. Krogius, M., et al. (2019). *Flexible Layouts for Fiducial Tags.* IEEE/RSJ IROS. [doi:10.1109/IROS40897.2019.8967787](https://doi.org/10.1109/IROS40897.2019.8967787)
6. Collins, T., & Bartoli, A. (2014). *Infinitesimal Plane-Based Pose Estimation.* IJCV, 109, 252–286. [doi:10.1007/s11263-014-0725-5](https://doi.org/10.1007/s11263-014-0725-5)
7. Terzakis, G., & Lourakis, M. (2020). *A Consistently Fast and Globally Optimal Solution to the Perspective-n-Point Problem (SQPnP).* ECCV 2020, pp. 478–494. [doi:10.1007/978-3-030-58452-8_28](https://doi.org/10.1007/978-3-030-58452-8_28)
8. Kalaitzakis, M., et al. (2021). *Fiducial Markers for Pose Estimation: Overview, Applications and Experimental Comparison.* J. Intell. Robot. Syst., 101(71). [doi:10.1007/s10846-020-01307-9](https://doi.org/10.1007/s10846-020-01307-9)
9. Zhang, Z. (2000). *A flexible new technique for camera calibration.* IEEE TPAMI, 22(11), 1330–1334. [doi:10.1109/34.888718](https://doi.org/10.1109/34.888718)
10. Galimov, M., Fedorenko, R., & Klimchik, A. (2020). *UAV Positioning Mechanisms in Landing Stations: Classification and Engineering Design Review.* Sensors, 20(13), 3648. [doi:10.3390/s20133648](https://doi.org/10.3390/s20133648)
11. Tian, X., et al. (2026). *Cone-Sleeve-Based Vertically Stackable Multirotor UAV Swarm System for Vehicle-Mounted Launch and Landing.* Drones, 10(9), 640. [doi:10.3390/drones10090640](https://doi.org/10.3390/drones10090640)
12. Simunovic, S. N. (1975). *Force Information in Assembly Processes.* 5th ISIR, pp. 415–431.
13. Whitney, D. E. (1982). *Quasi-Static Assembly of Compliantly Supported Rigid Parts.* ASME J. Dyn. Syst. Meas. Control, 104(1), 65–77. [doi:10.1115/1.3149634](https://doi.org/10.1115/1.3149634)
14. Stronge, W. J. (2000; 2nd ed. 2018). *Impact Mechanics.* Cambridge University Press. [doi:10.1017/9781139050227](https://doi.org/10.1017/9781139050227)
15. Stoimenov, N., et al. (2024). *Static and Kinetic Friction of 3D Printed Polymers and Composites.* Tribology in Industry, 46(1), 97–106. [doi:10.24874/ti.1546.08.23.10](https://doi.org/10.24874/ti.1546.08.23.10)
16. Şirin, Ş., Aslan, E., & Akincioğlu, G. (2023). *Effects of 3D-printed PLA material with different filling densities on coefficient of friction performance.* Rapid Prototyping Journal, 29(1), 157–165. [doi:10.1108/RPJ-03-2022-0081](https://doi.org/10.1108/RPJ-03-2022-0081)
17. U.S. DoD (1997). *MIL-HDBK-1797 (Dryden Low-Altitude Atmospheric Disturbance Model).*
18. SIYI Technology. *SIYI A8 Mini Datasheet.* [shop.siyi.biz/products/siyi-a8-mini](https://shop.siyi.biz/products/siyi-a8-mini)

---

## Danh mục Tham số `PROVISIONAL` Cần Đo Hiệu chỉnh Thực tế
- Khối lượng thật (`1.651 kg`), trọng tâm CoM & ma trận quán tính `xb_drone`.
- Hệ số ma sát trượt thực tế trên bản in 3D & băng dán PTFE (`μ_PLA = 0.40/0.45`, `μ_PTFE = 0.22`) và hệ số phục hồi (`e = 0.05`).
- Bề rộng va chạm đáy thân `xb_drone` (`81.24 mm` hộp hiện tại vs `65.89 mm` CAD thật).
- Ma trận nội/ngoại tham số & độ méo thật của camera `CAM_2K` (hiệu chuẩn ChArUco).
- Hệ số khí động hiệu ứng mặt đất & gió phản lòng phễu V `42°` của [RotorGroundEffectPlugin.cc](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/plugins/rotor_ground_effect/RotorGroundEffectPlugin.cc) (`thrust_coeff_kt`, `k_ige`, `k_body_fountain`, `delta_f_max`, `k_recirc`, `recirc_*`, `k_turb`, `turb_sigma_*`) — tất cả hiện là **`PROVISIONAL`**. Xem đầy đủ phương trình, trích dẫn DOI, và kết quả kiểm thử A/B/C tại [GROUND_EFFECT_REPORT.md](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/GROUND_EFFECT_REPORT.md).

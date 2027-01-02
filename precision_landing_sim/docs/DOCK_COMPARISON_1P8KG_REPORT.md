# Báo cáo So sánh Dock Cũ PLA vs Dock Tối ưu PLA (`mass = 1.800 kg`, Dock Xéo `(3.20, 1.40, +30°)`)

Báo cáo tổng hợp đầy đủ kết quả mô phỏng 2 tầng (**1,140 ca quét Gazebo Harmonic 8.15.0 DART `1000 Hz`** + **8 chuyến bay đối đầu ArduPilot SITL**) tại tổng khối lượng drone mới **`1.800 kg`** (cập nhật trong [models/xb_drone/model.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/models/xb_drone/model.sdf)) và bố trí **bệ đáp xéo không lý tưởng** tại `(3.20, 1.40, 0.0) m, yaw = +30.0°` trong [worlds/precision_landing.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/worlds/precision_landing.sdf).

> **Phạm vi theo yêu cầu:** So sánh **chỉ 2 dock vật liệu PLA** (cô lập hiệu quả hình học, không đưa lớp phủ PTFE vào bảng so sánh):
> - **Dock cũ PLA (`baseline_pla`):** [models/landing_dock_baseline/model.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/models/landing_dock_baseline/model.sdf) (tái dựng từ [Be_dap_chinh_goc.STEP](file:///home/nxd/precision_landing_project_docs/Be_dap_chinh_goc.STEP): rãnh `78.26 mm`, cánh `30.0°` + gối cong `34.09° / 50.52° / 63.47°`, 4 bệ góc `Z = 99.0 mm`, `μ = 0.40`, `e = 0.05` `PROVISIONAL`, 7 tag `DICT_ARUCO_MIP_36h12`).
> - **Dock tối ưu PLA (`optimal_pla`):** hình học [models/landing_dock_optimal/model.sdf](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/models/landing_dock_optimal/model.sdf) (rãnh `86.0 mm`, cánh phẳng đơn `42.0°`, miệng đón `±180 mm`, dài `510 mm` có loe `±X`, hốc gimbal `7 mm`, 4 bệ góc `Z = 80.36 mm`) với ma sát PLA (`μ_wing = 0.40`, `μ_floor = 0.45`, `e = 0.05` `PROVISIONAL`).

---

## 1. Cấu hình `xb_drone` @ `1.800 kg` & Bố trí Thế giới Xéo

- **Phân bổ khối lượng mới (`PROVISIONAL`):** `base_link = 1.649 kg` (scale đều tensor quán tính theo hệ số `1.649 / 1.500 = 1.099333`: `ixx = 0.009568`, `iyy = 0.016887`, `izz = 0.020154`), giữ `imu_link = 0.050 kg`, `camera_link = 0.001 kg`, `4 × rotor = 0.100 kg` → **tổng chính xác `1.800 kg`**.
  - Tổ hợp toàn xe (dùng cho Tầng A rigid-body DART): `COM = (0.009303, 0.000101, 0.062065) m`, `I_xx = 0.014131`, `I_yy = 0.022221`, `I_zz = 0.027105 kg·m²`.
- **Ga treo thực tế SITL (`580 rad/s`):** tăng nhẹ từ **`37.31%`** (`1.651 kg`) lên **`38.75%–38.96%`** (`1.800 kg`, `T/W ≈ 2.38`), bay ổn định không cần đổi thông số động cơ.
- **Bố trí xéo không lý tưởng:** Bãi đáp chữ H + `xb_drone` tại `(0, 0, 0.002), yaw = 0°` (hướng `+X`); Dock tại **`(3.20, 1.40, 0.0), yaw = +30.0°` CCW** (`yaw_ned = +60.0°`), khoảng cách chéo `3.49 m` (ảnh [world_overview.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/world_overview.png)).

---

## 2. Tầng A — Giới hạn 1D & Bản đồ 2D (Gazebo Harmonic DART `1000 Hz`, `N = 1,140` ca)

Dữ liệu thô: [envelope_comparison_1p8kg.json](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/comparison_1p8kg/envelope_comparison_1p8kg.json) · [raw_envelope_cases_1p8kg.csv](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/comparison_1p8kg/raw_envelope_cases_1p8kg.csv)

> **Điều kiện quét:** `h_rel = 0.04 m` trên sàn khe rãnh, `v_z = -0.25 m/s` (mô phỏng ngay sau khi cắt motor tại `h_cut = 0.04 m`), plugin C++ `1000 Hz` kiểm tra **từng bước `1 ms`** cả 4 góc đáy `gimbal_camera_box` và 48 điểm vành cánh 12 inch. Ngưỡng `SUCCESS_CENTERED`: `|roll|, |pitch| ≤ 5.0°`, `|dy_f| ≤ 10 mm`, `|dx_f| ≤ 70 mm`, `max_abs_roll/pitch ≤ 20°`, `0` gimbal strike, `0` prop strike.

### 2.1. Bảng Giới hạn An toàn Liên tục 1D (`asbuilt 81.24 mm` trừ dòng ghi chú)

| Biến quét (dải quét, bước) | Dock cũ PLA (`78.26 mm / 30°`) | Dock tối ưu PLA (`86.0 mm / 42°`) | Nhận xét & Cơ chế lỗi chính |
| :--- | :---: | :---: | :--- |
| **Góc Yaw `ψ`** (`±25°`, `2.5°`) | **`[-7.5°, +7.5°]`** (`42.9%`) | **`[-17.5°, +17.5°]`** (`71.4%`) | **Gấp `2.33×`!** Dock cũ chạm gimbal ở `±10°..±12.5°` |
| **Góc Roll `φ` @ `dy=0`** (`±30°`, `2.5°`) | **`[-17.5°, +17.5°]`** (`60.0%`) | **`[-20.0°, +20.0°]`** (`68.0%`) | Tăng `+2.5°` mỗi bên *(vượt `±20°` vẫn tự hạ về `fy ≈ 2 mm`, `p_clr > +36 mm` trên dock tối ưu)* |
| **Góc Roll `φ` @ `dy=+40 mm`** (`±20°`, `2.5°`) | **`KHÔNG CÓ (0/17 = 0%)`** | **`[-20.0°, +17.5°]`** (`94.1%`) | Điểm khác biệt lớn nhất khi hạ cánh lệch ngang! |
| **Góc Pitch `θ` @ `dy=0`** (`±25°`, `2.5°`) | `[-17.5°, +17.5°]` (`71.4%`) | `[-17.5°, +17.5°]` (`71.4%`) | Tại `+20°`, dock tối ưu giữ khe hở gimbal **`8.58 mm`** vs dock cũ chỉ **`2.23 mm`** |
| **Lệch ngang `dy`** (`±160 mm`, `10 mm`) | **`[-10, +10] mm`** (`9.1%`) | **`[-50, +100] mm`** (`60.6%`)* | **Gấp `6.7×–7.5×`!** *(Xem ghi chú `*` bên dưới)* |
| **Lệch dọc `dx`** (`±160 mm`, `10 mm`) | `[-70, +70] mm` (`45.5%`) | `[-70, +70] mm` (`45.5%`) | Ngang nhau theo ngưỡng đặt `±70 mm` |
| **Vận tốc dọc `v_z` @ `dy=0`** (`-1.5..-0.1 m/s`) | `[-1.5, -0.1] m/s` (`100%`) | `[-1.5, -0.1] m/s` (`100%`) | Ổn định ở đúng tâm |
| **Vận tốc dọc `v_z` @ `dy=+40 mm`** (`-1.5..-0.1 m/s`) | **`KHÔNG CÓ (0/15 = 0%)`** | **`[-1.5, -0.1] m/s`** (`100%`) | Dock cũ kẹt/lật ở mọi tốc độ khi lệch `+40 mm` |
| **Vận tốc ngang `v_y` / dọc `v_x`** (`±1.0 m/s`) | `[-1.0, +1.0] m/s` (`100%`) | `[-1.0, +1.0] m/s` (`100%`) | Ổn định tại `dy = 0` |
| *Tham khảo `cadtrue 65.89 mm`: `dy`* | `[-30, +30] mm` (`21.2%`) | `[-10, +10] mm` (**`75.8%`**)** | Xem ghi chú `**` bên dưới |
| *Tham khảo `cadtrue 65.89 mm`: `ψ`* | `[-5.0°, +5.0°]` (`42.9%`) | **`[-15.0°, +17.5°]`** (`66.7%`) | Gấp **`3.25×`** |

> **Ghi chú trung thực từ CSV thô (`raw_envelope_cases_1p8kg.csv`):**
> - `*` Trên `optimal_pla` (`asbuilt`), tại `dy = -60 mm` drone dừng an toàn (`roll = -3.07°`, `g_clr = +9.02 mm`, `p_clr = +42.98 mm`) nhưng lệch **`fy = -10.7 mm`** (vượt `0.7 mm` ngưỡng nghiêm ngặt `±10.0 mm`) nên bị gắn `WEDGED_WALL`, cắt đứt dải liên tục ở `-50 mm` dù các điểm **`-70..-100 mm`** vẫn xanh `SUCCESS_CENTERED`! Nếu tính theo độ ổn định không lật/không quệt cánh/gimbal thì dải rộng đạt **`[-100, +100] mm`**.
> - `**` Với `cadtrue` (`65.89 mm` < rãnh `86.0 mm`), tại `dy = ±20 mm` drone nằm yên phẳng nhưng lệch `fy = ±13.3 mm` (`roll = ±2.6°`) nên bị cắt dải liên tục dù tổng số ca thành công vẫn đạt **`25/33 = 75.8%`** (gấp `3.57×` dock cũ `21.2%`).

![So sánh giới hạn 1D ở 1.800 kg](figures/fig_1p8kg_1d_limits_comparison.png)

### 2.2. Bản đồ Ghép 2D (`asbuilt 81.24 mm`, `mass = 1.800 kg`)

| Bản đồ ghép 2D | Dock cũ PLA | Dock tối ưu PLA | Mức tăng | Phân rã lỗi chính (Dock cũ → Dock tối ưu) |
| :--- | :---: | :---: | :---: | :--- |
| **`(dy, roll)`** (`N = 117`) | `14/117` (**`12.0%`**) | **`80/117` (`68.4%`)** | **`5.71×`** | `TIPPED/PROP`: `94 → 34` · `WEDGED`: `9 → 3` |
| **`(dy, yaw)`** (`N = 99`) | `12/99` (**`12.1%`**) | **`54/99` (`54.6%`)** | **`4.50×`** | `TIPPED/PROP`: `44 → 0` · `WEDGED`: `27 → 16` · `GIMBAL`: `16 → 29` |
| **`(dy, v_z)`** (`N = 78`) | `6/78` (**`7.7%`**) | **`60/78` (`76.9%`)** | **`10.0×`** | `TIPPED/PROP`: `60 → 12` · `WEDGED`: `12 → 6` |

![Bản đồ nhiệt 2D ở 1.800 kg](figures/fig_1p8kg_2d_heatmaps_comparison.png)

---

## 3. Tầng B — Bay Đối đầu ArduPilot SITL (`mass = 1.800 kg`, Dock Xéo `(3.20, 1.40, +30°)`)

Dữ liệu thô: [sitl_comparison_1p8kg.json](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/comparison_1p8kg/sitl_comparison_1p8kg.json)

| Dock | Kịch bản | Ga treo | `h_cut` (mm) | `dy_cut` (mm) | Sai số cuối `(x, y)` (mm) | `yaw_err` | `roll / pitch` cuối | `PWM spread` max | Tags / FP |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `baseline_pla` | `oblique_aruco_mission` | `38.88%` | `29.5` | `+2.1` | `(-3.9, -0.1)` | `+0.00°` | `-0.39° / +0.00°` | `0 µs` | **`0..6` / `0`** |
| `optimal_pla` | `oblique_aruco_mission` | `38.87%` | `29.7` | `+6.1` | `(+7.7, +2.4)` | `+0.00°` | **`+0.00° / +0.00°`** | `0 µs` | **`0..6` / `0`** |
| `baseline_pla` | `dy40_cut004` | `38.75%` | `40.1` | `+31.4` | `(-0.3, +0.2)` | `+0.00°` | `+0.50° / -0.00°` | `90 µs` | — |
| `optimal_pla` | `dy40_cut004` | `38.78%` | `36.2` | `+39.0` | `(-3.0, +2.1)` | `+0.20°` | **`+0.00° / +0.00°`** | **`30 µs`** | — |
| `baseline_pla` | `dy40_yaw10_cut004` | `38.96%` | `39.6` | `+26.2` | `(-8.4, +0.0)` | `-0.00°` | `+0.12° / +0.00°` | `104 µs` | — |
| `optimal_pla` | `dy40_yaw10_cut004` | `38.96%` | `39.1` | `+37.8` | `(-7.2, +1.9)` | `-0.18°` | **`+0.00° / +0.00°`** | `154 µs` | — |
| `baseline_pla` | `dy40_nocut` *(không cắt ga)* | `38.78%` | `44.7` | `+38.2` | `(+0.6, -0.4)` | `+0.00°` | **`-1.13° / +0.00°`** | `144 µs` | — |
| `optimal_pla` | `dy40_nocut` *(không cắt ga)* | `38.91%` | `31.7` | `+37.6` | `(-2.0, -2.1)` | `+0.12°` | **`+0.00° / +0.00°`** | **`289 µs`** | — |

**Nhận xét chính từ Tầng B:**
1. **Dẫn đường thị giác xéo `(3.20, 1.40, +30°)` hoạt động hoàn hảo trên cả 2 dock:** drone cất cánh từ bãi H hướng `0°`, bay chéo `3.49 m`, tự khóa đủ **7/7 tag `DICT_ARUCO_MIP_36h12` (`0` FP)**, tự xoay đúng `30°` để triệt tiêu sai lệch yaw về **`0.00°`**, đáp sai số dưới `8 mm`.
2. **Độ phẳng khi đậu:** Trên **dock tối ưu PLA**, **4/4 chuyến đều phẳng tuyệt đối `0.00° / 0.00°`**. Trên **dock cũ PLA**, mọi chuyến đều bị **nghiêng nhẹ `-1.13°..+0.50°`** do hộp đáy `81.24 mm` lớn hơn rãnh `78.26 mm` (gác kênh).
3. **Bắt buộc cắt motor chủ động `h_cut = 0.04 m` ở `1.800 kg`:** Khi không cắt ga (`dy40_nocut`), `optimal_pla` bị lệch PWM lên **`289 µs`** (so với **`30 µs`** khi cắt ga — gấp `9.6×`!), và `baseline_pla` tăng lên `144 µs`.

![So sánh chuỗi thời gian SITL 1.800 kg](figures/fig_1p8kg_sitl_side_by_side.png)

- Ảnh 3rd-person sau khi đậu (`dy = +40 mm, h_cut = 4 cm`): [sitl_baseline_pla_dy40.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/comparison_1p8kg/captures/sitl_baseline_pla_dy40.png) vs [sitl_optimal_pla_dy40.png](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/comparison_1p8kg/captures/sitl_optimal_pla_dy40.png).
- *(Lưu ý đồ họa nhỏ ở `sitl_baseline_pla_dy40.png`: file STL visual tái dựng nhanh từ `Be_dap_chinh_goc.STEP` có một số mặt hở/ngược pháp tuyến ở cạnh vách trong, trong khi 17 khối va chạm hộp giải tích của dock cũ vẫn đặc và chính xác tuyệt đối 100%.)*

---

## 4. Ảnh hưởng của Tăng Khối lượng (`1.651 kg → 1.800 kg`, `+9.0%`)

- **Ga treo SITL:** `37.31% → 38.75%–38.96%` (`+1.5%..+1.7%`), hoàn toàn an toàn với giới hạn động cơ `580 rad/s`.
- **So với mốc `1.651 kg` (cùng vật liệu PLA):**
  - **Dock tối ưu PLA** vẫn vượt trội hoàn toàn: tăng mạnh biên **yaw** (`±17.5°` vs `±7.5°` dock cũ), giữ **roll @ `dy=+40 mm`** ở `[-20°, +17.5°]` (dock cũ `0%`), **2D `(dy, vz)` gấp `10.0×`**.
  - **Dock cũ PLA** vẫn bị đúng 3 nút thắt gốc: kẹp rãnh `78.26 mm` (`dy = ±10 mm`), kẹt thành khi lệch `≥ 20 mm`, chạm gimbal khi `yaw ≥ ±10°`.

---

## 5. Khuyến nghị Chốt & Lệnh Chạy Xem Trực tiếp

**Hành lang vận hành khuyến nghị ở `mass = 1.800 kg` (với dock tối ưu PLA):**
- **Yaw `|ψ|`:** tối ưu `0°`, an toàn **`≤ ±10°`** *(biên 1D cực đại `±17.5°`)*
- **Roll `|φ|`:** tối ưu `0°`, an toàn **`≤ ±10°`** *(biên 1D cực đại `±20°`)*
- **Pitch `|θ|`:** tối ưu `-1°..-2°` FLU, an toàn **`≤ ±5°`** *(giới hạn cứng lý thuyết gimbal `+13.57°`)*
- **Vị trí `(dx, dy)`:** tối ưu `(0, 0)`, an toàn **`|dx| ≤ 60 mm`, `|dy| ≤ 50 mm`** *(không lật/quệt tới `±100 mm`)*
- **Vận tốc cuối & ngắt ga:** **`v_z = -0.25 m/s`**, **`|v_xy| ≤ 0.25 m/s`**, **cắt motor `h_cut = 0.04 m`**.

```bash
# Xem trực tiếp trên GUI dock xéo (3.20, 1.40, +30°) ở mass = 1.800 kg:
./precision_landing_sim/scripts/run_demo_output2_dock_flight.sh --dock baseline                # Dock cũ PLA
./precision_landing_sim/scripts/run_demo_output2_dock_flight.sh --dock optimal --friction pla  # Dock tối ưu PLA
./precision_landing_sim/scripts/run_optimal_mission.sh                                         # Kịch bản hợp nhất ArUco xéo 30°
```

*(Tất cả thông số khối lượng `1.800 kg`, quán tính, `μ_PLA = 0.40/0.45`, `e = 0.05` đều là `PROVISIONAL` — cần đo thực nghiệm khi lắp phần cứng thật.)*

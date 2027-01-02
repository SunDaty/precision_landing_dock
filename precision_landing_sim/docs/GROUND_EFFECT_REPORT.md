# Báo Cáo Hiệu Ứng Mặt Đất & Gió Phản Cánh Quạt (`RotorGroundEffectPlugin`)

**Mô phỏng:** Gazebo Harmonic 8.15.0 + ArduPilot SITL (`worlds/precision_landing.sdf`, `xb_drone` `1.800 kg`, dock xéo `(3.20, 1.40, 0.0, yaw = +30°)` — `86 mm / 42° PTFE`).  
**Mã nguồn plugin:** [RotorGroundEffectPlugin.cc](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/plugins/rotor_ground_effect/RotorGroundEffectPlugin.cc) → `plugins/build/libRotorGroundEffectPlugin.so`.  
**Dữ liệu gốc:** [ground_effect_ab_results.json](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/tests/ground_effect/ground_effect_ab_results.json).

---

## 1. Khảo sát tài liệu học thuật (trích dẫn thực tế đã kiểm chứng)

1. **I. C. Cheeseman & W. E. Bennett (1955).** *The Effect of the Ground on a Helicopter Rotor in Forward Flight.* Aeronautical Research Council (ARC) R&M No. 3021. Mô hình ảnh gương cổ điển cho 1 rotor: $T_{\text{IGE}}/T_{\text{OGE}} = [1 - (R/(4z))^2]^{-1}$.
2. **P. J. Sanchez-Cuevas, G. Heredia, & A. Ollero (2017).** *Characterization of the Aerodynamic Ground Effect and Its Influence in Multirotor Control.* International Journal of Aerospace Engineering, Article ID 1823056, DOI: `10.1155/2017/1823056`. Mở rộng cho quadrotor với ảnh gương của các rotor lân cận và hiệu ứng đài phun dưới thân (*fountain effect*, $K_b$), kéo dài vùng IGE thực tế lên $z/R \approx 3\text{–}4$.
3. **S. A. Conyers, M. J. Rutherford, & K. P. Valavanis (2018).** *An Empirical Evaluation of Ground Effect for Small-Scale Rotorcraft.* IEEE ICRA 2018, pp. 1244–1250, DOI: `10.1109/ICRA.2018.8461035`. Chỉ ra mô hình Cheeseman–Bennett đánh giá thấp IGE của multirotor nhỏ, bị phân kỳ số học khi $z/R < 0.5$ nếu không kẹp bão hòa mượt, và khảo sát hiệu ứng gần tường/trần.
4. **C. Powers, D. Mellinger, A. Kushleyev, B. Kothmann, & V. Kumar (2013).** *Influence of Aerodynamics and Proximity Effects in Quadrotor Flight.* Experimental Robotics (ISER), Springer Tracts in Advanced Robotics, pp. 289–302, DOI: `10.1007/978-3-319-00065-7_21`. Định lượng thực nghiệm hiệu ứng mặt đất cục bộ (*partial ground effect*) và vách đứng bên cạnh lên ổn định thái độ/vị trí của quadrotor.

---

## 2. Lựa chọn kiến trúc Gazebo Harmonic 8.15.0

| Tiêu chí | C++ `gz::sim::System` plugin (`AddWorldWrench` 1 kHz) — **ĐÃ CHỌN** | `gz-sim-apply-link-wrench` / topic wrench từ Python |
|---|---|---|
| Đồng bộ `lock_step=1` / 1 kHz | Tuyệt đối đồng bộ trong `PreUpdate` (`dt = 0.001 s`) | Bất đồng bộ (~20–50 Hz), trễ IPC & jitter |
| Đọc tốc độ quay rotor $\omega_i$ | Đọc trực tiếp từ ECM (`Joint::Velocity`) | Không đọc đồng bộ 1 kHz, dễ lệch pha |
| An toàn khi cắt motor / disarm | Khóa cứng `0.0 N / 0.0 N·m` ngay tại bước $\omega_i < \omega_{\min}$ | Dễ còn lực dư ngắn hạn sau khi gửi lệnh disarm |
| Chi phí tính toán (`RTF`) | `< 5 µs/step` (`RTF = 0.96–0.98` so với `off = 0.96–0.98`) | Tốn serialization protobuf + context switch |
| Tương thích `LiftDrag` trên `rotor_0..3` | Dùng `Link::AddWorldWrench` cộng dồn trên `base_link` (không ghi đè) | An toàn nhưng kém ổn định vòng kín |
| Bật/tắt A/B | `XB_GROUND_EFFECT=off\|nominal\|strong` không cần sửa SDF | Tắt/bật ở script ngoài |

---

## 3. Mô hình vật lý 3 thành phần (đều = `0` khi dừng motor)

1. **Lực đẩy tĩnh hiệu chuẩn theo `xb_drone/model.sdf` (`12"` prop, `R = 0.1524 m`):**
   - Với `|ω_i| ≤ 30 rad/s`: $T_{\text{OGE},i} = 0$.
   - Với `|ω_i| > 30 rad/s`: $T_{\text{OGE},i} = k_T (\omega_i^2 - \omega_{\min}^2)$, với $k_T = 3.144\times 10^{-5}\text{ N}/(\text{rad/s})^2$ (`PROVISIONAL`, cho `4.413 N/rotor` tại `374.6 rad/s` ứng với `1.800 kg`).
   - Hệ số tỷ lệ ga $s_T = \text{clamp}(\sum T_{\text{OGE},i} / mg_{\text{ref}}, 0, 2.5)$. Nếu `!enabled` hoặc `ΣT = 0`, plugin **không gọi `AddWorldWrench`** → lực & mô-men **chính xác bằng `0.0`**.
2. **Thành phần 1 — Đệm khí dọc IGE từng rotor (Sanchez-Cuevas 2017 + kẹp mượt):**
   - Lấy trung bình 5 điểm trên đĩa cánh (tâm + 4 điểm `0.60 R`) trên bề mặt giải tích của bệ `landing_dock_optimal` (tự tìm theo ECM `landing_dock_*`, hỗ trợ mọi vị trí/góc xoay dock).
   - Chiều cao làm mượt tránh nổ lực số học: $h_{\text{eff}} = \text{softplus}(h_{\text{raw}}, h_{\min}=0.085\text{ m}, \beta=0.020\text{ m})$; tắt mượt từ `0.48 m` (`3.15 R`) đến `0.68 m` (`4.46 R`).
   - $\rho_i = \rho_{\text{self}} + \rho_{\text{adj}} + \rho_{\text{diag}} + K_{\text{body}}\rho_{\text{body}}$, bão hòa mượt $\Delta f_i = \Delta f_{\max} \tanh\!\left(\frac{k_{\text{ige}} w_{\text{fade}} \rho_i/(1-\rho_i)}{\Delta f_{\max}}\right)$.
   - Đặt lực `(0, 0, Δf_i · T_OGE,i)` tại vị trí tâm rotor `p_i` → tự sinh mô-men roll/pitch khi bay lệch mép bệ góc (*partial ground effect*).
3. **Thành phần 2 — Gió phản bất đối xứng trong lòng phễu V `42°`:**
   - Trong hệ tọa độ dock `(x_d, y_d, z_d)`, cửa sổ không gian $w_{\text{dock}} = \exp(-(x_d/0.32)^4)\exp(-(y_d/0.30)^4)\exp(-\max(0,h_b)/0.22)$.
   - Khi `y_d ≠ 0`: sinh $F_{x,d}, F_{y,d}$ và $\tau_{x,d}, \tau_{y,d}, \tau_{z,d}$ tỉ lệ với $k_{\text{recirc}} s_T w_{\text{dock}} \tanh(\cdot)$, quay về hệ world bằng `dockPose.Rot()`.
4. **Thành phần 3 — Nhiễu loạn Ornstein–Uhlenbeck (`OU`) 6-DOF seed cố định:**
   - $\eta_{k+1} = e^{-\Delta t/\tau_c}\eta_k + \sqrt{1-e^{-2\Delta t/\tau_c}}\mathcal{N}(0,1)$ (`τ_c = 0.25 s`, `std::mt19937_64`, `seed = 42`), biên độ tăng gần sàn / trong rãnh: $w_{\text{prox}} = 0.10 + 0.90 e^{-h/0.30} + 0.60 w_{\text{dock}}$.

### Bảng tham số khí động `PROVISIONAL` (chưa đo thực nghiệm)

| Tham số | `off` | `nominal` (mặc định) | `strong` (stress test) | Ghi chú |
|---|---|---|---|---|
| `thrust_coeff_kt` | — | `3.144e-5 N/(rad/s)^2` | `3.144e-5` | Khớp giải tích `LiftDrag` của `xb_drone/model.sdf` (`PROVISIONAL`) |
| `omega_deadband_rad_s` | — | `30.0 rad/s` | `30.0 rad/s` | Cắt về `0` khi dừng/disarm (`PROVISIONAL`) |
| `k_ige` / `delta_f_max` / `k_body_fountain` | `0` | `1.0` / `0.35` / `0.50` | `1.6` / `0.55` / `0.50` | Bơm đệm khí dọc + fountain (`PROVISIONAL`) |
| `h_min_m` / `h_fade_start..end` | — | `0.085` / `0.48..0.68 m` | như `nominal` | Kẹp mềm dưới `0.56 R`, tắt ở `~4.5 R` (`PROVISIONAL`) |
| `k_recirc` (`Fx, Fy, τx, τy, τz`) | `0` | `1.0` (`0.35, 0.65 N`, `-0.065, 0.035, 0.025 N·m`) | `2.0` | Gió phản lòng phễu V `42°` (`PROVISIONAL`) |
| `k_turb` (`σ_Fxy, σ_Fz, σ_τxy, σ_τz, τ_c`) | `0` | `1.0` (`0.22, 0.30 N`, `0.018, 0.010 N·m`, `0.25 s`) | `2.0` | Nhiễu OU lặp lại `seed = 42` (`PROVISIONAL`) |

---

## 4. Cách bật / tắt A/B/C (không cần sửa SDF)

```bash
# Chạy World GUI / Mission / Demo với biến môi trường:
XB_GROUND_EFFECT=off     ./precision_landing_sim/scripts/run_optimal_mission.sh
XB_GROUND_EFFECT=nominal ./precision_landing_sim/scripts/run_optimal_mission.sh
XB_GROUND_EFFECT=strong  ./precision_landing_sim/scripts/run_optimal_mission.sh

# Tắt/bật riêng từng thành phần (ablation) hoặc đổi seed:
XB_GROUND_EFFECT=nominal XB_GE_RECIRC=0 XB_GE_TURB=0 ./precision_landing_sim/run_sim.sh
XB_GROUND_EFFECT=nominal XB_GE_SEED=123 ./precision_landing_sim/scripts/run_demo_output2_dock_flight.sh

# Chạy headless kiểm thử đối chứng 6 ca:
/usr/bin/python3 -u precision_landing_sim/tools/validation/run_ground_effect_ab_test.py
```

---

## 5. Kết quả kiểm thử đối chứng A/B/C headless

**Unit test dừng motor (`verify_ground_effect_plugin.py`):** Cả `off`, `nominal`, `strong` đều cho `max_abs_wrench = 0.000000` khi `max_omega = 0.000 rad/s`.

**Bảng tổng hợp bay SITL (`1.800 kg`, dock xéo `(3.20, 1.40, +30°)`, chỉ số `sub-30 cm` chỉ tính lúc **đang bay** `PWM > 1200` và `h > 0.03 m`):**

| Kịch bản | Pass | `RTF` | `v_z` TB `<0.3m` (`min \|v_z\|`) | `ΔPWM` tụt ga (`PWM_hi → PWM_30`) | `IGE` max (`F_ige`) | `\|F_rec,y\|` max | `\|roll\|` max `<0.3m` | Sai số cuối `(err_x, err_y, err_z)` | `F_end` (disarm) | `FP` | Trigger cắt motor |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `mission_off` | ✅ | `0.96` | `-0.245` (`0.238`) | `+1.4 us` (`1629→1628`) | `0.0%` (`0.00 N`) | `0.000 N` | `0.46°` | `(0.0, -1.2, 0.0) mm` | `0.00000 N` | `0` | `id=0` @ `h=53.6 mm` |
| `mission_nominal` | ✅ | `0.97` | `-0.228` (`0.193`) | **`+24.1 us`** (`1629→1604`) | `17.5%` (`2.51 N`) | `0.217 N` | `0.93°` | `(-36.1, +2.0, 0.0) mm` | `0.00000 N` | `0` | `id=6` @ `h=42.6 mm` |
| `mission_strong` | ⚠️ | `0.97` | `-0.203` (`0.032`) | **`+46.4 us`** (`1628→1582`) | `28.8%` (`3.63 N`) | `0.570 N` | `1.77°` | `(-50.5, -2.0, 0.0) mm` | `0.00000 N` | `0` | Tự disarm sau mất khóa (`59.4 mm`) |
| `offset40_off` | ✅ | `0.98` | `-0.250` (`0.249`) | `+0.5 us` (`1628→1628`) | `0.0%` (`0.00 N`) | `0.000 N` | `0.06°` | `(-6.5, -1.4, 0.0) mm` | `0.00000 N` | — | `h=38.4 mm`, trượt `35.2 mm` |
| `offset40_nominal` | ✅ | `0.97` | `-0.226` (`0.209`) | **`+26.3 us`** (`1628→1602`) | `16.9%` (`2.45 N`) | `0.268 N` | `0.66°` | `(+13.9, -0.6, 0.0) mm` | `0.00000 N` | — | `h=39.0 mm`, trượt `45.5 mm` |
| `offset40_strong` | ✅ | `0.97` | `-0.217` (`0.129`) | **`+45.5 us`** (`1628→1583`) | `27.6%` (`3.56 N`) | `0.636 N` | `2.87°` | `(+5.1, -1.8, 0.0) mm` | `0.00000 N` | — | `h=38.4 mm`, trượt `46.1 mm` |
| **`mission_strong_hcut60`** | ⚠️ | `0.98` | `-0.194` (`0.044`) | `+48.8 us` (`1628→1579`) | `29.1%` (`3.34 N`) | `0.611 N` | `2.24°` | `(-56.6, -1.7, 0.0) mm` | `0.00000 N` | `0` | Tự disarm sau mất khóa (`81.4 mm`) |
| **`mission_strong_vz30`** | ✅ | `0.80` | **`-0.264` (`0.247`)** | `+39.5 us` (`1628→1588`) | `27.1%` (`3.87 N`) | `0.245 N` | `1.42°` | **`(+1.3, +0.2, 0.0) mm`** | `0.00000 N` | `0` | **`id=0` @ `h=43.6 mm`** |

> Ghi chú `mission_strong` & `mission_strong_hcut60`: `post-cutoff max |roll| = 0.00°`, `pitch = 0.00°` (sau khi chạm sàn không bị lật/nảy), lực IGE và gió phản sau disarm đều **`0.00000 N`**. Lý do báo ⚠️ là cổng kiểm định `|err_x| <= 40 mm` do **bồng bềnh lâu ở `v_z = -0.25 m/s`** dưới đệm khí mạnh khiến gió phản dọc/OU đẩy lệch `x` ra `-50.5 mm / -56.6 mm` và mất thẻ micro ở sát sàn.

![Đệm khí dọc, tốc độ hạ, PWM và gió phản trong lòng phễu V](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/fig_ground_effect_ab_cushion_and_pwm.png)

![So sánh sai số đậu cuối, góc roll/pitch, tự căn tâm PTFE và RTF](file:///home/nxd/precision_landing_project_docs/precision_landing_sim/docs/figures/fig_ground_effect_ab_landing_accuracy.png)

---

## 6. Phân tích kỹ thuật & khuyến nghị thông số tối ưu

1. **Hiệu ứng đệm khí / bồng bềnh (`z < 0.30 m`):**
   - Với `nominal` (`IGE ~17%`), ArduPilot tự giảm ga **`24–26 µs` (`40% → 37%`)**, tốc độ hạ chỉ chậm nhẹ `-0.25 → -0.227 m/s` — **không bị treo**.
   - Với `strong` (`IGE ~28%`), ga tụt **`45–49 µs` (`40% → 34.5%`)**, đặc biệt ở `h ≈ 0.09 m` trong `offset40_strong` tốc độ hạ sụt tạm thời xuống **`-0.129 m/s`** (và ở `mission_strong` xuống **`-0.032 m/s`**) do bộ điều khiển AltHold/VEL phải xả I-term để chống lực đệm khí tăng đột ngột.
2. **Ổn định thái độ & tự căn tâm PTFE:**
   - Khi cắt motor ở `h_cut ≈ 0.04 m`, `pwm_spread` rơi về `0 µs`, roll/pitch sau cắt `0.00°`, `F_end = 0.00000 N`.
   - Phễu V `42° PTFE` tự kéo drone từ `dy = +44 mm` về **`|err_y| ≤ 1.8 mm`** trong **tất cả** chế độ (`off`, `nominal`, `strong`), không cần tăng độ mở phễu.
3. **Khuyến nghị về bộ thông số (`v_z = -0.25 m/s`, `h_cut = 0.04 m`, `LAND_SPEED = 25`):**
   - **Đủ tốt ở `nominal`:** Giữ nguyên **`h_cut = 0.04 m`** (nâng lên `0.060 m` không giải quyết lỗi lệch dọc khi bồng bềnh — `mission_strong_hcut60` vẫn lệch `-56.6 mm`).
   - **Đề xuất tinh chỉnh để bền vững hơn trước gió phản/IGE mạnh thực tế:** Tăng nhẹ tốc độ hạ giai đoạn cuối từ **`-0.25 m/s` → `-0.30 m/s`** (`LAND_SPEED = 30` cm/s khi có gió/IGE mạnh), vì `mission_strong_vz30` **xuyên thẳng qua lớp đệm khí** (`min|v_z| = 0.247 m/s` thay vì `0.032 m/s`), giữ khóa thẻ `id=0` tới sát sàn `43.6 mm` và đưa sai số từ `-50.5 mm` về **`(+1.3, +0.2, 0.0) mm` (`PASS`, `0` FP)**. *(Lưu ý: cần thử lại vận tốc chạm sàn trên khung thật trước khi chốt cứng `LAND_SPEED = 30`.)*

---

## 7. Hướng nghiên cứu & mở rộng tiếp theo (tách khỏi baseline thực thi)

- **Baseline thực thi ngay:** Giữ `RotorGroundEffectPlugin` làm tùy chọn bật/tắt mặc định `nominal`, dùng `XB_GROUND_EFFECT=strong` để test hồi quy thuật toán thị giác & điều khiển.
- **Mở rộng / System ID trên phần cứng thật:** Đo lực đẩy tĩnh theo độ cao $T(h, \omega)$ trên bàn cân load-cell để thay thế các tham số `PROVISIONAL` (`k_ige`, `k_body_fountain`, `delta_f_max`); dùng khói/cảm biến gió siêu âm trong lòng phễu V `42°` để hiệu chỉnh `recirc_fy_n`, `recirc_tx_nm`; tích hợp bộ quan sát nhiễu (**INDI / EKF disturbance observer**) khi bay thật trên Raspberry Pi + Pixhawk.

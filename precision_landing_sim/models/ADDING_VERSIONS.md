# Hướng dẫn thêm Version Drone / Dock mới cho GUI Kiểm chứng

GUI (`./precision_landing_sim/run_verification_gui.sh`) tự động quét mọi thư mục con bên trong `precision_landing_sim/models/*/` chứa `model.sdf` — **không cần sửa code GUI**.

## Cách 1: Nhanh nhất (ngay trên giao diện GUI)
1. Bấm **`+ Add Version`** ở thanh trên cùng.
2. Chọn **Nhân bản từ có sẵn** (đặt tên mới, tùy chọn đổi hệ số khối lượng cho drone hoặc `μ_wing`/`μ_floor` cho dock) **hoặc** **Import thư mục model** có sẵn `model.sdf`.
3. Tool sẽ tự đổi các URI `model://<tên_cũ>/` → `model://<tên_mới>/`, chạy `gz sdf -k` kiểm tra hợp lệ, và sinh sẵn file `model_meta.json`.

## Cách 2: Thả trực tiếp thư mục vào `models/`
1. Copy thư mục model mới vào `precision_landing_sim/models/<tên_version_mới>/` (ví dụ `xb_drone_v2/`, `landing_dock_v3/`).
2. Đảm bảo trong `model.sdf` dùng đường dẫn tương ứng `model://<tên_version_mới>/...`.
3. Bấm nút **`Refresh`** trên GUI — version mới sẽ tự động xuất hiện trong dropdown.

## File `model_meta.json` (tùy chọn)
Nếu model mới có cấu trúc đặt tên khác chuẩn cũ, bạn có thể tạo file `model_meta.json` để khai báo chính xác hơn (nếu không có, GUI vẫn tự suy luận từ `model.sdf`):

- **Với Dock (`role: "dock"`)**: `floor_z_m`, `slot_width_m`, `wing_angle_deg`, `mu_wing_default`, `mu_floor_default`, `restitution_default`, `aruco_dict`, `aruco_black_ratio`, `aruco_tags`.
- **Với Drone (`role: "drone"`)**: `total_mass_kg`, `lower_width_m`, `lower_height_m`, `gimbal_bottom_z_m`, `gimbal_front_x_m`, `camera_topic`.

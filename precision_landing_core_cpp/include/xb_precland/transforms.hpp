#pragma once

// [BƯỚC 3 — C++] Toán học đổi hệ trục tọa độ (FLU -> FRD) & tính góc lệch MAVLink LANDING_TARGET.
// Công thức giống hệt bản Python (precision_landing_core/transforms.py):
//   - Body FLU (nội bộ, CAD, Gazebo): +X Trước, +Y Trái, +Z Lên
//   - Body FRD (ArduPilot / MAVLink): +X Trước, +Y Phải, +Z Xuống
// Xem bảng kiểm tra dấu tại STUDY_GUIDE_REAL_SYSTEM.md (Bước 3).

#include <cmath>
#include <optional>
#include <opencv2/core.hpp>

namespace xb_precland {

// Dữ liệu mục tiêu đã sẵn sàng đóng gói gửi bản tin MAVLink LANDING_TARGET (MAV_FRAME_BODY_FRD).
struct LandingTargetMeasurement {
  double x_frd_m = 0.0;
  double y_frd_m = 0.0;
  double z_frd_m = 0.0;
  double distance_m = 0.0;
  double angle_x_rad = 0.0;
  double angle_y_rad = 0.0;
};

inline double wrapRad(double angle_rad) {
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kTwoPi = 2.0 * kPi;
  double wrapped = std::fmod(angle_rad + kPi, kTwoPi);
  if (wrapped < 0.0) {
    wrapped += kTwoPi;
  }
  return wrapped - kPi;
}

// Đổi vector từ FLU -> FRD: giữ nguyên +X, đảo dấu Y (Trái -> Phải) và Z (Lên -> Xuống).
inline cv::Vec3d fluToFrd(const cv::Vec3d &v_flu) {
  return cv::Vec3d(v_flu[0], -v_flu[1], -v_flu[2]);
}

// Đổi tọa độ bệ đáp (trong hệ thân drone FLU) sang góc lệch angle_x/angle_y & khoảng cách FRD.
// Trả về std::nullopt nếu z_frd <= min_z_m (bệ đáp không nằm dưới drone -> chặn nghiệm PnP lỗi).
inline std::optional<LandingTargetMeasurement> fluToLandingTargetFrd(
    const cv::Vec3d &p_target_in_body_flu,
    double min_z_m = 0.01) {
  const cv::Vec3d frd = fluToFrd(p_target_in_body_flu);
  const double dist = std::sqrt(frd[0] * frd[0] + frd[1] * frd[1] + frd[2] * frd[2]);
  if (dist <= min_z_m || frd[2] <= min_z_m) {
    return std::nullopt;
  }
  LandingTargetMeasurement m;
  m.x_frd_m = frd[0];
  m.y_frd_m = frd[1];
  m.z_frd_m = frd[2];
  m.distance_m = dist;
  // Quy ước dấu AC_PrecLand_MAVLink: bệ bên phải (y_frd > 0) -> angle_x > 0;
  // bệ phía trước mũi (x_frd > 0) -> angle_y < 0.
  m.angle_x_rad = std::atan2(frd[1], frd[2]);
  m.angle_y_rad = -std::atan2(frd[0], frd[2]);
  return m;
}

}  // namespace xb_precland

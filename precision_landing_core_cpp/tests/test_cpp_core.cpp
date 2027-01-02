#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "xb_precland/aruco_estimator.hpp"
#include "xb_precland/config_types.hpp"
#include "xb_precland/transforms.hpp"

namespace {

cv::Matx33d rotZ(double yaw_rad) {
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  return cv::Matx33d(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0);
}

void testTransforms() {
  const auto frd = xb_precland::fluToFrd(cv::Vec3d(0.2, 0.1, -1.0));
  assert(std::abs(frd[0] - 0.2) < 1e-12);
  assert(std::abs(frd[1] + 0.1) < 1e-12);
  assert(std::abs(frd[2] - 1.0) < 1e-12);

  const auto meas = xb_precland::fluToLandingTargetFrd(cv::Vec3d(0.2, 0.1, -1.0));
  assert(meas.has_value());
  assert(std::abs(meas->distance_m - std::sqrt(1.05)) < 1e-9);
  assert(std::abs(meas->angle_x_rad - std::atan2(-0.1, 1.0)) < 1e-9);
  assert(std::abs(meas->angle_y_rad + std::atan2(0.2, 1.0)) < 1e-9);

  assert(!xb_precland::fluToLandingTargetFrd(cv::Vec3d(0.0, 0.0, 0.5)).has_value());
  assert(!xb_precland::fluToLandingTargetFrd(cv::Vec3d(0.0, 0.0, 0.0)).has_value());
  std::cout << "[PASS] testTransforms\n";
}

#ifndef XB_TEST_CONFIG_DIR
#define XB_TEST_CONFIG_DIR "config"
#endif

void testYamlAndMip36h12SyntheticSqPnp() {
  const std::string cfg_dir = XB_TEST_CONFIG_DIR;
  const auto cam = xb_precland::loadCameraConfig(cfg_dir + "/camera_xb_2k.yaml");
  const auto dock = xb_precland::loadDockConfig(cfg_dir + "/dock_optimal_aruco.yaml");
  const auto land = xb_precland::loadLandingConfig(cfg_dir + "/landing_precland.yaml");

  assert(cam.width == 2560 && cam.height == 1440);
  assert(dock.tags.size() == 7);
  assert(land.mavlink.target_rate_hz >= 1.0);

  xb_precland::ArucoPoseEstimator estimator(dock, cam);
  auto dict = estimator.dictionary();

  // Render synthetic 2K image from p_body_in_dock = (+0.06, -0.04, floor+1.10), yaw = +15 deg
  const cv::Vec3d p_body(0.06, -0.04, dock.floor_z_m + 1.10);
  const double yaw_rad = 15.0 * 3.14159265358979323846 / 180.0;
  const cv::Matx33d R_body_to_dock = rotZ(yaw_rad);
  const cv::Matx33d R_dock_to_body = R_body_to_dock.t();
  const cv::Vec3d p_dock_in_body = -(R_dock_to_body * p_body);
  const cv::Matx33d R_cd = cam.R_body_to_cam * R_dock_to_body;
  const cv::Vec3d tvec = cam.R_body_to_cam * (p_dock_in_body - cam.p_cam_in_body);
  cv::Mat rvec_m;
  cv::Rodrigues(cv::Mat(R_cd), rvec_m);
  const cv::Mat tvec_m = (cv::Mat_<double>(3, 1) << tvec[0], tvec[1], tvec[2]);

  cv::Mat canvas(cam.height, cam.width, CV_8UC3, cv::Scalar(215, 215, 215));
  const int marker_px = 320;
  const int pad = 40;
  const int total_px = marker_px + 2 * pad;
  const std::vector<cv::Point2f> src_inner = {
      cv::Point2f(static_cast<float>(pad), static_cast<float>(pad)),
      cv::Point2f(static_cast<float>(pad + marker_px - 1), static_cast<float>(pad)),
      cv::Point2f(static_cast<float>(pad + marker_px - 1), static_cast<float>(pad + marker_px - 1)),
      cv::Point2f(static_cast<float>(pad), static_cast<float>(pad + marker_px - 1)),
  };

  // Draw largest-to-smallest so smaller inner-slot tags (e.g. ID 0) are not covered by neighbors' quiet zones
  std::vector<int> tag_order;
  for (const auto &kv : dock.tags) {
    tag_order.push_back(kv.first);
  }
  std::sort(tag_order.begin(), tag_order.end(), [&](int a, int b) {
    return dock.tags.at(a).black_side_m > dock.tags.at(b).black_side_m;
  });

  for (const int tid : tag_order) {
    const auto c3d = estimator.tagCornersDock(tid);
    std::vector<cv::Point2f> dst_inner;
    cv::projectPoints(c3d, rvec_m, tvec_m, cam.K, cam.dist_coeffs, dst_inner);

    cv::Mat patch(total_px, total_px, CV_8UC1, cv::Scalar(255));
    cv::Mat m_img;
    dict->drawMarker(tid, marker_px, m_img, 1);
    m_img.copyTo(patch(cv::Rect(pad, pad, marker_px, marker_px)));
    cv::Mat patch_bgr;
    cv::cvtColor(patch, patch_bgr, cv::COLOR_GRAY2BGR);

    const cv::Mat H = cv::getPerspectiveTransform(src_inner, dst_inner);
    cv::Mat warped;
    cv::warpPerspective(patch_bgr, warped, H, canvas.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    cv::Mat white_mask(total_px, total_px, CV_8UC1, cv::Scalar(255));
    cv::Mat mask;
    cv::warpPerspective(white_mask, mask, H, canvas.size(), cv::INTER_NEAREST, cv::BORDER_CONSTANT);
    warped.copyTo(canvas, mask);
  }

  const auto est = estimator.estimate(canvas, 1.23, false);
  assert(est.pnp_ok);
  assert(est.false_positive_ids.empty());
  assert(est.detected_ids.size() == 7);

  const double err_xy_mm = std::hypot(est.p_body_in_dock_flu[0] - p_body[0], est.p_body_in_dock_flu[1] - p_body[1]) * 1000.0;
  const double err_z_mm = std::abs(est.h_above_floor_m - 1.10) * 1000.0;
  const cv::Vec3d expected_floor = p_dock_in_body + R_dock_to_body * cv::Vec3d(0.0, 0.0, dock.floor_z_m);
  const double err_floor_mm = cv::norm(est.p_dock_floor_in_body_flu - expected_floor) * 1000.0;

  std::cout << "[INFO] mip36h12 SQPNP: ids=" << est.detected_ids.size()
            << " reproj=" << est.reproj_px
            << "px err_xy=" << err_xy_mm
            << "mm err_z=" << err_z_mm
            << "mm err_floor=" << err_floor_mm << "mm\n";
  assert(err_xy_mm < 2.0);
  assert(err_z_mm < 2.0);
  assert(err_floor_mm < 2.0);
  std::cout << "[PASS] testYamlAndMip36h12SyntheticSqPnp\n";
}

}  // namespace

int main() {
  testTransforms();
  testYamlAndMip36h12SyntheticSqPnp();
  std::cout << "ALL C++ CORE UNIT TESTS PASSED\n";
  return 0;
}

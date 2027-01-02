#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>

#include "xb_precland/config_types.hpp"

namespace xb_precland {

struct ArucoEstimate {
  double timestamp_s = 0.0;
  std::vector<int> detected_ids;
  std::vector<int> false_positive_ids;
  std::vector<int> detected_corner_ids;
  std::vector<std::vector<cv::Point2f>> detected_corners;
  bool pnp_ok = false;
  std::string method = "none";
  cv::Vec3d p_body_in_dock_flu{0.0, 0.0, 0.0};
  double h_above_floor_m = 0.0;
  cv::Vec3d p_dock_in_body_flu{0.0, 0.0, 0.0};
  cv::Vec3d p_dock_floor_in_body_flu{0.0, 0.0, 0.0};
  double yaw_body_in_dock_rad = 0.0;
  double reproj_px = 0.0;
  cv::Vec3d rvec{0.0, 0.0, 0.0};
  cv::Vec3d tvec{0.0, 0.0, 0.0};
};

// Construct dictionary by name (handles DICT_ARUCO_MIP_36h12 on OpenCV 4.5.4 and 4.7+).
cv::Ptr<cv::aruco::Dictionary> makeDictionaryByName(const std::string &dict_name);

class ArucoPoseEstimator {
 public:
  ArucoPoseEstimator(const DockArucoConfig &dock, const CameraConfig &camera);

  std::vector<cv::Point3f> tagCornersDock(int tag_id) const;

  ArucoEstimate estimate(const cv::Mat &frame, double timestamp_s = 0.0, bool is_rgb = false) const;

  cv::Ptr<cv::aruco::Dictionary> dictionary() const { return dict_; }

 private:
  DockArucoConfig dock_;
  CameraConfig camera_;
  cv::Ptr<cv::aruco::Dictionary> dict_;
  cv::Ptr<cv::aruco::DetectorParameters> params_;
};

}  // namespace xb_precland

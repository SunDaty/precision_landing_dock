#pragma once

#include <map>
#include <string>
#include <opencv2/core.hpp>

namespace xb_precland {

struct ArucoTagConfig {
  int tag_id = 0;
  std::string name;
  std::string tier;
  cv::Vec3d center_xyz{0.0, 0.0, 0.0};
  double black_side_m = 0.0;
};

struct DockArucoConfig {
  std::string dock_name;
  std::string aruco_dict = "DICT_ARUCO_MIP_36h12";
  double floor_z_m = 0.012;
  double slot_width_m = 0.086;
  double min_marker_perimeter_rate = 0.006;
  int corner_refine_win_size = 5;
  int corner_refine_max_iter = 30;
  std::string corner_refine = "subpix";  // subpix | apriltag | contour | none
  std::map<int, ArucoTagConfig> tags;
};

struct CameraSourceConfig {
  std::string type = "opencv";  // opencv | uvc | rtsp | video | image | gazebo
  std::string device = "0";
  std::string rtsp_url;
  std::string gazebo_topic = "/xb_drone/camera/image";
  std::string image_path;
};

struct CameraConfig {
  std::string profile_name;
  int width = 2560;
  int height = 1440;
  double fps = 15.0;
  double hfov_rad = 1.3962634;
  cv::Mat K;
  cv::Mat dist_coeffs;
  cv::Vec3d p_cam_in_body{0.0, 0.0, 0.0};
  cv::Matx33d R_body_to_cam = cv::Matx33d::eye();
  CameraSourceConfig source;
  bool gimbal_mounted = false;
  bool provisional = true;
};

struct MavlinkConfig {
  std::string connection = "udp:127.0.0.1:14560";
  int baud = 921600;
  int source_system = 245;
  double target_rate_hz = 15.0;
};

struct PrecLandConfig {
  double max_reproj_px = 4.5;
  double max_range_m = 8.0;
  double min_range_m = 0.02;
  double stale_timeout_s = 0.5;
  bool send_only_in_land_mode = false;
  bool allow_rc_override_pause = true;
  int rc_override_channel = 7;
  int rc_override_pwm_min = 1700;
};

struct LandingRuntimeConfig {
  MavlinkConfig mavlink;
  PrecLandConfig precland;
};

CameraConfig loadCameraConfig(const std::string &yaml_path);
DockArucoConfig loadDockConfig(const std::string &yaml_path);
LandingRuntimeConfig loadLandingConfig(const std::string &yaml_path);

}  // namespace xb_precland

#include "xb_precland/config_types.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace xb_precland {

namespace {

template <typename T>
T getOr(const YAML::Node &node, const char *key, const T &fallback) {
  if (node && node[key] && !node[key].IsNull()) {
    return node[key].as<T>();
  }
  return fallback;
}

}  // namespace

CameraConfig loadCameraConfig(const std::string &yaml_path) {
  const YAML::Node root = YAML::LoadFile(yaml_path);
  CameraConfig cfg;
  cfg.profile_name = getOr<std::string>(root, "profile_name", "camera");
  cfg.provisional = getOr<bool>(root, "provisional", true);

  if (const auto src = root["source"]) {
    cfg.source.type = getOr<std::string>(src, "type", "opencv");
    if (src["device"]) {
      cfg.source.device = src["device"].as<std::string>();
    }
    cfg.source.rtsp_url = getOr<std::string>(src, "rtsp_url", "");
    cfg.source.gazebo_topic = getOr<std::string>(src, "gazebo_topic", "/xb_drone/camera/image");
    cfg.source.image_path = getOr<std::string>(src, "image_path", "");
  }

  if (const auto img = root["image"]) {
    cfg.width = getOr<int>(img, "width", 2560);
    cfg.height = getOr<int>(img, "height", 1440);
    cfg.fps = getOr<double>(img, "fps", 15.0);
  }

  double fx = 0.0;
  double fy = 0.0;
  double cx = cfg.width * 0.5;
  double cy = cfg.height * 0.5;
  std::vector<double> dist = {0.0, 0.0, 0.0, 0.0, 0.0};

  if (const auto intr = root["intrinsics"]) {
    cfg.hfov_rad = getOr<double>(intr, "hfov_rad", 1.3962634);
    fx = getOr<double>(intr, "fx", 0.0);
    fy = getOr<double>(intr, "fy", 0.0);
    cx = getOr<double>(intr, "cx", cx);
    cy = getOr<double>(intr, "cy", cy);
    if (intr["dist_coeffs"] && intr["dist_coeffs"].IsSequence()) {
      dist.clear();
      for (const auto &v : intr["dist_coeffs"]) {
        dist.push_back(v.as<double>());
      }
    }
  }
  if (fx <= 0.0) {
    fx = (cfg.width * 0.5) / std::tan(cfg.hfov_rad * 0.5);
  }
  if (fy <= 0.0) {
    fy = fx;
  }

  cfg.K = (cv::Mat_<double>(3, 3) << fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0);
  cfg.dist_coeffs = cv::Mat(static_cast<int>(dist.size()), 1, CV_64F);
  for (std::size_t i = 0; i < dist.size(); ++i) {
    cfg.dist_coeffs.at<double>(static_cast<int>(i), 0) = dist[i];
  }

  cfg.R_body_to_cam = cv::Matx33d(0.0, -1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0);
  if (const auto ext = root["extrinsics_body_flu"]) {
    cfg.gimbal_mounted = getOr<bool>(ext, "gimbal_mounted", false);
    if (ext["position_m"] && ext["position_m"].IsSequence() && ext["position_m"].size() == 3) {
      cfg.p_cam_in_body = cv::Vec3d(
          ext["position_m"][0].as<double>(),
          ext["position_m"][1].as<double>(),
          ext["position_m"][2].as<double>());
    }
    if (ext["R_body_to_cam"] && ext["R_body_to_cam"].IsSequence() && ext["R_body_to_cam"].size() == 3) {
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          cfg.R_body_to_cam(r, c) = ext["R_body_to_cam"][r][c].as<double>();
        }
      }
    }
  }
  return cfg;
}

DockArucoConfig loadDockConfig(const std::string &yaml_path) {
  const YAML::Node root = YAML::LoadFile(yaml_path);
  DockArucoConfig cfg;
  cfg.dock_name = getOr<std::string>(root, "dock_name", "dock");
  cfg.aruco_dict = getOr<std::string>(root, "aruco_dict", "DICT_ARUCO_MIP_36h12");
  cfg.floor_z_m = getOr<double>(root, "floor_z_m", 0.012);
  cfg.slot_width_m = getOr<double>(root, "slot_width_m", 0.086);

  if (const auto det = root["detector"]) {
    cfg.min_marker_perimeter_rate = getOr<double>(det, "min_marker_perimeter_rate", 0.006);
    cfg.corner_refine_win_size = getOr<int>(det, "corner_refine_win_size", 5);
    cfg.corner_refine_max_iter = getOr<int>(det, "corner_refine_max_iter", 30);
    cfg.corner_refine = getOr<std::string>(det, "corner_refine", "subpix");
  }

  const auto tags_node = root["tags"];
  if (!tags_node || !tags_node.IsMap()) {
    throw std::runtime_error("Dock YAML missing 'tags' map: " + yaml_path);
  }
  for (const auto &kv : tags_node) {
    ArucoTagConfig t;
    t.tag_id = kv.first.as<int>();
    t.name = getOr<std::string>(kv.second, "name", "TAG_" + std::to_string(t.tag_id));
    t.tier = getOr<std::string>(kv.second, "tier", "tier1_corner");
    const auto cxyz = kv.second["center_xyz"];
    if (!cxyz || !cxyz.IsSequence() || cxyz.size() != 3) {
      throw std::runtime_error("Tag missing valid center_xyz in " + yaml_path);
    }
    t.center_xyz = cv::Vec3d(cxyz[0].as<double>(), cxyz[1].as<double>(), cxyz[2].as<double>());
    t.black_side_m = kv.second["black_side_m"].as<double>();
    cfg.tags[t.tag_id] = t;
  }
  if (cfg.tags.empty()) {
    throw std::runtime_error("Dock YAML contains zero tags: " + yaml_path);
  }
  return cfg;
}

LandingRuntimeConfig loadLandingConfig(const std::string &yaml_path) {
  const YAML::Node root = YAML::LoadFile(yaml_path);
  LandingRuntimeConfig cfg;
  if (const auto mv = root["mavlink"]) {
    cfg.mavlink.connection = getOr<std::string>(mv, "connection", cfg.mavlink.connection);
    cfg.mavlink.baud = getOr<int>(mv, "baud", cfg.mavlink.baud);
    cfg.mavlink.source_system = getOr<int>(mv, "source_system", cfg.mavlink.source_system);
    cfg.mavlink.target_rate_hz = std::max(1.0, getOr<double>(mv, "target_rate_hz", cfg.mavlink.target_rate_hz));
  }
  if (const auto pl = root["precland"]) {
    cfg.precland.max_reproj_px = getOr<double>(pl, "max_reproj_px", cfg.precland.max_reproj_px);
    cfg.precland.max_range_m = getOr<double>(pl, "max_range_m", cfg.precland.max_range_m);
    cfg.precland.min_range_m = getOr<double>(pl, "min_range_m", cfg.precland.min_range_m);
    cfg.precland.stale_timeout_s = getOr<double>(pl, "stale_timeout_s", cfg.precland.stale_timeout_s);
    cfg.precland.send_only_in_land_mode = getOr<bool>(pl, "send_only_in_land_mode", cfg.precland.send_only_in_land_mode);
    cfg.precland.allow_rc_override_pause = getOr<bool>(pl, "allow_rc_override_pause", cfg.precland.allow_rc_override_pause);
    cfg.precland.rc_override_channel = getOr<int>(pl, "rc_override_channel", cfg.precland.rc_override_channel);
    cfg.precland.rc_override_pwm_min = getOr<int>(pl, "rc_override_pwm_min", cfg.precland.rc_override_pwm_min);
  }
  return cfg;
}

}  // namespace xb_precland

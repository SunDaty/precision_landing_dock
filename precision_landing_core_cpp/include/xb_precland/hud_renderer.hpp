#pragma once

// Headless OpenCV ArUco HUD renderer & atomic JPEG writer (ZERO highgui dependency).
// Safe for both headless onboard hardware (Jetson/RPi) and PyQt5 GUI embedding.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "xb_precland/aruco_estimator.hpp"
#include "xb_precland/config_types.hpp"

namespace xb_precland {

namespace hud_detail {

inline cv::Scalar tierColorBgr(const std::string &tier) {
  if (tier == "tier1_corner") return cv::Scalar(255, 200, 0);     // cyan
  if (tier == "tier2_slot_med") return cv::Scalar(0, 175, 255);   // orange
  if (tier == "tier3_micro") return cv::Scalar(0, 235, 80);       // bright green
  return cv::Scalar(220, 220, 220);
}

inline std::string formatTagIds(const std::vector<int> &ids) {
  std::ostringstream oss;
  oss << "[";
  for (std::size_t i = 0; i < ids.size(); ++i) {
    if (i > 0) oss << ",";
    oss << ids[i];
  }
  oss << "]";
  return oss.str();
}

}  // namespace hud_detail

inline cv::Mat renderArucoHudBgr(
    const cv::Mat &frame,
    bool is_rgb,
    const ArucoEstimate &est,
    const DockArucoConfig &dock,
    const CameraConfig &cam,
    std::uint64_t total_fp = 0,
    const std::string &header_tag = "",
    cv::Size out_size = cv::Size(640, 360)) {
  cv::Mat out;
  if (frame.empty()) {
    out = cv::Mat::zeros(out_size, CV_8UC3);
    cv::putText(out, "NO CAMERA FRAME", cv::Point(out_size.width / 2 - 90, out_size.height / 2),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(160, 160, 160), 2, cv::LINE_AA);
    return out;
  }

  cv::Mat bgr;
  if (frame.channels() == 1) {
    cv::cvtColor(frame, bgr, cv::COLOR_GRAY2BGR);
  } else if (is_rgb) {
    cv::cvtColor(frame, bgr, cv::COLOR_RGB2BGR);
  } else {
    bgr = frame;
  }

  const double sx = static_cast<double>(out_size.width) / std::max(1, bgr.cols);
  const double sy = static_cast<double>(out_size.height) / std::max(1, bgr.rows);
  cv::resize(bgr, out, out_size, 0.0, 0.0, cv::INTER_AREA);

  // Subtle image-center crosshair (camera optical center)
  const int cx = out.cols / 2;
  const int cy = out.rows / 2;
  cv::line(out, cv::Point(cx - 12, cy), cv::Point(cx + 12, cy), cv::Scalar(165, 165, 165), 1);
  cv::line(out, cv::Point(cx, cy - 12), cv::Point(cx, cy + 12), cv::Scalar(165, 165, 165), 1);

  // Draw detected ArUco outlines, corner 0 dot, and ID + side(px) label
  const std::size_t n_det = std::min(est.detected_corner_ids.size(), est.detected_corners.size());
  for (std::size_t i = 0; i < n_det; ++i) {
    const int tid = est.detected_corner_ids[i];
    const auto &raw_c = est.detected_corners[i];
    if (raw_c.size() != 4) continue;

    std::string tier;
    auto it = dock.tags.find(tid);
    if (it != dock.tags.end()) tier = it->second.tier;
    const cv::Scalar col = hud_detail::tierColorBgr(tier);

    std::vector<cv::Point> poly;
    poly.reserve(4);
    for (int k = 0; k < 4; ++k) {
      poly.emplace_back(static_cast<int>(std::lround(raw_c[k].x * sx)),
                        static_cast<int>(std::lround(raw_c[k].y * sy)));
    }
    const cv::Point *pts = poly.data();
    const int npts = 4;
    cv::polylines(out, &pts, &npts, 1, true, col, 2, cv::LINE_AA);
    cv::circle(out, poly[0], 3, cv::Scalar(0, 0, 255), cv::FILLED, cv::LINE_AA);

    const double side_px = cv::norm(raw_c[1] - raw_c[0]);
    std::ostringstream lbl;
    lbl << "ID" << tid << " (" << static_cast<int>(std::lround(side_px)) << "px)";
    const int tx = std::clamp(poly[0].x, 4, std::max(4, out.cols - 95));
    const int ty = std::clamp(poly[0].y - 5, 42, out.rows - 6);
    cv::putText(out, lbl.str(), cv::Point(tx, ty), cv::FONT_HERSHEY_SIMPLEX, 0.39,
                cv::Scalar(20, 20, 20), 2, cv::LINE_AA);
    cv::putText(out, lbl.str(), cv::Point(tx, ty), cv::FONT_HERSHEY_SIMPLEX, 0.39,
                col, 1, cv::LINE_AA);
  }

  // Project dock floor center (0, 0, dock.floor_z_m) reticle when PnP succeeds
  if (est.pnp_ok && !cam.K.empty()) {
    const std::vector<cv::Point3f> origin_pt = {
        cv::Point3f(0.0f, 0.0f, static_cast<float>(dock.floor_z_m))
    };
    const cv::Mat rvec_m = (cv::Mat_<double>(3, 1) << est.rvec[0], est.rvec[1], est.rvec[2]);
    const cv::Mat tvec_m = (cv::Mat_<double>(3, 1) << est.tvec[0], est.tvec[1], est.tvec[2]);
    std::vector<cv::Point2f> proj;
    cv::projectPoints(origin_pt, rvec_m, tvec_m, cam.K, cam.dist_coeffs, proj);
    if (!proj.empty() && std::isfinite(proj[0].x) && std::isfinite(proj[0].y)) {
      const int rx = static_cast<int>(std::lround(proj[0].x * sx));
      const int ry = static_cast<int>(std::lround(proj[0].y * sy));
      if (rx >= -20 && rx <= out.cols + 20 && ry >= -20 && ry <= out.rows + 20) {
        const cv::Scalar rcol(255, 0, 220);  // magenta reticle
        cv::circle(out, cv::Point(rx, ry), 7, rcol, 2, cv::LINE_AA);
        cv::line(out, cv::Point(rx - 11, ry), cv::Point(rx + 11, ry), rcol, 1, cv::LINE_AA);
        cv::line(out, cv::Point(rx, ry - 11), cv::Point(rx, ry + 11), rcol, 1, cv::LINE_AA);
      }
    }
  }

  // Semi-transparent top status strip
  cv::Mat roi = out(cv::Rect(0, 0, out.cols, 28));
  cv::Mat overlay = roi.clone();
  overlay.setTo(cv::Scalar(24, 26, 30));
  cv::addWeighted(overlay, 0.78, roi, 0.22, 0.0, roi);

  constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
  std::ostringstream hdr;
  if (!header_tag.empty()) {
    hdr << header_tag << " | ";
  }
  hdr << "ids=" << hud_detail::formatTagIds(est.detected_ids)
      << " reproj=" << std::fixed << std::setprecision(2) << est.reproj_px << "px"
      << " FP=" << total_fp;
  if (est.pnp_ok) {
    hdr << " h=" << std::setprecision(2) << est.h_above_floor_m << "m"
        << " yaw=" << std::setprecision(1) << (est.yaw_body_in_dock_rad * kRad2Deg) << "d";
  }
  cv::putText(out, hdr.str(), cv::Point(8, 19), cv::FONT_HERSHEY_SIMPLEX, 0.43,
              cv::Scalar(245, 245, 245), 1, cv::LINE_AA);
  return out;
}

inline bool saveHudJpegAtomic(const cv::Mat &bgr, const std::string &dst_path, int quality = 82) {
  if (bgr.empty() || dst_path.empty()) {
    return false;
  }
  const std::string tmp_path = dst_path + ".tmp.jpg";
  const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, std::clamp(quality, 40, 95)};
  if (!cv::imwrite(tmp_path, bgr, params)) {
    return false;
  }
  return std::rename(tmp_path.c_str(), dst_path.c_str()) == 0;
}

}  // namespace xb_precland

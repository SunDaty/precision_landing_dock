// [BƯỚC 4 — C++] Nhận diện ArUco 3 tầng (DICT_ARUCO_MIP_36h12) & giải 3D bằng OpenCV C++ (SOLVEPNP_SQPNP).
// Tương ứng với bản Python aruco_estimator.py, nhưng có xử lý tương thích riêng cho OpenCV 4.5.4
// trên Ubuntu 22.04 (bảng bit MIP_36h12 nhúng sẵn + CORNER_REFINE_APRILTAG).
// Xem giải thích chi tiết từng bước tại STUDY_GUIDE_REAL_SYSTEM.md (Bước 4).

#include "xb_precland/aruco_estimator.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <set>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "xb_precland/mip_36h12_dict.hpp"

namespace xb_precland {

namespace {

std::string toLower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return s;
}

// Nạp từ điển DICT_ARUCO_MIP_36h12: OpenCV >= 4.7 có sẵn enum; OpenCV 4.5.4 dùng bảng bit chuẩn trong mip_36h12_dict.hpp.
cv::Ptr<cv::aruco::Dictionary> makeMip36h12Dictionary() {
#if (CV_VERSION_MAJOR > 4) || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
  return cv::makePtr<cv::aruco::Dictionary>(
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_ARUCO_MIP_36h12));
#else
  cv::Mat bytes(kMip36h12Count, kMip36h12BytesPerMarker, CV_8UC4);
  for (int i = 0; i < kMip36h12Count; ++i) {
    std::memcpy(bytes.ptr<std::uint8_t>(i), kMip36h12Bytes[i], 20);
  }
  return cv::makePtr<cv::aruco::Dictionary>(bytes, kMip36h12MarkerSize, kMip36h12MaxCorr);
#endif
}

}  // namespace

cv::Ptr<cv::aruco::Dictionary> makeDictionaryByName(const std::string &dict_name) {
  if (dict_name == "DICT_ARUCO_MIP_36h12") {
    return makeMip36h12Dictionary();
  }
  if (dict_name == "DICT_APRILTAG_36h11") {
    return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  }
  if (dict_name == "DICT_APRILTAG_36h10") {
    return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h10);
  }
  if (dict_name == "DICT_6X6_250") {
    return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
  }
  if (dict_name == "DICT_5X5_100") {
    return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_100);
  }
  if (dict_name == "DICT_4X4_50") {
    return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  }
  throw std::runtime_error("Unsupported ArUco dictionary: " + dict_name);
}

ArucoPoseEstimator::ArucoPoseEstimator(const DockArucoConfig &dock, const CameraConfig &camera)
    : dock_(dock),
      camera_(camera),
      dict_(makeDictionaryByName(dock.aruco_dict)),
      params_(cv::aruco::DetectorParameters::create()) {
  params_->minMarkerPerimeterRate = dock.min_marker_perimeter_rate;
  params_->cornerRefinementWinSize = dock.corner_refine_win_size;
  params_->cornerRefinementMaxIterations = dock.corner_refine_max_iter;

  const std::string refine = toLower(dock.corner_refine);
  if (refine == "apriltag") {
    params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;
  } else if (refine == "contour") {
    params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_CONTOUR;
  } else if (refine == "none") {
    params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_NONE;
  } else {
#if (CV_VERSION_MAJOR > 4) || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
    params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
#else
    // OpenCV 4.5.4 misses larger markers under adaptive-threshold SUBPIX/NONE/CONTOUR;
    // CORNER_REFINE_APRILTAG detects all 7/7 MIP_36h12 tags reliably (verified + NotebookLM).
    params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;
#endif
  }
}

// Tính 4 góc 3D (TL, TR, BR, BL) của 1 thẻ ArUco trong hệ tọa độ dock_base FLU (mét).
// black_side_m chỉ là cạnh phần ô vuông ĐEN (không tính viền trắng xung quanh).
std::vector<cv::Point3f> ArucoPoseEstimator::tagCornersDock(int tag_id) const {
  const auto &t = dock_.tags.at(tag_id);
  const float cx = static_cast<float>(t.center_xyz[0]);
  const float cy = static_cast<float>(t.center_xyz[1]);
  const float cz = static_cast<float>(t.center_xyz[2]);
  const float hs = static_cast<float>(t.black_side_m * 0.5);
  return {
      cv::Point3f(cx + hs, cy + hs, cz),
      cv::Point3f(cx + hs, cy - hs, cz),
      cv::Point3f(cx - hs, cy - hs, cz),
      cv::Point3f(cx - hs, cy + hs, cz),
  };
}

ArucoEstimate ArucoPoseEstimator::estimate(const cv::Mat &frame, double timestamp_s, bool is_rgb) const {
  ArucoEstimate est;
  est.timestamp_s = timestamp_s;
  if (frame.empty()) {
    return est;
  }

  // Bước 4.1: Chuyển sang ảnh xám (phải truyền đúng cờ is_rgb để tránh tráo kênh RGB/BGR).
  cv::Mat gray;
  if (frame.channels() == 1) {
    gray = frame;
  } else if (is_rgb) {
    cv::cvtColor(frame, gray, cv::COLOR_RGB2GRAY);
  } else {
    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
  }

  // Bước 4.2: Dò các ô vuông ArUco và giải mã ID + tinh chỉnh 4 góc.
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(gray, dict_, corners, ids, params_);

  // Bước 4.3: Chỉ giữ các thẻ có khai báo trong YAML bệ đáp (ID 0..6); ID lạ đưa vào false_positive_ids.
  std::set<int> valid_set;
  std::vector<std::size_t> valid_indices;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const int tid = ids[i];
    if (dock_.tags.count(tid) > 0) {
      valid_set.insert(tid);
      valid_indices.push_back(i);
      est.detected_corner_ids.push_back(tid);
      est.detected_corners.push_back(corners[i]);
    } else {
      est.false_positive_ids.push_back(tid);
    }
  }
  est.detected_ids.assign(valid_set.begin(), valid_set.end());
  if (valid_indices.empty()) {
    return est;
  }

  // Bước 4.4: Ghép toàn bộ điểm góc 3D (hệ dock) với 2D (pixel trên ảnh) của mọi thẻ hợp lệ nhìn thấy.
  std::vector<cv::Point3f> obj_pts;
  std::vector<cv::Point2f> img_pts;
  obj_pts.reserve(valid_indices.size() * 4);
  img_pts.reserve(valid_indices.size() * 4);

  std::size_t best_idx = valid_indices.front();
  double best_perim = -1.0;
  for (const std::size_t idx : valid_indices) {
    const auto c3d = tagCornersDock(ids[idx]);
    obj_pts.insert(obj_pts.end(), c3d.begin(), c3d.end());
    img_pts.insert(img_pts.end(), corners[idx].begin(), corners[idx].end());
    const double perim = cv::arcLength(corners[idx], true);
    if (perim > best_perim) {
      best_perim = perim;
      best_idx = idx;
    }
  }

  // Bước 4.5: Giải vị trí 3D bằng SOLVEPNP_SQPNP (ưu tiên) -> dự phòng IPPE_SQUARE (1 thẻ phẳng) -> ITERATIVE.
  cv::Mat rvec_m;
  cv::Mat tvec_m;
  bool ok = cv::solvePnP(obj_pts, img_pts, camera_.K, camera_.dist_coeffs, rvec_m, tvec_m, false, cv::SOLVEPNP_SQPNP);
  std::string method = (valid_indices.size() >= 2)
      ? "SQPNP"
      : ("SQPNP(id=" + std::to_string(ids[valid_indices.front()]) + ")");

  if (!ok || tvec_m.at<double>(2, 0) <= 0.0) {
    // Single-marker fallback using SOLVEPNP_IPPE_SQUARE around centered square coordinates
    const int tid = ids[best_idx];
    const auto &tag = dock_.tags.at(tid);
    const float hs = static_cast<float>(tag.black_side_m * 0.5);
    const std::vector<cv::Point3f> local_sq = {
        cv::Point3f(-hs, hs, 0.0f),
        cv::Point3f(hs, hs, 0.0f),
        cv::Point3f(hs, -hs, 0.0f),
        cv::Point3f(-hs, -hs, 0.0f),
    };
    ok = cv::solvePnP(local_sq, corners[best_idx], camera_.K, camera_.dist_coeffs, rvec_m, tvec_m, false, cv::SOLVEPNP_IPPE_SQUARE);
    if (!ok || tvec_m.at<double>(2, 0) <= 0.0) {
      ok = cv::solvePnP(obj_pts, img_pts, camera_.K, camera_.dist_coeffs, rvec_m, tvec_m, false, cv::SOLVEPNP_ITERATIVE);
      if (!ok || tvec_m.at<double>(2, 0) <= 0.0) {
        return est;
      }
      method = "ITERATIVE(id=" + std::to_string(tid) + ")";
    } else {
      // Convert local marker frame (X right, Y up) -> dock FLU (X up, Y left)
      cv::Mat R_lm;
      cv::Rodrigues(rvec_m, R_lm);
      const cv::Matx33d R_dock_to_local(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
      cv::Mat R_cd_m = R_lm * cv::Mat(R_dock_to_local);
      cv::Vec3d t_cm(tvec_m.at<double>(0, 0), tvec_m.at<double>(1, 0), tvec_m.at<double>(2, 0));
      cv::Matx33d R_cd_x;
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          R_cd_x(r, c) = R_cd_m.at<double>(r, c);
        }
      }
      const cv::Vec3d t_dock = t_cm - R_cd_x * tag.center_xyz;
      cv::Rodrigues(R_cd_m, rvec_m);
      tvec_m = (cv::Mat_<double>(3, 1) << t_dock[0], t_dock[1], t_dock[2]);
      method = "IPPE_SQUARE(id=" + std::to_string(tid) + ")";
    }
  }

  // Bước 4.6: Chiếu ngược góc 3D về ảnh để tính sai số trung bình reproj_px (càng nhỏ càng tin cậy).
  std::vector<cv::Point2f> proj;
  cv::projectPoints(obj_pts, rvec_m, tvec_m, camera_.K, camera_.dist_coeffs, proj);
  double err_sum = 0.0;
  for (std::size_t i = 0; i < img_pts.size(); ++i) {
    err_sum += cv::norm(proj[i] - img_pts[i]);
  }
  const double reproj_px = err_sum / static_cast<double>(img_pts.size());

  cv::Mat R_cd_mat;
  cv::Rodrigues(rvec_m, R_cd_mat);
  cv::Matx33d R_cd;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      R_cd(r, c) = R_cd_mat.at<double>(r, c);
    }
  }
  const cv::Vec3d tvec(tvec_m.at<double>(0, 0), tvec_m.at<double>(1, 0), tvec_m.at<double>(2, 0));

  // Bước 4.7: Chuyển từ hệ OpenCV Camera về hệ thân drone FLU (cộng lệch gắn camera p_cam_in_body = 12.26 cm)
  // rồi tính vector từ tâm drone tới TÂM SÀN RÃNH DOCK (0, 0, dock_.floor_z_m = 0.012 m).
  const cv::Matx33d R_cb = camera_.R_body_to_cam.t();
  const cv::Matx33d R_dock_to_body = R_cb * R_cd;
  const cv::Matx33d R_body_to_dock = R_dock_to_body.t();
  const cv::Vec3d p_dock_in_body = camera_.p_cam_in_body + R_cb * tvec;
  const cv::Vec3d p_body_in_dock = -(R_body_to_dock * p_dock_in_body);
  const cv::Vec3d p_dock_floor_in_body =
      p_dock_in_body + R_dock_to_body * cv::Vec3d(0.0, 0.0, dock_.floor_z_m);

  est.pnp_ok = true;
  est.method = method;
  est.p_body_in_dock_flu = p_body_in_dock;
  est.h_above_floor_m = p_body_in_dock[2] - dock_.floor_z_m;
  est.p_dock_in_body_flu = p_dock_in_body;
  est.p_dock_floor_in_body_flu = p_dock_floor_in_body;
  est.yaw_body_in_dock_rad = std::atan2(R_body_to_dock(1, 0), R_body_to_dock(0, 0));
  est.reproj_px = reproj_px;
  est.rvec = cv::Vec3d(rvec_m.at<double>(0, 0), rvec_m.at<double>(1, 0), rvec_m.at<double>(2, 0));
  est.tvec = tvec;
  return est;
}

}  // namespace xb_precland

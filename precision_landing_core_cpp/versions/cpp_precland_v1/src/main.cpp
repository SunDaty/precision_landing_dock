// Baseline C++17 + Qt (QUdpSocket / QTimer) + OpenCV C++ Precision Landing Controller (v1).
// Streams MAVLink v2 LANDING_TARGET (MAV_FRAME_BODY_FRD=12, position_valid=1) to ArduPilot.

// [BƯỚC 7 — C++] Chương trình chính C++17 / Qt (QUdpSocket + QTimer) / OpenCV C++ (version mẫu v1).
// Đóng gói luồng hoàn chỉnh: YAML -> Camera -> ArUco SQPNP -> 6 Cổng An Toàn -> MAVLink v2 LANDING_TARGET.
// Build với -DENABLE_GZ_CAMERA=OFF khi triển khai trên Raspberry Pi / Jetson (0 phụ thuộc Gazebo).
// Xem trình tự học từng bước tại STUDY_GUIDE_REAL_SYSTEM.md (Bước 7).

#include <QCommandLineOption>
#include <QCommandLineParser>
#include <QCoreApplication>
#include <QTimer>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>

#include "xb_precland/aruco_estimator.hpp"
#include "xb_precland/config_types.hpp"
#include "xb_precland/hud_renderer.hpp"
#include "xb_precland/icamera_source.hpp"
#include "xb_precland/mavlink_udp_client.hpp"
#include "xb_precland/opencv_camera_source.hpp"
#include "xb_precland/transforms.hpp"

#ifdef XB_HAS_GZ_CAMERA
#include "xb_precland/gz_camera_source.hpp"
#include "xb_precland/gz_image_publisher.hpp"
#endif

namespace {

std::atomic<bool> g_stop_requested{false};

void handleSignal(int /*sig*/) {
  g_stop_requested.store(true);
}

std::string formatIds(const std::vector<int> &ids) {
  std::ostringstream oss;
  oss << "[";
  for (std::size_t i = 0; i < ids.size(); ++i) {
    if (i > 0) oss << ",";
    oss << ids[i];
  }
  oss << "]";
  return oss.str();
}

// Chọn nguồn camera theo tham số --camera-source; phần Gazebo chỉ biên dịch khi bật -DENABLE_GZ_CAMERA=ON.
std::unique_ptr<xb_precland::ICameraSource> makeCameraSource(
    const QString &source_arg,
    const QString &device_arg,
    const QString &image_arg,
    const QString &gz_topic_arg,
    const QString &gz_partition_arg,
    const xb_precland::CameraConfig &cam_cfg) {
  const std::string src = source_arg.toLower().toStdString();
  if (src == "image") {
    const std::string path = image_arg.isEmpty() ? cam_cfg.source.image_path : image_arg.toStdString();
    return std::make_unique<xb_precland::StaticImageCameraSource>(path, cam_cfg.fps);
  }
  if (src == "gazebo") {
#ifdef XB_HAS_GZ_CAMERA
    const std::string topic = gz_topic_arg.isEmpty() ? cam_cfg.source.gazebo_topic : gz_topic_arg.toStdString();
    return std::make_unique<xb_precland::GzTransportCameraSource>(topic, gz_partition_arg.toStdString());
#else
    (void)gz_topic_arg;
    (void)gz_partition_arg;
    std::cerr << "[CTRL] ERROR: built with -DENABLE_GZ_CAMERA=OFF; Gazebo source unavailable.\n" << std::flush;
    return nullptr;
#endif
  }
  if (src == "rtsp") {
    const std::string url = device_arg.isEmpty() ? cam_cfg.source.rtsp_url : device_arg.toStdString();
    return std::make_unique<xb_precland::OpenCvCameraSource>(url, cam_cfg.width, cam_cfg.height, cam_cfg.fps, true);
  }
  if (src == "video") {
    return std::make_unique<xb_precland::OpenCvCameraSource>(device_arg.toStdString(), 0, 0, 0.0, false);
  }
  // Default: USB UVC / OpenCV device
  const std::string dev = device_arg.isEmpty() ? cam_cfg.source.device : device_arg.toStdString();
  return std::make_unique<xb_precland::OpenCvCameraSource>(dev, cam_cfg.width, cam_cfg.height, cam_cfg.fps, true);
}

}  // namespace

int main(int argc, char *argv[]) {
  QCoreApplication app(argc, argv);
  QCoreApplication::setApplicationName("xb_ctrl_precland_v1");

  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);

  // Giai đoạn 1: Đọc cờ dòng lệnh (YAML config, nguồn camera, cổng UDP MAVLink, --dry-run, tốc độ Hz).
  QCommandLineParser parser;
  parser.setApplicationDescription("C++17/Qt/OpenCV Precision Landing Controller v1 (LANDING_TARGET)");
  parser.addHelpOption();

  QCommandLineOption optCamCfg("camera-config", "Camera YAML path", "path");
  QCommandLineOption optDockCfg("dock-config", "Dock ArUco YAML path", "path");
  QCommandLineOption optLandCfg("landing-config", "Landing runtime YAML path", "path");
  QCommandLineOption optSrc("camera-source", "Camera source: gazebo|uvc|rtsp|video|image", "src", "image");
  QCommandLineOption optDevice("device", "USB device index/path or RTSP/video path", "dev", "");
  QCommandLineOption optImage("image", "Static image path (for --camera-source image)", "path", "");
  QCommandLineOption optGzTopic("gazebo-topic", "Gazebo image topic", "topic", "");
  QCommandLineOption optGzPart("gazebo-partition", "Optional GZ_PARTITION", "part", "");
  QCommandLineOption optUdpPort("mavlink-udp-port", "Local UDP port for MAVLink v2", "port", "14560");
  QCommandLineOption optDryRun("dry-run", "Disable MAVLink output (bench-test mode)");
  QCommandLineOption optHudFile("hud-file", "Optional atomic JPEG output path for GUI HUD", "path", "");
  QCommandLineOption optHudGzTopic("hud-gz-topic", "Optional Gazebo Image topic for real-time HUD", "topic", "");
  QCommandLineOption optMaxFrames("max-frames", "Stop after N frames (0 = run continuously)", "n", "0");
  QCommandLineOption optRateHz("rate-hz", "Controller loop frequency (Hz)", "hz", "20");

  parser.addOption(optCamCfg);
  parser.addOption(optDockCfg);
  parser.addOption(optLandCfg);
  parser.addOption(optSrc);
  parser.addOption(optDevice);
  parser.addOption(optImage);
  parser.addOption(optGzTopic);
  parser.addOption(optGzPart);
  parser.addOption(optUdpPort);
  parser.addOption(optDryRun);
  parser.addOption(optHudFile);
  parser.addOption(optHudGzTopic);
  parser.addOption(optMaxFrames);
  parser.addOption(optRateHz);
  parser.process(app);

  if (!parser.isSet(optCamCfg) || !parser.isSet(optDockCfg) || !parser.isSet(optLandCfg)) {
    std::cerr << "[CTRL] ERROR: --camera-config, --dock-config, and --landing-config are required.\n" << std::flush;
    return 2;
  }

  // Giai đoạn 2: Nạp 3 file YAML dùng chung với bản Python (precision_landing_core/config/).
  xb_precland::CameraConfig cam_cfg;
  xb_precland::DockArucoConfig dock_cfg;
  xb_precland::LandingRuntimeConfig land_cfg;
  try {
    cam_cfg = xb_precland::loadCameraConfig(parser.value(optCamCfg).toStdString());
    dock_cfg = xb_precland::loadDockConfig(parser.value(optDockCfg).toStdString());
    land_cfg = xb_precland::loadLandingConfig(parser.value(optLandCfg).toStdString());
  } catch (const std::exception &e) {
    std::cerr << "[CTRL] ERROR loading YAML config: " << e.what() << "\n" << std::flush;
    return 3;
  }

  // Giai đoạn 3: Khởi tạo bộ giải ArUco, mở camera và ràng buộc (bind) cổng UDP MAVLink (trừ khi --dry-run).
  xb_precland::ArucoPoseEstimator estimator(dock_cfg, cam_cfg);
  auto camera = makeCameraSource(
      parser.value(optSrc),
      parser.value(optDevice),
      parser.value(optImage),
      parser.value(optGzTopic),
      parser.value(optGzPart),
      cam_cfg);
  if (!camera || !camera->open()) {
    std::cerr << "[CTRL] ERROR: failed to open camera source '" << parser.value(optSrc).toStdString() << "'.\n"
              << std::flush;
    return 4;
  }

  const bool dry_run = parser.isSet(optDryRun);
  const auto udp_port = static_cast<std::uint16_t>(parser.value(optUdpPort).toUShort());
  xb_precland::MavlinkUdpClient mavlink(udp_port, static_cast<std::uint8_t>(land_cfg.mavlink.source_system));
  if (!dry_run) {
    if (!mavlink.bind()) {
      std::cerr << "[CTRL] ERROR: failed to bind QUdpSocket port " << udp_port << ".\n" << std::flush;
      return 5;
    }
    std::cout << "[CTRL] MAVLink UDP bound on port " << udp_port << " (waiting for ArduPilot HEARTBEAT)\n"
              << std::flush;
  } else {
    std::cout << "[CTRL] Running in --dry-run mode (MAVLink disabled)\n" << std::flush;
  }

  const std::string hud_file = parser.value(optHudFile).toStdString();
  const std::string hud_gz_topic = parser.value(optHudGzTopic).toStdString();
#ifdef XB_HAS_GZ_CAMERA
  std::unique_ptr<xb_precland::GzTransportImagePublisher> gz_hud_pub;
  if (!hud_gz_topic.empty()) {
    gz_hud_pub = std::make_unique<xb_precland::GzTransportImagePublisher>(
        hud_gz_topic, parser.value(optGzPart).toStdString());
    if (!gz_hud_pub->open()) {
      std::cerr << "[CTRL] WARNING: failed to advertise HUD topic '" << hud_gz_topic << "'\n" << std::flush;
      gz_hud_pub.reset();
    } else {
      std::cout << "[CTRL] Publishing live OpenCV HUD to Gazebo topic " << hud_gz_topic << "\n" << std::flush;
    }
  }
#else
  (void)hud_gz_topic;
#endif
  const int max_frames = parser.value(optMaxFrames).toInt();
  const double rate_hz = std::max(1.0, parser.value(optRateHz).toDouble());
  const int period_ms = std::max(10, static_cast<int>(1000.0 / rate_hz));

  std::uint64_t frames = 0;
  std::uint64_t targets_sent = 0;
  std::uint64_t false_positives = 0;
  auto last_hud_write = std::chrono::steady_clock::now() - std::chrono::seconds(1);

  // Giai đoạn 4: Vòng lặp định thời Qt (mặc định 15 Hz => mỗi 66 ms gọi hàm kiểm tra 1 lần).
  QTimer timer;
  timer.setInterval(period_ms);
  QObject::connect(&timer, &QTimer::timeout, [&]() {
    if (g_stop_requested.load()) {
      app.quit();
      return;
    }

    xb_precland::CameraFrame frame;
    if (!camera->readLatest(frame, 10)) {
      return;
    }
    ++frames;

    const auto est = estimator.estimate(frame.image, frame.timestamp_s, frame.is_rgb);
    false_positives += est.false_positive_ids.size();

    std::string status = "no_target";
    std::optional<xb_precland::LandingTargetMeasurement> meas;

    // 6 Cổng An Toàn (giống hệt PrecLandBridge bên Python; cổng tần số do chu kỳ QTimer điều tiết):
    //   Cổng 1: est.pnp_ok  |  Cổng 2: reproj_px <= max_reproj_px
    //   Cổng 3: z_FRD > 0   |  Cổng 4: min_range_m <= dist <= max_range_m
    //   Cổng 5: --dry-run / chờ heartbeat / mode LAND / công tắc RC ch7
    if (est.pnp_ok) {
      if (est.reproj_px > land_cfg.precland.max_reproj_px) {
        status = "high_reproj";
      } else {
        meas = xb_precland::fluToLandingTargetFrd(est.p_dock_floor_in_body_flu, land_cfg.precland.min_range_m);
        if (!meas.has_value()) {
          status = "invalid_frd_z";
        } else if (meas->distance_m < land_cfg.precland.min_range_m ||
                   meas->distance_m > land_cfg.precland.max_range_m) {
          status = "out_of_range";
        } else if (dry_run) {
          status = "dry_run";
        } else if (!mavlink.vehicleState().connected) {
          status = "wait_heartbeat";
        } else if (land_cfg.precland.send_only_in_land_mode && !mavlink.isLandMode()) {
          status = "mode_gate";
        } else {
          bool rc_paused = false;
          if (land_cfg.precland.allow_rc_override_pause) {
            const auto &rcs = mavlink.vehicleState().rc_channels;
            auto it = rcs.find(land_cfg.precland.rc_override_channel);
            if (it != rcs.end() && it->second >= land_cfg.precland.rc_override_pwm_min) {
              rc_paused = true;
            }
          }
          if (rc_paused) {
            status = "rc_override";
          } else if (mavlink.sendLandingTarget(*meas, frame.timestamp_s)) {
            ++targets_sent;
            status = "sent";
          } else {
            status = "send_failed";
          }
        }
      }
    }

    // In log chuẩn "[CTRL] ..." (GUI Tab 3 đọc trực tiếp dòng này để hiển thị số gói tgt & fp).
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "[CTRL] frames=" << frames
        << " tgt=" << targets_sent
        << " fp=" << false_positives
        << " ids=" << formatIds(est.detected_ids)
        << " reproj=" << est.reproj_px;
    if (meas.has_value()) {
      oss << std::showpos
          << " frd=(" << meas->x_frd_m << "," << meas->y_frd_m << "," << std::noshowpos << meas->z_frd_m << ")";
    }
    oss << " status=" << status << "\n";
    std::cout << oss.str() << std::flush;

    bool want_gz_hud = false;
#ifdef XB_HAS_GZ_CAMERA
    want_gz_hud = (gz_hud_pub != nullptr);
#endif
    const auto now_t = std::chrono::steady_clock::now();
    const bool want_file_hud =
        (!hud_file.empty() && std::chrono::duration<double>(now_t - last_hud_write).count() >= 0.12);
    if (want_gz_hud || want_file_hud) {
      const cv::Mat hud = xb_precland::renderArucoHudBgr(
          frame.image, frame.is_rgb, est, dock_cfg, cam_cfg,
          false_positives, "cpp_precland_v1", cv::Size(640, 360));
#ifdef XB_HAS_GZ_CAMERA
      if (gz_hud_pub) {
        gz_hud_pub->publishBgr(hud, frame.timestamp_s);
      }
#endif
      if (want_file_hud) {
        last_hud_write = now_t;
        xb_precland::saveHudJpegAtomic(hud, hud_file, 82);
      }
    }

    if (max_frames > 0 && static_cast<int>(frames) >= max_frames) {
      app.quit();
    }
  });

  // Giai đoạn 5: Chạy event loop Qt; khi thoát thì đóng camera và socket UDP sạch sẽ.
  timer.start();
  const int rc = app.exec();
#ifdef XB_HAS_GZ_CAMERA
  if (gz_hud_pub) {
    gz_hud_pub->close();
  }
#endif
  camera->close();
  mavlink.close();
  return rc;
}

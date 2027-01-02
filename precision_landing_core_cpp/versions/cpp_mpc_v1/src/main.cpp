// C++17 + Qt (QUdpSocket / QTimer) + OpenCV C++ (ArUco SQPNP) + Eigen3 Riccati-ADMM DOB-MPC.
// Runs in ArduPilot GUIDED mode (SET_POSITION_TARGET_LOCAL_NED Vel+Accel+Yaw @ 30 Hz, type_mask=0x0807),
// then smoothly hands off to LAND (with LANDING_TARGET pre-warm) once centered near the dock floor.

#include <QCommandLineOption>
#include <QCommandLineParser>
#include <QCoreApplication>
#include <QTimer>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "landing_fsm.hpp"
#include "mpc_config.hpp"
#include "mpc_solver.hpp"
#include "state_observer.hpp"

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

#ifndef XB_MPC_DEFAULT_YAML
#define XB_MPC_DEFAULT_YAML "mpc_params.yaml"
#endif

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::uint32_t kArduCopterGuidedMode = 4;
constexpr std::uint32_t kArduCopterLandMode = 9;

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
  const std::string dev = device_arg.isEmpty() ? cam_cfg.source.device : device_arg.toStdString();
  return std::make_unique<xb_precland::OpenCvCameraSource>(dev, cam_cfg.width, cam_cfg.height, cam_cfg.fps, true);
}

cv::Mat composeMpcHud(
    const cv::Mat &src_frame,
    bool is_rgb,
    const xb_precland::ArucoEstimate &est,
    const xb_precland::DockArucoConfig &dock_cfg,
    const xb_precland::CameraConfig &cam_cfg,
    std::uint64_t total_fp,
    const xb_mpc::RelativeState &rel,
    const xb_mpc::ControlDecision &dec) {
  cv::Mat view = xb_precland::renderArucoHudBgr(
      src_frame, is_rgb, est, dock_cfg, cam_cfg, total_fp, "cpp_mpc_v1", cv::Size(640, 360));

  const int cx = view.cols / 2;
  const int cy = view.rows / 2;

  // LESO wind disturbance arrow (d_hat in Dock-FRD: +X up, +Y right)
  const double px_per_mss = 45.0;
  const cv::Point arrow_end(
      std::clamp(cx + static_cast<int>(rel.d_hat_eff.y() * px_per_mss), 10, view.cols - 10),
      std::clamp(cy - static_cast<int>(rel.d_hat_eff.x() * px_per_mss), 36, view.rows - 10));
  if (rel.d_hat_eff.head<2>().norm() > 0.03) {
    cv::arrowedLine(view, cv::Point(cx, cy), arrow_end, cv::Scalar(0, 140, 255), 2, cv::LINE_AA, 0, 0.28);
  }

  // Predicted 20-step MPC horizon trajectory (x_d up, y_d right)
  if (!dec.mpc.pred_pos_d.empty()) {
    const double scale = 220.0;
    for (std::size_t k = 1; k < dec.mpc.pred_pos_d.size(); ++k) {
      const auto &p0 = dec.mpc.pred_pos_d[k - 1];
      const auto &p1 = dec.mpc.pred_pos_d[k];
      const cv::Point pt0(std::clamp(cx + static_cast<int>(p0.y() * scale), 0, view.cols - 1),
                          std::clamp(cy - static_cast<int>(p0.x() * scale), 30, view.rows - 1));
      const cv::Point pt1(std::clamp(cx + static_cast<int>(p1.y() * scale), 0, view.cols - 1),
                          std::clamp(cy - static_cast<int>(p1.x() * scale), 30, view.rows - 1));
      cv::line(view, pt0, pt1, cv::Scalar(60, 235, 110), 2, cv::LINE_AA);
    }
  }

  // Semi-transparent bottom MPC status strip
  cv::Mat roi = view(cv::Rect(0, view.rows - 26, view.cols, 26));
  cv::Mat overlay = roi.clone();
  overlay.setTo(cv::Scalar(24, 26, 30));
  cv::addWeighted(overlay, 0.78, roi, 0.22, 0.0, roi);

  std::ostringstream btm;
  btm << "FSM=" << xb_mpc::fsmStateName(dec.state)
      << std::fixed << std::setprecision(2) << std::showpos
      << " | d_hat=(" << rel.d_hat_eff.x() << "," << rel.d_hat_eff.y() << ") m/s^2"
      << " u=(" << dec.u_cmd_d.x() << "," << dec.u_cmd_d.y() << "," << dec.u_cmd_d.z() << ")"
      << std::noshowpos
      << " | QP=" << dec.mpc.solve_time_ms << "ms";
  cv::putText(view, btm.str(), cv::Point(8, view.rows - 8), cv::FONT_HERSHEY_SIMPLEX, 0.41,
              cv::Scalar(160, 240, 255), 1, cv::LINE_AA);
  return view;
}

}  // namespace

int main(int argc, char *argv[]) {
  QCoreApplication app(argc, argv);
  QCoreApplication::setApplicationName("xb_ctrl_cpp_mpc_v1");

  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);

  QCommandLineParser parser;
  parser.setApplicationDescription("C++17/Qt/OpenCV/Eigen3 DOB-MPC Precision Landing Controller (v1)");
  parser.addHelpOption();

  QCommandLineOption optCamCfg("camera-config", "Camera YAML path", "path");
  QCommandLineOption optDockCfg("dock-config", "Dock ArUco YAML path", "path");
  QCommandLineOption optLandCfg("landing-config", "Landing runtime YAML path", "path");
  QCommandLineOption optMpcCfg("mpc-config", "MPC tuning YAML path", "path", XB_MPC_DEFAULT_YAML);
  QCommandLineOption optSrc("camera-source", "Camera source: gazebo|uvc|rtsp|video|image", "src", "image");
  QCommandLineOption optDevice("device", "USB device index/path or RTSP/video path", "dev", "");
  QCommandLineOption optImage("image", "Static image path (for --camera-source image)", "path", "");
  QCommandLineOption optGzTopic("gazebo-topic", "Gazebo image topic", "topic", "");
  QCommandLineOption optGzPart("gazebo-partition", "Optional GZ_PARTITION", "part", "");
  QCommandLineOption optUdpPort("mavlink-udp-port", "Local UDP port for MAVLink v2", "port", "14560");
  QCommandLineOption optDryRun("dry-run", "Disable MAVLink output (bench-test mode)");
  QCommandLineOption optShowHud("show-hud", "Show optional OpenCV HUD overlay window");
  QCommandLineOption optHudFile("hud-file", "Optional atomic JPEG output path for GUI HUD", "path", "");
  QCommandLineOption optHudGzTopic("hud-gz-topic", "Optional Gazebo Image topic for real-time HUD", "topic", "");
  QCommandLineOption optMaxFrames("max-frames", "Stop after N vision frames (0 = run continuously)", "n", "0");
  QCommandLineOption optRateHz("rate-hz", "Override MPC loop frequency (Hz)", "hz", "0");

  parser.addOption(optCamCfg);
  parser.addOption(optDockCfg);
  parser.addOption(optLandCfg);
  parser.addOption(optMpcCfg);
  parser.addOption(optSrc);
  parser.addOption(optDevice);
  parser.addOption(optImage);
  parser.addOption(optGzTopic);
  parser.addOption(optGzPart);
  parser.addOption(optUdpPort);
  parser.addOption(optDryRun);
  parser.addOption(optShowHud);
  parser.addOption(optHudFile);
  parser.addOption(optHudGzTopic);
  parser.addOption(optMaxFrames);
  parser.addOption(optRateHz);
  parser.process(app);

  if (!parser.isSet(optCamCfg) || !parser.isSet(optDockCfg) || !parser.isSet(optLandCfg)) {
    std::cerr << "[CTRL] ERROR: --camera-config, --dock-config, and --landing-config are required.\n" << std::flush;
    return 2;
  }

  xb_precland::CameraConfig cam_cfg;
  xb_precland::DockArucoConfig dock_cfg;
  xb_precland::LandingRuntimeConfig land_cfg;
  xb_mpc::MpcParams mpc_params;
  try {
    cam_cfg = xb_precland::loadCameraConfig(parser.value(optCamCfg).toStdString());
    dock_cfg = xb_precland::loadDockConfig(parser.value(optDockCfg).toStdString());
    land_cfg = xb_precland::loadLandingConfig(parser.value(optLandCfg).toStdString());
    mpc_params = xb_mpc::loadMpcParams(parser.value(optMpcCfg).toStdString());
  } catch (const std::exception &e) {
    std::cerr << "[CTRL] ERROR loading YAML config: " << e.what() << "\n" << std::flush;
    return 3;
  }

  // Keep MPC slot half-width synced with active dock YAML automatically
  mpc_params.slot_half_width_m = dock_cfg.slot_width_m * 0.5;

  xb_precland::ArucoPoseEstimator estimator(dock_cfg, cam_cfg);
  xb_mpc::StateObserver observer(mpc_params);
  xb_mpc::DobMpcSolver solver(mpc_params);
  xb_mpc::LandingFsm fsm(mpc_params);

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
  const bool show_hud = parser.isSet(optShowHud);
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
  const auto udp_port = static_cast<std::uint16_t>(parser.value(optUdpPort).toUShort());
  xb_precland::MavlinkUdpClient mavlink(udp_port, static_cast<std::uint8_t>(land_cfg.mavlink.source_system));
  if (!dry_run) {
    if (!mavlink.bind()) {
      std::cerr << "[CTRL] ERROR: failed to bind QUdpSocket port " << udp_port << ".\n" << std::flush;
      return 5;
    }
    std::cout << "[CTRL] cpp_mpc_v1 MAVLink UDP bound on port " << udp_port
              << " (config=" << parser.value(optMpcCfg).toStdString() << ")\n" << std::flush;
  } else {
    std::cout << "[CTRL] cpp_mpc_v1 running in --dry-run mode (MAVLink disabled)\n" << std::flush;
  }

  const double override_hz = parser.value(optRateHz).toDouble();
  const double rate_hz = std::max(5.0, (override_hz > 0.0) ? override_hz : mpc_params.control_rate_hz);
  const int period_ms = std::max(10, static_cast<int>(1000.0 / rate_hz));
  const int max_frames = parser.value(optMaxFrames).toInt();

  const auto t_boot = std::chrono::steady_clock::now();
  auto mono_s = [&]() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t_boot).count();
  };

  struct VisionMailbox {
    std::uint64_t seq = 0;
    std::uint64_t total_fp = 0;
    double frame_ts = -1.0;
    xb_precland::ArucoEstimate est;
  };
  struct CtrlHudSnapshot {
    xb_mpc::RelativeState rel;
    xb_mpc::ControlDecision dec;
  };

  const bool use_async_vision = !(dry_run && max_frames > 0);
  bool has_gz_hud = false;
#ifdef XB_HAS_GZ_CAMERA
  has_gz_hud = (gz_hud_pub != nullptr);
#endif
  const bool want_any_hud = has_gz_hud || show_hud || !hud_file.empty();

  std::mutex vision_mtx;
  VisionMailbox v_mailbox;
  std::mutex ctrl_mtx;
  CtrlHudSnapshot ctrl_snap;
  std::atomic<bool> vision_stop{false};
  std::thread vision_thread;

  auto publish_or_draw_hud = [&](const xb_precland::CameraFrame &vframe,
                                 const xb_precland::ArucoEstimate &vest,
                                 std::uint64_t fp_snap,
                                 const xb_mpc::RelativeState &rel_snap,
                                 const xb_mpc::ControlDecision &dec_snap,
                                 double &last_file_s) {
    const double cur_s = mono_s();
    const bool want_file_hud = !hud_file.empty() && (dry_run || (cur_s - last_file_s) >= 0.12);
    if (!has_gz_hud && !show_hud && !want_file_hud) {
      return;
    }
    const cv::Mat hud = composeMpcHud(
        vframe.image, vframe.is_rgb, vest, dock_cfg, cam_cfg, fp_snap, rel_snap, dec_snap);
#ifdef XB_HAS_GZ_CAMERA
    if (gz_hud_pub) {
      gz_hud_pub->publishBgr(hud, vframe.timestamp_s);
    }
#endif
    if (want_file_hud) {
      last_file_s = cur_s;
      xb_precland::saveHudJpegAtomic(hud, hud_file, 82);
    }
    if (show_hud) {
      cv::imshow("cpp_mpc_v1 HUD", hud);
      cv::waitKey(1);
    }
  };

  if (use_async_vision) {
    vision_thread = std::thread([&]() {
      double last_v_ts = -1.0;
      double last_hud_file_s = -1.0;
      while (!vision_stop.load() && !g_stop_requested.load()) {
        xb_precland::CameraFrame vframe;
        if (!camera->readLatest(vframe, 40)) {
          continue;
        }
        if (!dry_run && vframe.timestamp_s == last_v_ts) {
          continue;
        }
        last_v_ts = vframe.timestamp_s;

        const xb_precland::ArucoEstimate vest =
            estimator.estimate(vframe.image, vframe.timestamp_s, vframe.is_rgb);
        std::uint64_t fp_snap = 0;
        {
          std::lock_guard<std::mutex> lk(vision_mtx);
          ++v_mailbox.seq;
          v_mailbox.total_fp += vest.false_positive_ids.size();
          v_mailbox.frame_ts = vframe.timestamp_s;
          v_mailbox.est = vest;
          fp_snap = v_mailbox.total_fp;
        }

        if (want_any_hud) {
          CtrlHudSnapshot snap;
          {
            std::lock_guard<std::mutex> lk(ctrl_mtx);
            snap = ctrl_snap;
          }
          publish_or_draw_hud(vframe, vest, fp_snap, snap.rel, snap.dec, last_hud_file_s);
        }
      }
      if (show_hud) {
        cv::destroyAllWindows();
      }
    });
  }

  std::uint64_t frames = 0;
  std::uint64_t cmds_sent = 0;
  std::uint64_t false_positives = 0;
  std::uint64_t tick_count = 0;
  double last_tick_s = mono_s();
  double last_mode_req_s = -10.0;
  double last_frame_ts = -1.0;
  double last_hud_write_s = -1.0;
  Eigen::Vector3d u_cmd_prev_d = Eigen::Vector3d::Zero();
  xb_precland::ArucoEstimate last_est;
  xb_precland::CameraFrame last_frame;
  std::string last_printed_fsm;

  QTimer timer;
  timer.setInterval(period_ms);
  QObject::connect(&timer, &QTimer::timeout, [&]() {
    if (g_stop_requested.load()) {
      app.quit();
      return;
    }

    const double now_s = mono_s();
    const double dt_s = std::clamp(now_s - last_tick_s, 0.005, 0.15);
    last_tick_s = now_s;
    ++tick_count;

    const auto &veh = mavlink.vehicleState();

    // 1. Non-blocking camera/vision update (async thread in live flight; sync in deterministic dry-run)
    bool got_new_frame = false;
    if (use_async_vision) {
      std::lock_guard<std::mutex> lk(vision_mtx);
      if (v_mailbox.seq != frames) {
        frames = v_mailbox.seq;
        false_positives = v_mailbox.total_fp;
        last_frame_ts = v_mailbox.frame_ts;
        last_est = v_mailbox.est;
        got_new_frame = true;
      }
    } else {
      xb_precland::CameraFrame frame;
      if (camera->readLatest(frame, 1)) {
        if (dry_run || frame.timestamp_s != last_frame_ts) {
          last_frame_ts = frame.timestamp_s;
          got_new_frame = true;
          ++frames;
          last_frame = std::move(frame);
          last_est = estimator.estimate(last_frame.image, last_frame.timestamp_s, last_frame.is_rgb);
          false_positives += last_est.false_positive_ids.size();
        }
      }
    }

    if (got_new_frame) {
      const bool in_recovery = (fsm.state() == xb_mpc::FsmState::RECOVERY_LOSS);
      if (dry_run) {
        xb_precland::VehicleState mock_veh;
        mock_veh.connected = true;
        mock_veh.armed = true;
        mock_veh.custom_mode = kArduCopterGuidedMode;
        mock_veh.last_attitude_ms = 1;
        mock_veh.last_local_pos_ms = 1;
        observer.updateVision(last_est, mock_veh, now_s, land_cfg.precland.max_reproj_px, true);
      } else if (veh.connected) {
        observer.updateVision(last_est, veh, now_s, land_cfg.precland.max_reproj_px, in_recovery);
      }
    }

    // 2. Step EKF3 relative projection + 3-axis LESO disturbance observer
    xb_precland::VehicleState eval_veh = veh;
    if (dry_run) {
      eval_veh.connected = true;
      eval_veh.armed = true;
      eval_veh.custom_mode = kArduCopterGuidedMode;
      eval_veh.last_attitude_ms = 1;
      eval_veh.last_local_pos_ms = 1;
    }
    const bool mpc_actively_driving =
        (!dry_run && veh.connected && veh.armed && mavlink.isGuidedMode() &&
         fsm.state() != xb_mpc::FsmState::WAIT_LOCK &&
         fsm.state() != xb_mpc::FsmState::TOUCHDOWN_LAND &&
         fsm.state() != xb_mpc::FsmState::ABORT_LAND &&
         fsm.state() != xb_mpc::FsmState::RC_PAUSE);
    const xb_mpc::RelativeState rel = observer.step(eval_veh, u_cmd_prev_d, now_s, dt_s, mpc_actively_driving);

    // 3. Check RC override switch
    bool rc_paused = false;
    if (mpc_params.allow_rc_override_pause && !dry_run) {
      const auto it = veh.rc_channels.find(mpc_params.rc_override_channel);
      if (it != veh.rc_channels.end() && it->second >= mpc_params.rc_override_pwm_min) {
        rc_paused = true;
      }
    }

    // 4. Step Landing FSM + Riccati-ADMM DOB-MPC solver
    const xb_mpc::ControlDecision dec = fsm.step(rel, solver, eval_veh.yaw_rad, rc_paused, now_s, dt_s);
    if (use_async_vision && want_any_hud) {
      std::lock_guard<std::mutex> lk(ctrl_mtx);
      ctrl_snap.rel = rel;
      ctrl_snap.dec = dec;
    }
    std::string status = dry_run ? "dry_run" : xb_mpc::fsmStateName(dec.state);

    // Pre-warm ArduPilot AC_PrecLand estimator passively before LAND handoff
    if (!dry_run && got_new_frame && dec.prewarm_landing_target && last_est.pnp_ok &&
        last_est.reproj_px <= land_cfg.precland.max_reproj_px) {
      const auto meas = xb_precland::fluToLandingTargetFrd(
          last_est.p_dock_floor_in_body_flu, land_cfg.precland.min_range_m);
      if (meas.has_value()) {
        mavlink.sendLandingTarget(*meas, last_frame_ts);
      }
    }

    // 5. Transmit MAVLink v2 commands
    if (!dry_run && veh.connected && veh.armed) {
      if (dec.action == xb_mpc::CommandAction::VEL_ACCEL_NED) {
        if (!mavlink.isGuidedMode() && (now_s - last_mode_req_s) >= 0.5) {
          mavlink.sendSetMode(kArduCopterGuidedMode);
          last_mode_req_s = now_s;
        }
        if (mavlink.isGuidedMode()) {
          if (mavlink.sendVelAccelNed(
                  static_cast<float>(dec.vel_ned_ms.x()),
                  static_cast<float>(dec.vel_ned_ms.y()),
                  static_cast<float>(dec.vel_ned_ms.z()),
                  static_cast<float>(dec.accel_ned_mss.x()),
                  static_cast<float>(dec.accel_ned_mss.y()),
                  static_cast<float>(dec.accel_ned_mss.z()),
                  static_cast<float>(dec.yaw_cmd_ned_rad))) {
            u_cmd_prev_d = dec.u_cmd_d;
            ++cmds_sent;
            status = "sent_mpc";
          }
        }
      } else if (dec.action == xb_mpc::CommandAction::SWITCH_LAND) {
        if (!mavlink.isLandMode() && (now_s - last_mode_req_s) >= 0.4) {
          mavlink.sendSetMode(kArduCopterLandMode);
          last_mode_req_s = now_s;
        }
        status = "handoff_land";
        if (got_new_frame && last_est.pnp_ok) {
          ++cmds_sent;
        }
      }
    } else if (dry_run && dec.action == xb_mpc::CommandAction::VEL_ACCEL_NED) {
      u_cmd_prev_d = dec.u_cmd_d;
    }

    if (!use_async_vision && want_any_hud && got_new_frame) {
      publish_or_draw_hud(last_frame, last_est, false_positives, rel, dec, last_hud_write_s);
    }

    // 6. Log standardized [CTRL] line (parsed by Tab 3 GUI) at ~6 Hz or on FSM state transition
    const std::string cur_fsm_name = xb_mpc::fsmStateName(dec.state);
    if (dry_run || cur_fsm_name != last_printed_fsm || (tick_count % 5 == 0)) {
      last_printed_fsm = cur_fsm_name;
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(3)
          << "[CTRL] frames=" << frames
          << " tgt=" << cmds_sent
          << " fp=" << false_positives
          << " ids=" << formatIds(last_est.detected_ids)
          << " fsm=" << cur_fsm_name
          << std::setprecision(2)
          << " reproj=" << last_est.reproj_px
          << " h=" << rel.h_above_floor_m
          << std::showpos
          << " pos_d=(" << rel.pos_d.x() << "," << rel.pos_d.y() << ")"
          << " d_hat=(" << rel.d_hat_eff.x() << "," << rel.d_hat_eff.y() << "," << rel.d_hat_eff.z() << ")"
          << " u_d=(" << dec.u_cmd_d.x() << "," << dec.u_cmd_d.y() << "," << dec.u_cmd_d.z() << ")"
          << std::noshowpos
          << " yaw_e=" << (rel.yaw_err_ned_rad * 180.0 / kPi)
          << " qp_ms=" << dec.mpc.solve_time_ms
          << " it=" << dec.mpc.iterations
          << " status=" << status << "\n";
      std::cout << oss.str() << std::flush;
    }

    if (max_frames > 0 && static_cast<int>(frames) >= max_frames) {
      app.quit();
    }
  });

  timer.start();
  const int rc = app.exec();
  vision_stop.store(true);
  camera->close();
  if (vision_thread.joinable()) {
    vision_thread.join();
  }
  if (!use_async_vision && show_hud) {
    cv::destroyAllWindows();
  }
#ifdef XB_HAS_GZ_CAMERA
  if (gz_hud_pub) {
    gz_hud_pub->close();
  }
#endif
  mavlink.close();
  return rc;
}

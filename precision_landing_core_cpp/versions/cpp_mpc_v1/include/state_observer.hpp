#pragma once

#include <Eigen/Dense>
#include <cstdint>

#include "mpc_config.hpp"
#include "xb_precland/aruco_estimator.hpp"
#include "xb_precland/mavlink_udp_client.hpp"

namespace xb_mpc {

struct RelativeState {
  bool valid = false;          // True once dock pose initialized from ArUco
  bool vision_fresh = false;   // True if vision updated recently
  double time_since_vision_s = 1e6;

  // Estimated stationary dock pose in LOCAL_NED
  Eigen::Vector3d dock_pos_ned = Eigen::Vector3d::Zero();
  double dock_yaw_ned = 0.0;

  // Drone relative position & velocity in Dock-FRD (+X slot fwd, +Y right, +Z down)
  Eigen::Vector3d pos_d = Eigen::Vector3d::Zero();
  Eigen::Vector3d vel_d = Eigen::Vector3d::Zero();
  double h_above_floor_m = 0.0;
  double yaw_err_ned_rad = 0.0;  // wrap(drone_yaw_ned - dock_yaw_ned)

  // LESO disturbance acceleration estimate in Dock-FRD (m/s^2)
  Eigen::Vector3d d_hat_raw = Eigen::Vector3d::Zero();
  Eigen::Vector3d d_hat_eff = Eigen::Vector3d::Zero();  // after V-funnel wind-shadow bleed

  // Last vision diagnostics
  double last_reproj_px = 0.0;
  int consec_valid_frames = 0;
  int last_num_tags = 0;
};

class StateObserver {
 public:
  explicit StateObserver(const MpcParams &params);

  void reset();
  void setParams(const MpcParams &params);

  // Update stationary dock NED estimate from a valid ArUco SQPNP frame.
  // Returns true if the measurement was accepted.
  bool updateVision(
      const xb_precland::ArucoEstimate &est,
      const xb_precland::VehicleState &veh,
      double now_s,
      double max_reproj_px,
      bool allow_reinit_jump = false);

  // Step EKF3 relative state projection and 3-axis LESO disturbance observer.
  RelativeState step(
      const xb_precland::VehicleState &veh,
      const Eigen::Vector3d &u_cmd_prev_d,
      double now_s,
      double dt_s,
      bool leso_active = true);

  // Coordinate rotation helpers (verified Aerospace ZYX Euler)
  static Eigen::Matrix3d bodyFrdToNed(double roll, double pitch, double yaw);
  static Eigen::Vector2d nedToDockHoriz(const Eigen::Vector2d &v_ne, double dock_yaw_ned);
  static Eigen::Vector2d dockToNedHoriz(const Eigen::Vector2d &v_xy_d, double dock_yaw_ned);

  const RelativeState &state() const { return state_; }

 private:
  void updateLesoAxis(
      int axis,
      double p_meas,
      double v_meas,
      double u_prev,
      double tau_v,
      double omega_o,
      double d_max,
      double dt);

  MpcParams params_;
  RelativeState state_;
  bool has_dock_ = false;
  double last_vision_s_ = -1.0;

  // LESO internal states per axis [p_hat, v_hat, d_hat]
  bool leso_initialized_ = false;
  Eigen::Vector3d p_hat_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_hat_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d d_hat_ = Eigen::Vector3d::Zero();
};

}  // namespace xb_mpc

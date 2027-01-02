#include "state_observer.hpp"

#include <algorithm>
#include <cmath>

#include "xb_precland/transforms.hpp"

namespace xb_mpc {

StateObserver::StateObserver(const MpcParams &params) : params_(params) {}

void StateObserver::setParams(const MpcParams &params) {
  params_ = params;
}

void StateObserver::reset() {
  state_ = RelativeState{};
  has_dock_ = false;
  last_vision_s_ = -1.0;
  leso_initialized_ = false;
  p_hat_.setZero();
  v_hat_.setZero();
  d_hat_.setZero();
}

Eigen::Matrix3d StateObserver::bodyFrdToNed(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll), sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw), sy = std::sin(yaw);

  Eigen::Matrix3d R;
  R(0, 0) = cy * cp;
  R(0, 1) = cy * sp * sr - sy * cr;
  R(0, 2) = cy * sp * cr + sy * sr;
  R(1, 0) = sy * cp;
  R(1, 1) = sy * sp * sr + cy * cr;
  R(1, 2) = sy * sp * cr - cy * sr;
  R(2, 0) = -sp;
  R(2, 1) = cp * sr;
  R(2, 2) = cp * cr;
  return R;
}

Eigen::Vector2d StateObserver::nedToDockHoriz(const Eigen::Vector2d &v_ne, double dock_yaw_ned) {
  const double c = std::cos(dock_yaw_ned);
  const double s = std::sin(dock_yaw_ned);
  return Eigen::Vector2d(c * v_ne.x() + s * v_ne.y(), -s * v_ne.x() + c * v_ne.y());
}

Eigen::Vector2d StateObserver::dockToNedHoriz(const Eigen::Vector2d &v_xy_d, double dock_yaw_ned) {
  const double c = std::cos(dock_yaw_ned);
  const double s = std::sin(dock_yaw_ned);
  return Eigen::Vector2d(c * v_xy_d.x() - s * v_xy_d.y(), s * v_xy_d.x() + c * v_xy_d.y());
}

bool StateObserver::updateVision(
    const xb_precland::ArucoEstimate &est,
    const xb_precland::VehicleState &veh,
    double now_s,
    double max_reproj_px,
    bool allow_reinit_jump) {
  if (!est.pnp_ok || est.reproj_px > max_reproj_px) {
    state_.consec_valid_frames = 0;
    return false;
  }
  // Never fuse vision against stale/zero-initialized attitude or LOCAL_POSITION_NED
  if (!veh.connected || veh.last_attitude_ms == 0 || veh.last_local_pos_ms == 0) {
    return false;
  }
  // Guard against noisy single-marker PnP flips when dock is already locked
  if (has_dock_ && !allow_reinit_jump && est.detected_ids.size() == 1 && est.reproj_px > 1.2) {
    return false;
  }

  // Body FLU -> Body FRD
  const cv::Vec3d p_tgt_flu = est.p_dock_floor_in_body_flu;
  const Eigen::Vector3d p_tgt_body_frd(p_tgt_flu[0], -p_tgt_flu[1], -p_tgt_flu[2]);
  if (p_tgt_body_frd.z() <= 0.01) {
    state_.consec_valid_frames = 0;
    return false;
  }

  // Tilt-compensated dock floor position in LOCAL_NED (dynamic, zero hardcoded heading)
  const Eigen::Matrix3d R_nb = bodyFrdToNed(veh.roll_rad, veh.pitch_rad, veh.yaw_rad);
  const Eigen::Vector3d drone_pos_ned(veh.pos_n_m, veh.pos_e_m, veh.pos_d_m);
  const Eigen::Vector3d dock_meas_ned = drone_pos_ned + R_nb * p_tgt_body_frd;

  // Dock +X axis heading in LOCAL_NED:
  // yaw_body_in_dock_rad is CCW around +Z_up; yaw_ned is CW around +Z_down.
  // Hence yaw_drone_ned = yaw_dock_ned - yaw_body_in_dock_rad.
  const double dock_yaw_meas = xb_precland::wrapRad(veh.yaw_rad + est.yaw_body_in_dock_rad);

  if (!has_dock_ || allow_reinit_jump) {
    state_.dock_pos_ned = dock_meas_ned;
    state_.dock_yaw_ned = dock_yaw_meas;
    has_dock_ = true;
  } else {
    Eigen::Vector3d innov = dock_meas_ned - state_.dock_pos_ned;
    const double nrm = innov.norm();
    if (nrm > params_.dock_jump_clamp_m && params_.dock_jump_clamp_m > 0.0) {
      innov *= (params_.dock_jump_clamp_m / nrm);
    }
    const double conf = 1.0 / (1.0 + 0.25 * std::max(0.0, est.reproj_px));
    const double alpha_p = std::clamp(params_.dock_pos_alpha * conf, 0.08, 0.85);
    state_.dock_pos_ned += alpha_p * innov;

    double dyaw = xb_precland::wrapRad(dock_yaw_meas - state_.dock_yaw_ned);
    dyaw = std::clamp(dyaw, -params_.dock_yaw_jump_clamp_rad, params_.dock_yaw_jump_clamp_rad);
    const double alpha_y = std::clamp(params_.dock_yaw_alpha * conf, 0.05, 0.70);
    state_.dock_yaw_ned = xb_precland::wrapRad(state_.dock_yaw_ned + alpha_y * dyaw);
  }

  last_vision_s_ = now_s;
  state_.valid = true;
  state_.vision_fresh = true;
  state_.time_since_vision_s = 0.0;
  state_.last_reproj_px = est.reproj_px;
  state_.last_num_tags = static_cast<int>(est.detected_ids.size());
  ++state_.consec_valid_frames;
  return true;
}

void StateObserver::updateLesoAxis(
    int axis,
    double p_meas,
    double v_meas,
    double u_prev,
    double tau_v,
    double omega_o,
    double d_max,
    double dt) {
  const double inv_tau = 1.0 / std::max(0.05, tau_v);
  const double b1 = 3.0 * omega_o;
  const double b2 = 3.0 * omega_o * omega_o;
  const double b3 = omega_o * omega_o * omega_o;

  // Using measured velocity v_meas in the known damping term yields exact (s + omega_o)^3
  // error dynamics (no slow overdamped pole from 1/tau * b1).
  constexpr int kSub = 2;
  const double h = dt / kSub;
  for (int s = 0; s < kSub; ++s) {
    const double err = p_meas - p_hat_[axis];
    const double dp = v_hat_[axis] + b1 * err;
    const double dv = inv_tau * (u_prev - v_meas) + d_hat_[axis] + b2 * err;
    const double dd = b3 * err;

    p_hat_[axis] += h * dp;
    v_hat_[axis] += h * dv;
    d_hat_[axis] = std::clamp(d_hat_[axis] + h * dd, -d_max, d_max);
  }
}

RelativeState StateObserver::step(
    const xb_precland::VehicleState &veh,
    const Eigen::Vector3d &u_cmd_prev_d,
    double now_s,
    double dt_s,
    bool leso_active) {
  if (!has_dock_) {
    state_.valid = false;
    state_.vision_fresh = false;
    state_.time_since_vision_s = 1e6;
    return state_;
  }

  const double dt = std::clamp(dt_s, 0.005, 0.10);
  state_.time_since_vision_s = (last_vision_s_ >= 0.0) ? std::max(0.0, now_s - last_vision_s_) : 1e6;
  state_.vision_fresh = (state_.time_since_vision_s <= 0.35);

  const Eigen::Vector3d drone_pos_ned(veh.pos_n_m, veh.pos_e_m, veh.pos_d_m);
  const Eigen::Vector3d drone_vel_ned(veh.vel_n_ms, veh.vel_e_ms, veh.vel_d_ms);
  const Eigen::Vector3d rel_ned = drone_pos_ned - state_.dock_pos_ned;

  const Eigen::Vector2d p_xy_d = nedToDockHoriz(rel_ned.head<2>(), state_.dock_yaw_ned);
  const Eigen::Vector2d v_xy_d = nedToDockHoriz(drone_vel_ned.head<2>(), state_.dock_yaw_ned);

  state_.pos_d = Eigen::Vector3d(p_xy_d.x(), p_xy_d.y(), rel_ned.z());
  state_.vel_d = Eigen::Vector3d(v_xy_d.x(), v_xy_d.y(), drone_vel_ned.z());
  state_.h_above_floor_m = -state_.pos_d.z();
  state_.yaw_err_ned_rad = xb_precland::wrapRad(veh.yaw_rad - state_.dock_yaw_ned);

  if (!leso_initialized_) {
    p_hat_ = state_.pos_d;
    v_hat_ = state_.vel_d;
    d_hat_.setZero();
    leso_initialized_ = true;
  } else if (leso_active) {
    updateLesoAxis(0, state_.pos_d.x(), state_.vel_d.x(), u_cmd_prev_d.x(), params_.tau_vel_xy_s, params_.omega_o_xy, params_.d_max_xy_mss, dt);
    updateLesoAxis(1, state_.pos_d.y(), state_.vel_d.y(), u_cmd_prev_d.y(), params_.tau_vel_xy_s, params_.omega_o_xy, params_.d_max_xy_mss, dt);
    updateLesoAxis(2, state_.pos_d.z(), state_.vel_d.z(), u_cmd_prev_d.z(), params_.tau_vel_z_s, params_.omega_o_z, params_.d_max_z_mss, dt);
  } else {
    // Track state passively while inactive (WAIT_LOCK / LAND) and decay d_hat to avoid windup
    p_hat_ = state_.pos_d;
    v_hat_ = state_.vel_d;
    d_hat_ *= std::exp(-2.0 * dt);
  }

  state_.d_hat_raw = d_hat_;

  // V-funnel wind-shadow bleed: scale horizontal disturbance expectation smoothly inside shelter
  double shadow_scale = 1.0;
  if (params_.wind_shadow_h_m > 0.01 && state_.h_above_floor_m < params_.wind_shadow_h_m) {
    const double frac = std::clamp(state_.h_above_floor_m / params_.wind_shadow_h_m, 0.0, 1.0);
    shadow_scale = params_.wind_shadow_min_scale + (1.0 - params_.wind_shadow_min_scale) * frac;
  }
  state_.d_hat_eff = Eigen::Vector3d(
      d_hat_.x() * shadow_scale,
      d_hat_.y() * shadow_scale,
      d_hat_.z());

  return state_;
}

}  // namespace xb_mpc

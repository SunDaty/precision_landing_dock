#include "landing_fsm.hpp"

#include <algorithm>
#include <cmath>

#include "xb_precland/transforms.hpp"

namespace xb_mpc {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

const char *fsmStateName(FsmState s) {
  switch (s) {
    case FsmState::WAIT_LOCK:      return "WAIT_LOCK";
    case FsmState::ALIGN_HIGH:     return "ALIGN_HIGH";
    case FsmState::MPC_DESCENT:    return "MPC_DESCENT";
    case FsmState::FINAL_FUNNEL:   return "FINAL_FUNNEL";
    case FsmState::TOUCHDOWN_LAND: return "TOUCHDOWN_LAND";
    case FsmState::RECOVERY_LOSS:  return "RECOVERY_LOSS";
    case FsmState::ABORT_LAND:     return "ABORT_LAND";
    case FsmState::RC_PAUSE:       return "RC_PAUSE";
  }
  return "UNKNOWN";
}

LandingFsm::LandingFsm(const MpcParams &params) : params_(params) {}

void LandingFsm::setParams(const MpcParams &params) {
  params_ = params;
}

void LandingFsm::reset() {
  state_ = FsmState::WAIT_LOCK;
  u_prev_d_.setZero();
  lock_start_s_ = -1.0;
  recovery_hold_z_d_ = -1.0;
  recovery_attempts_ = 0;
  recovery_climb_counted_ = false;
  yaw_cmd_ned_ = 0.0;
  yaw_cmd_init_ = false;
}

double LandingFsm::computeGatedDescentSpeed(const RelativeState &rel, const DobMpcSolver &solver) const {
  const double h = std::max(0.0, rel.h_above_floor_m);
  const double frac_h = std::clamp((h - 0.22) / 0.43, 0.0, 1.0);
  const double vz_base = params_.vz_low_ms + frac_h * (params_.vz_high_ms - params_.vz_low_ms);

  const double y_cone = solver.funnelLateralHalfWidth(h);
  const double sigma_y = std::max(0.022, 0.75 * y_cone);
  const double sigma_x = std::max(0.055, 0.12 + 0.20 * h);
  const double sigma_yaw = std::max(0.05, params_.sigma_yaw_deg * (kPi / 180.0));

  const double ey = rel.pos_d.y() / sigma_y;
  const double ex = rel.pos_d.x() / sigma_x;
  const double epsi = rel.yaw_err_ned_rad / sigma_yaw;

  const double gate = std::exp(-(ey * ey + ex * ex + epsi * epsi));
  return std::clamp(vz_base * gate, 0.0, params_.v_z_down_max_ms);
}

double LandingFsm::computeSlewedYawCmd(double current_yaw_ned, double target_yaw_ned, double dt_s) const {
  const double err = xb_precland::wrapRad(target_yaw_ned - current_yaw_ned);
  const double max_step = std::max(0.05, params_.yaw_rate_max_rads * std::max(0.05, dt_s * 3.0));
  return xb_precland::wrapRad(current_yaw_ned + std::clamp(err, -max_step, max_step));
}

ControlDecision LandingFsm::step(
    const RelativeState &rel,
    DobMpcSolver &solver,
    double drone_yaw_ned_rad,
    bool rc_paused,
    double now_s,
    double dt_s) {
  ControlDecision dec;
  const double dt = std::clamp(dt_s, 0.01, 0.15);

  if (rc_paused) {
    state_ = FsmState::RC_PAUSE;
    dec.state = state_;
    dec.action = CommandAction::NONE;
    return dec;
  }

  // Stickiness once committed to LAND / ABORT_LAND
  if (state_ == FsmState::TOUCHDOWN_LAND || state_ == FsmState::ABORT_LAND) {
    dec.state = state_;
    dec.action = CommandAction::SWITCH_LAND;
    dec.prewarm_landing_target = rel.vision_fresh;
    return dec;
  }

  if (!rel.valid) {
    state_ = FsmState::WAIT_LOCK;
    lock_start_s_ = -1.0;
    dec.state = state_;
    dec.action = CommandAction::NONE;
    return dec;
  }

  if (!yaw_cmd_init_) {
    yaw_cmd_ned_ = drone_yaw_ned_rad;
    yaw_cmd_init_ = true;
  }

  const double abs_x = std::abs(rel.pos_d.x());
  const double abs_y = std::abs(rel.pos_d.y());
  const double xy_err = std::hypot(abs_x, abs_y);
  const double yaw_err_deg = std::abs(rel.yaw_err_ned_rad) * (180.0 / kPi);
  const double h = rel.h_above_floor_m;

  // WAIT_LOCK -> require consecutive valid vision lock before taking GUIDED control
  if (state_ == FsmState::WAIT_LOCK || state_ == FsmState::RC_PAUSE) {
    state_ = FsmState::WAIT_LOCK;
    if (rel.consec_valid_frames >= params_.min_lock_frames) {
      if (lock_start_s_ < 0.0) {
        lock_start_s_ = now_s;
      }
      if ((now_s - lock_start_s_) >= params_.lock_hold_s) {
        state_ = (xy_err > params_.h_align_threshold_m) ? FsmState::ALIGN_HIGH : FsmState::MPC_DESCENT;
        solver.resetWarmStart();
      }
    } else {
      lock_start_s_ = -1.0;
    }
    if (state_ == FsmState::WAIT_LOCK) {
      dec.state = state_;
      dec.action = CommandAction::NONE;
      return dec;
    }
  }

  // Near-floor touchdown priority: at macro distance (h <= h_handoff_land_m), brief FOV clipping
  // of the micro-tag is expected — hand off directly to LAND rather than climbing back into crosswind.
  const bool near_floor_centered =
      (h <= params_.h_handoff_land_m) &&
      (rel.time_since_vision_s <= 0.90) &&
      (abs_y <= params_.max_y_err_m) &&
      (abs_x <= params_.max_x_err_m) &&
      (yaw_err_deg <= params_.max_yaw_err_deg);
  if (near_floor_centered) {
    state_ = FsmState::TOUCHDOWN_LAND;
    dec.state = state_;
    dec.action = CommandAction::SWITCH_LAND;
    dec.prewarm_landing_target = rel.vision_fresh;
    return dec;
  }

  // 3-stage loss-of-target failsafe
  if (rel.time_since_vision_s > params_.lost_abort_land_s) {
    state_ = FsmState::ABORT_LAND;
    dec.state = state_;
    dec.action = CommandAction::SWITCH_LAND;
    return dec;
  }

  if (rel.time_since_vision_s > params_.lost_hold_s) {
    // If already safely inside the V-funnel shelter when tags clip, finish touchdown in LAND.
    const bool inside_funnel_shelter =
        (h <= params_.funnel_top_h_m) &&
        (abs_y <= 0.030) &&
        (abs_x <= 0.055) &&
        (yaw_err_deg <= 10.0);
    if (inside_funnel_shelter) {
      state_ = FsmState::TOUCHDOWN_LAND;
      dec.state = state_;
      dec.action = CommandAction::SWITCH_LAND;
      dec.prewarm_landing_target = rel.vision_fresh;
      return dec;
    }

    if (state_ != FsmState::RECOVERY_LOSS) {
      state_ = FsmState::RECOVERY_LOSS;
      recovery_hold_z_d_ = rel.pos_d.z();
      recovery_climb_counted_ = false;
    }
    const double target_h = std::min(params_.recovery_target_h_max_m, std::max(h + 0.35, 0.95));
    double vz_cmd = 0.0;  // +Z_d is down
    if (rel.time_since_vision_s <= params_.lost_climb_end_s) {
      if (!recovery_climb_counted_) {
        ++recovery_attempts_;
        recovery_climb_counted_ = true;
      }
      if (recovery_attempts_ > params_.max_recovery_attempts) {
        state_ = FsmState::ABORT_LAND;
        dec.state = state_;
        dec.action = CommandAction::SWITCH_LAND;
        return dec;
      }
      if (h < target_h) {
        vz_cmd = -params_.recovery_climb_vz_ms;
      }
      recovery_hold_z_d_ = std::max(-target_h, rel.pos_d.z());
    }

    MpcReference ref;
    ref.pos_d = rel.pos_d;
    ref.vel_d = rel.vel_d;
    ref.u_prev_d = u_prev_d_;
    ref.d_hat_d = rel.d_hat_eff;
    ref.target_pos_xy_d.setZero();
    ref.target_vz_down_ms = vz_cmd;
    ref.hold_alt_mode = (vz_cmd == 0.0);
    ref.hold_z_d_m = recovery_hold_z_d_;
    ref.tight_funnel = false;

    dec.mpc = solver.solve(ref);
    u_prev_d_ = dec.mpc.u_cmd_d;
    const Eigen::Vector2d v_ne = StateObserver::dockToNedHoriz(dec.mpc.u_cmd_d.head<2>(), rel.dock_yaw_ned);
    const Eigen::Vector2d a_ne = StateObserver::dockToNedHoriz(dec.mpc.a_ff_d.head<2>(), rel.dock_yaw_ned);
    yaw_cmd_ned_ = computeSlewedYawCmd(drone_yaw_ned_rad, rel.dock_yaw_ned, dt);

    dec.state = state_;
    dec.action = CommandAction::VEL_ACCEL_NED;
    dec.u_cmd_d = dec.mpc.u_cmd_d;
    dec.vel_ned_ms = Eigen::Vector3d(v_ne.x(), v_ne.y(), vz_cmd);
    dec.accel_ned_mss = Eigen::Vector3d(a_ne.x(), a_ne.y(), 0.0);
    dec.yaw_cmd_ned_rad = yaw_cmd_ned_;
    return dec;
  }

  // Recovered vision cleanly!
  if (state_ == FsmState::RECOVERY_LOSS) {
    state_ = (xy_err > params_.h_align_threshold_m) ? FsmState::ALIGN_HIGH : FsmState::MPC_DESCENT;
  }

  // Check TOUCHDOWN_LAND handoff criterion
  const bool centered_for_handoff =
      (h <= params_.h_handoff_land_m) &&
      (abs_y <= params_.max_y_err_m) &&
      (abs_x <= params_.max_x_err_m) &&
      (yaw_err_deg <= params_.max_yaw_err_deg);
  if (centered_for_handoff) {
    state_ = FsmState::TOUCHDOWN_LAND;
    dec.state = state_;
    dec.action = CommandAction::SWITCH_LAND;
    dec.prewarm_landing_target = true;
    return dec;
  }

  // Normal state transitions between ALIGN_HIGH / MPC_DESCENT / FINAL_FUNNEL
  if (h <= params_.h_final_funnel_m) {
    state_ = FsmState::FINAL_FUNNEL;
  } else if (xy_err > params_.h_align_threshold_m || yaw_err_deg > params_.align_yaw_tol_deg * 2.0) {
    state_ = FsmState::ALIGN_HIGH;
  } else {
    state_ = FsmState::MPC_DESCENT;
  }

  MpcReference ref;
  ref.pos_d = rel.pos_d;
  ref.vel_d = rel.vel_d;
  ref.u_prev_d = u_prev_d_;
  ref.d_hat_d = rel.d_hat_eff;
  ref.target_pos_xy_d.setZero();
  ref.tight_funnel = (state_ == FsmState::FINAL_FUNNEL);

  if (state_ == FsmState::ALIGN_HIGH || !rel.vision_fresh) {
    ref.hold_alt_mode = true;
    ref.hold_z_d_m = rel.pos_d.z();
    ref.target_vz_down_ms = 0.0;
  } else {
    ref.hold_alt_mode = false;
    ref.target_vz_down_ms = computeGatedDescentSpeed(rel, solver);
  }

  dec.mpc = solver.solve(ref);
  u_prev_d_ = dec.mpc.u_cmd_d;

  const Eigen::Vector2d v_ne = StateObserver::dockToNedHoriz(dec.mpc.u_cmd_d.head<2>(), rel.dock_yaw_ned);
  const Eigen::Vector2d a_ne = StateObserver::dockToNedHoriz(dec.mpc.a_ff_d.head<2>(), rel.dock_yaw_ned);
  yaw_cmd_ned_ = computeSlewedYawCmd(drone_yaw_ned_rad, rel.dock_yaw_ned, dt);

  dec.state = state_;
  dec.action = CommandAction::VEL_ACCEL_NED;
  dec.u_cmd_d = dec.mpc.u_cmd_d;
  dec.vel_ned_ms = Eigen::Vector3d(v_ne.x(), v_ne.y(), dec.mpc.u_cmd_d.z());
  dec.accel_ned_mss = Eigen::Vector3d(a_ne.x(), a_ne.y(), dec.mpc.a_ff_d.z());
  dec.yaw_cmd_ned_rad = yaw_cmd_ned_;
  dec.prewarm_landing_target = (h <= params_.prewarm_land_target_h_m) && rel.vision_fresh;
  return dec;
}

}  // namespace xb_mpc

#include "mpc_config.hpp"

#include <yaml-cpp/yaml.h>

namespace xb_mpc {

namespace {

template <typename T>
void readOpt(const YAML::Node &node, const char *key, T &out) {
  if (node && node[key] && !node[key].IsNull()) {
    out = node[key].as<T>();
  }
}

}  // namespace

MpcParams loadMpcParams(const std::string &yaml_path) {
  MpcParams p;
  const YAML::Node root = YAML::LoadFile(yaml_path);

  if (const auto n = root["loop"]) {
    readOpt(n, "control_rate_hz", p.control_rate_hz);
    readOpt(n, "dt_s", p.dt_s);
    readOpt(n, "horizon_steps", p.horizon_steps);
    readOpt(n, "admm_max_iters", p.admm_max_iters);
    readOpt(n, "admm_rho_x", p.admm_rho_x);
    readOpt(n, "admm_rho_u", p.admm_rho_u);
    readOpt(n, "admm_tol", p.admm_tol);
  }
  if (const auto n = root["model"]) {
    readOpt(n, "tau_vel_xy_s", p.tau_vel_xy_s);
    readOpt(n, "tau_vel_z_s", p.tau_vel_z_s);
  }
  if (const auto n = root["weights"]) {
    readOpt(n, "q_pos_xy", p.q_pos_xy);
    readOpt(n, "q_pos_xy_terminal", p.q_pos_xy_terminal);
    readOpt(n, "q_pos_z", p.q_pos_z);
    readOpt(n, "q_pos_z_terminal", p.q_pos_z_terminal);
    readOpt(n, "q_vel_xy", p.q_vel_xy);
    readOpt(n, "q_vel_xy_terminal", p.q_vel_xy_terminal);
    readOpt(n, "q_vel_z", p.q_vel_z);
    readOpt(n, "q_vel_z_terminal", p.q_vel_z_terminal);
    readOpt(n, "r_vel_cmd_xy", p.r_vel_cmd_xy);
    readOpt(n, "r_vel_cmd_z", p.r_vel_cmd_z);
    readOpt(n, "r_du_xy", p.r_du_xy);
    readOpt(n, "r_du_z", p.r_du_z);
    readOpt(n, "final_funnel_q_xy_scale", p.final_funnel_q_xy_scale);
  }
  if (const auto n = root["constraints"]) {
    readOpt(n, "v_xy_max_high_ms", p.v_xy_max_high_ms);
    readOpt(n, "v_xy_max_low_ms", p.v_xy_max_low_ms);
    readOpt(n, "v_z_down_max_ms", p.v_z_down_max_ms);
    readOpt(n, "v_z_climb_max_ms", p.v_z_climb_max_ms);
    readOpt(n, "a_xy_max_mss", p.a_xy_max_mss);
    readOpt(n, "a_z_max_mss", p.a_z_max_mss);
    readOpt(n, "ff_accel_gain_xy", p.ff_accel_gain_xy);
    readOpt(n, "ff_accel_gain_z", p.ff_accel_gain_z);
  }
  if (const auto n = root["observer"]) {
    readOpt(n, "dock_pos_alpha", p.dock_pos_alpha);
    readOpt(n, "dock_yaw_alpha", p.dock_yaw_alpha);
    readOpt(n, "dock_jump_clamp_m", p.dock_jump_clamp_m);
    readOpt(n, "dock_yaw_jump_clamp_rad", p.dock_yaw_jump_clamp_rad);
    readOpt(n, "omega_o_xy", p.omega_o_xy);
    readOpt(n, "omega_o_z", p.omega_o_z);
    readOpt(n, "d_max_xy_mss", p.d_max_xy_mss);
    readOpt(n, "d_max_z_mss", p.d_max_z_mss);
    readOpt(n, "wind_shadow_h_m", p.wind_shadow_h_m);
    readOpt(n, "wind_shadow_min_scale", p.wind_shadow_min_scale);
  }
  if (const auto n = root["yaw"]) {
    readOpt(n, "yaw_rate_max_rads", p.yaw_rate_max_rads);
    readOpt(n, "align_yaw_tol_deg", p.align_yaw_tol_deg);
  }
  if (const auto n = root["funnel_descent"]) {
    readOpt(n, "slot_half_width_m", p.slot_half_width_m);
    readOpt(n, "wing_slope_tan", p.wing_slope_tan);
    readOpt(n, "approach_slope_tan", p.approach_slope_tan);
    readOpt(n, "funnel_top_h_m", p.funnel_top_h_m);
    readOpt(n, "h_align_threshold_m", p.h_align_threshold_m);
    readOpt(n, "h_final_funnel_m", p.h_final_funnel_m);
    readOpt(n, "vz_high_ms", p.vz_high_ms);
    readOpt(n, "vz_low_ms", p.vz_low_ms);
    readOpt(n, "sigma_yaw_deg", p.sigma_yaw_deg);
    readOpt(n, "prewarm_land_target_h_m", p.prewarm_land_target_h_m);
  }
  if (const auto n = root["touchdown"]) {
    readOpt(n, "h_handoff_land_m", p.h_handoff_land_m);
    readOpt(n, "max_y_err_m", p.max_y_err_m);
    readOpt(n, "max_x_err_m", p.max_x_err_m);
    readOpt(n, "max_yaw_err_deg", p.max_yaw_err_deg);
    readOpt(n, "min_lock_frames", p.min_lock_frames);
    readOpt(n, "lock_hold_s", p.lock_hold_s);
  }
  if (const auto n = root["failsafe"]) {
    readOpt(n, "lost_hold_s", p.lost_hold_s);
    readOpt(n, "lost_climb_end_s", p.lost_climb_end_s);
    readOpt(n, "lost_abort_land_s", p.lost_abort_land_s);
    readOpt(n, "recovery_climb_vz_ms", p.recovery_climb_vz_ms);
    readOpt(n, "recovery_target_h_max_m", p.recovery_target_h_max_m);
    readOpt(n, "max_recovery_attempts", p.max_recovery_attempts);
    readOpt(n, "allow_rc_override_pause", p.allow_rc_override_pause);
    readOpt(n, "rc_override_channel", p.rc_override_channel);
    readOpt(n, "rc_override_pwm_min", p.rc_override_pwm_min);
  }
  return p;
}

}  // namespace xb_mpc

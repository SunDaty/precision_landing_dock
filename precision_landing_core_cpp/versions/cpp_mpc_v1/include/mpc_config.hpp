#pragma once

#include <string>

namespace xb_mpc {

struct MpcParams {
  // Loop & ADMM solver
  double control_rate_hz = 30.0;
  double dt_s = 0.05;
  int horizon_steps = 20;
  int admm_max_iters = 45;
  double admm_rho_x = 4.0;
  double admm_rho_u = 3.0;
  double admm_tol = 2.0e-3;

  // Inner-loop velocity lag model (ArduCopter Guided VelAccel)
  double tau_vel_xy_s = 0.55;
  double tau_vel_z_s = 0.45;

  // Cost weights
  double q_pos_xy = 12.0;
  double q_pos_xy_terminal = 28.0;
  double q_pos_z = 8.0;
  double q_pos_z_terminal = 18.0;
  double q_vel_xy = 5.5;
  double q_vel_xy_terminal = 12.0;
  double q_vel_z = 3.5;
  double q_vel_z_terminal = 8.0;
  double r_vel_cmd_xy = 0.50;
  double r_vel_cmd_z = 0.50;
  double r_du_xy = 8.0;
  double r_du_z = 4.5;
  double final_funnel_q_xy_scale = 1.45;

  // Box / disk constraints & feedforward scaling
  double v_xy_max_high_ms = 0.85;
  double v_xy_max_low_ms = 0.40;
  double v_z_down_max_ms = 0.42;
  double v_z_climb_max_ms = 0.40;
  double a_xy_max_mss = 2.0;
  double a_z_max_mss = 1.5;
  double ff_accel_gain_xy = 0.35;
  double ff_accel_gain_z = 0.25;

  // Vision + EKF3 fusion & LESO disturbance observer
  double dock_pos_alpha = 0.32;
  double dock_yaw_alpha = 0.25;
  double dock_jump_clamp_m = 0.22;
  double dock_yaw_jump_clamp_rad = 0.30;
  double omega_o_xy = 1.5;
  double omega_o_z = 1.0;
  double d_max_xy_mss = 1.8;
  double d_max_z_mss = 1.0;
  double wind_shadow_h_m = 0.14;
  double wind_shadow_min_scale = 0.35;

  // Yaw alignment
  double yaw_rate_max_rads = 0.90;
  double align_yaw_tol_deg = 8.5;

  // V-funnel adaptive descent
  double slot_half_width_m = 0.043;
  double wing_slope_tan = 0.90;
  double approach_slope_tan = 0.42;
  double funnel_top_h_m = 0.14;
  double h_align_threshold_m = 0.22;
  double h_final_funnel_m = 0.26;
  double vz_high_ms = 0.34;
  double vz_low_ms = 0.16;
  double sigma_yaw_deg = 12.0;
  double prewarm_land_target_h_m = 0.45;

  // Touchdown handoff to ArduPilot LAND
  double h_handoff_land_m = 0.085;
  double max_y_err_m = 0.022;
  double max_x_err_m = 0.050;
  double max_yaw_err_deg = 8.5;
  int min_lock_frames = 4;
  double lock_hold_s = 0.35;

  // 3-stage loss-of-target failsafe
  double lost_hold_s = 0.50;
  double lost_climb_end_s = 2.50;
  double lost_abort_land_s = 3.00;
  double recovery_climb_vz_ms = 0.25;
  double recovery_target_h_max_m = 1.50;
  int max_recovery_attempts = 2;
  bool allow_rc_override_pause = true;
  int rc_override_channel = 7;
  int rc_override_pwm_min = 1700;
};

MpcParams loadMpcParams(const std::string &yaml_path);

}  // namespace xb_mpc

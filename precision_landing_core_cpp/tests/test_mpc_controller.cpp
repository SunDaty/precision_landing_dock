#include <cassert>
#include <cmath>
#include <iostream>

#include "landing_fsm.hpp"
#include "mpc_config.hpp"
#include "mpc_solver.hpp"
#include "state_observer.hpp"
#include "xb_precland/transforms.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

bool approx(double a, double b, double tol) {
  return std::abs(a - b) <= tol;
}

void testCoordinateTransforms() {
  // 1. Zero attitude: FLU (0.10, 0.20, -1.50) -> FRD (0.10, -0.20, +1.50)
  xb_mpc::MpcParams p;
  xb_mpc::StateObserver obs(p);

  xb_precland::VehicleState veh;
  veh.connected = true;
  veh.armed = true;
  veh.last_attitude_ms = 1;
  veh.last_local_pos_ms = 1;
  veh.pos_n_m = 1.0;
  veh.pos_e_m = 2.0;
  veh.pos_d_m = -1.5;
  veh.yaw_rad = kPi * 0.5;  // facing East (Gazebo default)

  xb_precland::ArucoEstimate est;
  est.pnp_ok = true;
  est.reproj_px = 0.3;
  est.detected_ids = {0, 5, 6};
  // Drone sits +0.10m right of dock (dock is +0.10m left in FLU), directly at x=0, 1.50m above floor
  est.p_dock_floor_in_body_flu = cv::Vec3d(0.0, 0.10, -1.50);
  est.yaw_body_in_dock_rad = 0.0;  // aligned with dock +X

  assert(obs.updateVision(est, veh, 0.0, 4.5, true));
  const auto rel = obs.step(veh, Eigen::Vector3d::Zero(), 0.0, 0.03);
  assert(rel.valid);
  assert(approx(rel.dock_yaw_ned, kPi * 0.5, 1e-6));
  assert(approx(rel.h_above_floor_m, 1.50, 1e-6));
  assert(approx(rel.pos_d.y(), 0.10, 1e-6));   // drone is +0.10m right of dock in Dock-FRD
  assert(approx(rel.pos_d.x(), 0.00, 1e-6));
  // Dock floor is +0.10m to the North of drone when drone faces East and dock is left
  assert(approx(rel.dock_pos_ned.x(), 1.10, 1e-6));
  assert(approx(rel.dock_pos_ned.y(), 2.00, 1e-6));
  assert(approx(rel.dock_pos_ned.z(), 0.00, 1e-6));

  // 2. Arbitrary real-world compass heading (-35 deg) + non-zero roll/pitch + yaw offset
  const double dock_yaw = -35.0 * kPi / 180.0;
  const double yaw_body_in_dock = 12.0 * kPi / 180.0;  // drone rotated CCW from dock +X
  veh.yaw_rad = xb_precland::wrapRad(dock_yaw - yaw_body_in_dock);
  veh.roll_rad = 0.15;
  veh.pitch_rad = -0.10;
  const Eigen::Matrix3d R_nb = xb_mpc::StateObserver::bodyFrdToNed(veh.roll_rad, veh.pitch_rad, veh.yaw_rad);
  // True dock relative to drone in NED = [0.20, -0.15, +1.20]
  const Eigen::Vector3d true_tgt_ned(0.20, -0.15, 1.20);
  const Eigen::Vector3d true_tgt_frd = R_nb.transpose() * true_tgt_ned;
  est.p_dock_floor_in_body_flu = cv::Vec3d(true_tgt_frd.x(), -true_tgt_frd.y(), -true_tgt_frd.z());
  est.yaw_body_in_dock_rad = yaw_body_in_dock;

  obs.reset();
  assert(obs.updateVision(est, veh, 0.0, 4.5, true));
  const auto rel2 = obs.step(veh, Eigen::Vector3d::Zero(), 0.0, 0.03);
  assert(approx(rel2.dock_pos_ned.x(), veh.pos_n_m + true_tgt_ned.x(), 1e-6));
  assert(approx(rel2.dock_pos_ned.y(), veh.pos_e_m + true_tgt_ned.y(), 1e-6));
  assert(approx(rel2.dock_pos_ned.z(), veh.pos_d_m + true_tgt_ned.z(), 1e-6));
  assert(approx(xb_precland::wrapRad(rel2.dock_yaw_ned - dock_yaw), 0.0, 1e-6));
  assert(approx(xb_precland::wrapRad(rel2.yaw_err_ned_rad + yaw_body_in_dock), 0.0, 1e-6));
  std::cout << "[PASS] testCoordinateTransforms\n";
}

void testLesoDisturbanceObserver() {
  xb_mpc::MpcParams p;
  p.tau_vel_xy_s = 0.34;
  p.omega_o_xy = 4.0;
  p.wind_shadow_h_m = 0.14;
  p.wind_shadow_min_scale = 0.35;
  xb_mpc::StateObserver obs(p);

  xb_precland::VehicleState veh;
  veh.connected = true;
  veh.armed = true;
  veh.last_attitude_ms = 1;
  veh.last_local_pos_ms = 1;
  veh.pos_n_m = 0.0;
  veh.pos_e_m = 0.0;
  veh.pos_d_m = -1.2;
  veh.yaw_rad = 0.0;

  xb_precland::ArucoEstimate est;
  est.pnp_ok = true;
  est.reproj_px = 0.2;
  est.detected_ids = {1, 2, 3, 4};
  est.p_dock_floor_in_body_flu = cv::Vec3d(0.0, 0.0, -1.2);
  obs.updateVision(est, veh, 0.0, 4.5, true);

  // Simulate constant +2.0 m/s^2 wind gust along +Y_d with zero velocity command u_prev = 0
  const double d_true_y = 2.0;
  const double dt = 0.02;
  double py = 0.0, vy = 0.0;
  xb_mpc::RelativeState rel;
  for (int i = 0; i < 120; ++i) {
    const double ay = (-vy / p.tau_vel_xy_s) + d_true_y;
    vy += ay * dt;
    py += vy * dt;
    veh.pos_e_m = py;
    veh.vel_e_ms = vy;
    rel = obs.step(veh, Eigen::Vector3d::Zero(), i * dt, dt);
  }
  const double err_pct = std::abs(rel.d_hat_raw.y() - d_true_y) / d_true_y * 100.0;
  std::cout << "  LESO d_hat_y=" << rel.d_hat_raw.y() << " (true=" << d_true_y << ", err=" << err_pct << "%)\n";
  assert(err_pct < 10.0);

  // Check V-funnel wind-shadow bleed at h = 0.0
  veh.pos_d_m = 0.0;
  const auto rel_floor = obs.step(veh, Eigen::Vector3d::Zero(), 121 * dt, dt);
  assert(rel_floor.d_hat_eff.y() < rel_floor.d_hat_raw.y() * 0.45);
  std::cout << "[PASS] testLesoDisturbanceObserver\n";
}

void testMpcSolverConstraintsAndSpeed() {
  xb_mpc::MpcParams p;
  xb_mpc::DobMpcSolver solver(p);

  // Case 1: lateral offset + crosswind pushing further right (+Y_d)
  xb_mpc::MpcReference ref;
  ref.pos_d = Eigen::Vector3d(0.02, 0.25, -1.00);
  ref.vel_d = Eigen::Vector3d(0.0, 0.15, 0.0);
  ref.u_prev_d = Eigen::Vector3d::Zero();
  ref.d_hat_d = Eigen::Vector3d(0.0, 1.8, 0.0);  // wind pushing right (+Y_d)
  ref.target_pos_xy_d.setZero();
  ref.target_vz_down_ms = 0.28;

  const auto sol = solver.solve(ref);
  std::cout << "  MPC solve=" << sol.solve_time_ms << "ms it=" << sol.iterations
            << " res=" << sol.primal_res << " u_d=(" << sol.u_cmd_d.transpose() << ")\n";
  assert(sol.solve_time_ms < 2.0);
  assert(sol.u_cmd_d.y() <= -0.095);  // Must strongly command left (-Y_d), slew-capped at a_xy_max*dt = 0.10 m/s
  assert(sol.u_cmd_d.head<2>().norm() <= p.v_xy_max_high_ms + 1e-6);
  assert(sol.u_cmd_d.z() >= -p.v_z_climb_max_ms - 1e-6 && sol.u_cmd_d.z() <= p.v_z_down_max_ms + 1e-6);

  ref.u_prev_d = sol.u_cmd_d;
  const auto sol_step2 = solver.solve(ref);
  assert(sol_step2.u_cmd_d.y() < -0.15);

  // Case 2: Recursive feasibility when initialized OUTSIDE the tight low funnel cone
  ref.pos_d = Eigen::Vector3d(0.0, 0.18, -0.15);
  ref.vel_d.setZero();
  ref.d_hat_d.setZero();
  ref.tight_funnel = true;
  const auto sol2 = solver.solve(ref);
  assert(std::isfinite(sol2.u_cmd_d.x()) && std::isfinite(sol2.u_cmd_d.y()) && std::isfinite(sol2.u_cmd_d.z()));
  assert(sol2.u_cmd_d.y() < 0.0);
  std::cout << "[PASS] testMpcSolverConstraintsAndSpeed\n";
}

void testLandingFsmTransitions() {
  xb_mpc::MpcParams p;
  xb_mpc::DobMpcSolver solver(p);
  xb_mpc::LandingFsm fsm(p);

  xb_mpc::RelativeState rel;
  rel.valid = true;
  rel.vision_fresh = true;
  rel.time_since_vision_s = 0.0;
  rel.consec_valid_frames = 5;
  rel.dock_yaw_ned = kPi * 0.5;
  rel.pos_d = Eigen::Vector3d(0.0, 0.35, -1.30);
  rel.h_above_floor_m = 1.30;

  // WAIT_LOCK -> lock_hold_s -> ALIGN_HIGH (since |y|=0.35 > 0.18)
  auto d1 = fsm.step(rel, solver, kPi * 0.5, false, 0.0, 0.03);
  assert(d1.state == xb_mpc::FsmState::WAIT_LOCK);
  auto d2 = fsm.step(rel, solver, kPi * 0.5, false, 0.45, 0.03);
  assert(d2.state == xb_mpc::FsmState::ALIGN_HIGH);
  assert(d2.action == xb_mpc::CommandAction::VEL_ACCEL_NED);

  // Move centered -> MPC_DESCENT (first step slew-limited smoothly, ramps up over ticks)
  rel.pos_d = Eigen::Vector3d(0.01, 0.02, -0.80);
  rel.h_above_floor_m = 0.80;
  auto d3 = fsm.step(rel, solver, kPi * 0.5, false, 0.60, 0.03);
  assert(d3.state == xb_mpc::FsmState::MPC_DESCENT);
  assert(d3.vel_ned_ms.z() > 0.04);
  for (int i = 1; i <= 6; ++i) {
    d3 = fsm.step(rel, solver, kPi * 0.5, false, 0.60 + i * 0.03, 0.03);
  }
  assert(d3.vel_ned_ms.z() > 0.20);

  // Low altitude -> FINAL_FUNNEL + prewarm LANDING_TARGET
  rel.pos_d = Eigen::Vector3d(0.01, 0.01, -0.20);
  rel.h_above_floor_m = 0.20;
  auto d4 = fsm.step(rel, solver, kPi * 0.5, false, 0.70, 0.03);
  assert(d4.state == xb_mpc::FsmState::FINAL_FUNNEL);
  assert(d4.prewarm_landing_target);

  // Loss of target 1.0s -> RECOVERY_LOSS (climb)
  rel.vision_fresh = false;
  rel.time_since_vision_s = 1.0;
  auto d5 = fsm.step(rel, solver, kPi * 0.5, false, 1.70, 0.03);
  assert(d5.state == xb_mpc::FsmState::RECOVERY_LOSS);
  assert(d5.vel_ned_ms.z() < 0.0);  // climbing upward (-D)

  // Recover vision right at touchdown inside slot -> TOUCHDOWN_LAND
  rel.vision_fresh = true;
  rel.time_since_vision_s = 0.0;
  rel.pos_d = Eigen::Vector3d(0.01, 0.008, -0.06);
  rel.h_above_floor_m = 0.06;
  auto d6 = fsm.step(rel, solver, kPi * 0.5, false, 2.00, 0.03);
  assert(d6.state == xb_mpc::FsmState::TOUCHDOWN_LAND);
  assert(d6.action == xb_mpc::CommandAction::SWITCH_LAND);

  // Fresh FSM loss > 3.0s -> ABORT_LAND
  fsm.reset();
  rel.pos_d = Eigen::Vector3d(0.0, 0.02, -0.90);
  rel.h_above_floor_m = 0.90;
  fsm.step(rel, solver, kPi * 0.5, false, 0.0, 0.03);
  fsm.step(rel, solver, kPi * 0.5, false, 0.5, 0.03);
  rel.vision_fresh = false;
  rel.time_since_vision_s = 3.2;
  auto d7 = fsm.step(rel, solver, kPi * 0.5, false, 3.7, 0.03);
  assert(d7.state == xb_mpc::FsmState::ABORT_LAND);
  assert(d7.action == xb_mpc::CommandAction::SWITCH_LAND);

  std::cout << "[PASS] testLandingFsmTransitions\n";
}

}  // namespace

int main() {
  testCoordinateTransforms();
  testLesoDisturbanceObserver();
  testMpcSolverConstraintsAndSpeed();
  testLandingFsmTransitions();
  std::cout << "ALL MPC CONTROLLER UNIT TESTS PASSED!\n";
  return 0;
}

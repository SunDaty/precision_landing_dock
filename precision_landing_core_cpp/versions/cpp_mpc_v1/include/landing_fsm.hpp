#pragma once

#include <Eigen/Dense>
#include <string>

#include "mpc_config.hpp"
#include "mpc_solver.hpp"
#include "state_observer.hpp"

namespace xb_mpc {

enum class FsmState {
  WAIT_LOCK,
  ALIGN_HIGH,
  MPC_DESCENT,
  FINAL_FUNNEL,
  TOUCHDOWN_LAND,
  RECOVERY_LOSS,
  ABORT_LAND,
  RC_PAUSE
};

const char *fsmStateName(FsmState s);

enum class CommandAction {
  NONE,
  VEL_ACCEL_NED,
  SWITCH_LAND
};

struct ControlDecision {
  FsmState state = FsmState::WAIT_LOCK;
  CommandAction action = CommandAction::NONE;
  Eigen::Vector3d vel_ned_ms = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel_ned_mss = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_cmd_d = Eigen::Vector3d::Zero();
  double yaw_cmd_ned_rad = 0.0;
  bool prewarm_landing_target = false;
  MpcSolution mpc;
};

class LandingFsm {
 public:
  explicit LandingFsm(const MpcParams &params);

  void reset();
  void setParams(const MpcParams &params);
  FsmState state() const { return state_; }

  ControlDecision step(
      const RelativeState &rel,
      DobMpcSolver &solver,
      double drone_yaw_ned_rad,
      bool rc_paused,
      double now_s,
      double dt_s);

 private:
  double computeGatedDescentSpeed(const RelativeState &rel, const DobMpcSolver &solver) const;
  double computeSlewedYawCmd(double current_yaw_ned, double target_yaw_ned, double dt_s) const;

  MpcParams params_;
  FsmState state_ = FsmState::WAIT_LOCK;
  Eigen::Vector3d u_prev_d_ = Eigen::Vector3d::Zero();
  double lock_start_s_ = -1.0;
  double recovery_hold_z_d_ = -1.0;
  int recovery_attempts_ = 0;
  bool recovery_climb_counted_ = false;
  double yaw_cmd_ned_ = 0.0;
  bool yaw_cmd_init_ = false;
};

}  // namespace xb_mpc

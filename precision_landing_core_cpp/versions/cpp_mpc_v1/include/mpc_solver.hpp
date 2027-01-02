#pragma once

#include <Eigen/Dense>
#include <vector>

#include "mpc_config.hpp"

namespace xb_mpc {

struct MpcReference {
  // Initial state in Dock-FRD
  Eigen::Vector3d pos_d = Eigen::Vector3d::Zero();
  Eigen::Vector3d vel_d = Eigen::Vector3d::Zero();
  Eigen::Vector3d u_prev_d = Eigen::Vector3d::Zero();
  Eigen::Vector3d d_hat_d = Eigen::Vector3d::Zero();  // effective disturbance accel (m/s^2)

  // Target relative position/velocity trajectory (or constant target broadcast across horizon)
  Eigen::Vector3d target_pos_xy_d = Eigen::Vector2d::Zero().homogeneous();  // x, y used
  double target_vz_down_ms = 0.0;  // +Z_d downward velocity ref (m/s)
  bool hold_alt_mode = false;      // True during ALIGN_HIGH / RECOVERY_LOSS
  double hold_z_d_m = -1.0;        // Desired Z_d (-h) when hold_alt_mode == true
  bool tight_funnel = false;       // True in FINAL_FUNNEL (tighter Q_xy)
};

struct MpcSolution {
  Eigen::Vector3d u_cmd_d = Eigen::Vector3d::Zero();      // Optimal velocity cmd (Dock-FRD, m/s)
  Eigen::Vector3d a_ff_d = Eigen::Vector3d::Zero();       // Kinematic accel feedforward (Dock-FRD, m/s^2)
  std::vector<Eigen::Vector3d> pred_pos_d;                // Horizon positions k=0..N
  int iterations = 0;
  double primal_res = 0.0;
  double solve_time_ms = 0.0;
  bool converged = false;
};

// Pure Eigen3 Riccati-ADMM Linear DOB-MPC Solver (TinyMPC-style).
// Uses 3 augmented 3-state [p, v, u_prev] Riccati chains coupled by a 2D Euclidean
// disk projection on (u_x, u_y) and stage-wise V-funnel corridor bounds on (x_d, y_d).
class DobMpcSolver {
 public:
  explicit DobMpcSolver(const MpcParams &params);

  void configure(const MpcParams &params);

  // V-funnel lateral half-width (m) at height h >= 0
  double funnelLateralHalfWidth(double h_m) const;

  // Solve receding-horizon QP with warm-start (zero heap allocations in solve path)
  MpcSolution solve(const MpcReference &ref);

  void resetWarmStart();

 private:
  struct AxisModel {
    Eigen::Matrix3d A = Eigen::Matrix3d::Identity();
    Eigen::Vector3d B = Eigen::Vector3d::Zero();
    double tau_v = 0.3;
    double c_u = 0.0;
    double one_minus_e = 0.0;

    // Precomputed Riccati matrices (nominal & tight-funnel variants)
    std::vector<Eigen::Matrix3d> P;
    std::vector<Eigen::RowVector3d> K;
    std::vector<double> inv_S;
    Eigen::Vector3d q_stage = Eigen::Vector3d::Zero();
    Eigen::Vector3d q_term = Eigen::Vector3d::Zero();
    double r_du = 1.0;

    // Working buffers for ADMM
    std::vector<Eigen::Vector3d> x, z, y, x_ref, p_vec;
    std::vector<double> du, zeta, eta, p_min, p_max, v_min, v_max;
    double du_max = 0.16;
  };

  void buildAxis(
      AxisModel &ax,
      double tau_v,
      double q_p,
      double q_p_term,
      double q_v,
      double q_v_term,
      double r_u,
      double r_du,
      double a_max);

  void backwardPass(AxisModel &ax, const Eigen::Vector3d &w);
  void forwardPass(AxisModel &ax, const Eigen::Vector3d &x0, const Eigen::Vector3d &w);

  MpcParams params_;
  int N_ = 20;
  double dt_ = 0.05;
  AxisModel ax_xy_[2];
  AxisModel ax_xy_tight_[2];  // higher Q_xy for FINAL_FUNNEL
  AxisModel ax_z_;
  std::vector<double> v_xy_lim_;
};

}  // namespace xb_mpc

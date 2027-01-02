#include "mpc_solver.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace xb_mpc {

DobMpcSolver::DobMpcSolver(const MpcParams &params) {
  configure(params);
}

void DobMpcSolver::buildAxis(
    AxisModel &ax,
    double tau_v,
    double q_p,
    double q_p_term,
    double q_v,
    double q_v_term,
    double r_u,
    double r_du,
    double a_max) {
  const double tau = std::max(0.05, tau_v);
  const double alpha = 1.0 / tau;
  const double e = std::exp(-alpha * dt_);
  const double c_v = (1.0 - e) * tau;
  const double c_u = dt_ - c_v;

  ax.tau_v = tau;
  ax.c_u = c_u;
  ax.one_minus_e = 1.0 - e;
  ax.A << 1.0, c_v, c_u,
          0.0, e,   1.0 - e,
          0.0, 0.0, 1.0;
  ax.B << c_u, 1.0 - e, 1.0;

  ax.q_stage = Eigen::Vector3d(q_p, q_v, r_u);
  ax.q_term = Eigen::Vector3d(q_p_term, q_v_term, r_u);
  ax.r_du = std::max(1e-4, r_du);
  ax.du_max = std::max(0.02, a_max * dt_);

  const double rho_x = std::max(1e-3, params_.admm_rho_x);
  const double rho_u = std::max(1e-3, params_.admm_rho_u);

  Eigen::Matrix3d Q_aug = ax.q_stage.asDiagonal();
  Q_aug.diagonal().array() += rho_x;
  Eigen::Matrix3d QN_aug = ax.q_term.asDiagonal();
  QN_aug.diagonal().array() += rho_x;
  const double R_aug = ax.r_du + rho_u;

  ax.P.assign(N_ + 1, Eigen::Matrix3d::Zero());
  ax.K.assign(N_, Eigen::RowVector3d::Zero());
  ax.inv_S.assign(N_, 1.0);
  ax.P[N_] = QN_aug;

  for (int k = N_ - 1; k >= 0; --k) {
    const Eigen::Matrix3d &Pn = ax.P[k + 1];
    const double S = R_aug + (ax.B.transpose() * Pn * ax.B)(0, 0);
    ax.inv_S[k] = 1.0 / std::max(1e-9, S);
    ax.K[k] = ax.inv_S[k] * (ax.B.transpose() * Pn * ax.A);
    ax.P[k] = Q_aug + ax.A.transpose() * Pn * (ax.A - ax.B * ax.K[k]);
    ax.P[k] = 0.5 * (ax.P[k] + ax.P[k].transpose());
  }

  ax.x.assign(N_ + 1, Eigen::Vector3d::Zero());
  ax.z.assign(N_ + 1, Eigen::Vector3d::Zero());
  ax.y.assign(N_ + 1, Eigen::Vector3d::Zero());
  ax.x_ref.assign(N_ + 1, Eigen::Vector3d::Zero());
  ax.p_vec.assign(N_ + 1, Eigen::Vector3d::Zero());
  ax.du.assign(N_, 0.0);
  ax.zeta.assign(N_, 0.0);
  ax.eta.assign(N_, 0.0);
  ax.p_min.assign(N_ + 1, -10.0);
  ax.p_max.assign(N_ + 1, 10.0);
  ax.v_min.assign(N_ + 1, -5.0);
  ax.v_max.assign(N_ + 1, 5.0);
}

void DobMpcSolver::configure(const MpcParams &params) {
  params_ = params;
  N_ = std::clamp(params_.horizon_steps, 5, 60);
  dt_ = std::clamp(params_.dt_s, 0.01, 0.20);
  v_xy_lim_.assign(N_ + 1, params_.v_xy_max_high_ms);

  for (int i = 0; i < 2; ++i) {
    buildAxis(
        ax_xy_[i],
        params_.tau_vel_xy_s,
        params_.q_pos_xy,
        params_.q_pos_xy_terminal,
        params_.q_vel_xy,
        params_.q_vel_xy_terminal,
        params_.r_vel_cmd_xy,
        params_.r_du_xy,
        params_.a_xy_max_mss);
    const double s = std::max(1.0, params_.final_funnel_q_xy_scale);
    buildAxis(
        ax_xy_tight_[i],
        params_.tau_vel_xy_s,
        params_.q_pos_xy * s,
        params_.q_pos_xy_terminal * s,
        params_.q_vel_xy * std::sqrt(s),
        params_.q_vel_xy_terminal * std::sqrt(s),
        params_.r_vel_cmd_xy,
        params_.r_du_xy,
        params_.a_xy_max_mss);
  }

  buildAxis(
      ax_z_,
      params_.tau_vel_z_s,
      params_.q_pos_z,
      params_.q_pos_z_terminal,
      params_.q_vel_z,
      params_.q_vel_z_terminal,
      params_.r_vel_cmd_z,
      params_.r_du_z,
      params_.a_z_max_mss);
}

void DobMpcSolver::resetWarmStart() {
  auto clr = [](AxisModel &ax) {
    std::fill(ax.z.begin(), ax.z.end(), Eigen::Vector3d::Zero());
    std::fill(ax.y.begin(), ax.y.end(), Eigen::Vector3d::Zero());
    std::fill(ax.zeta.begin(), ax.zeta.end(), 0.0);
    std::fill(ax.eta.begin(), ax.eta.end(), 0.0);
  };
  for (int i = 0; i < 2; ++i) {
    clr(ax_xy_[i]);
    clr(ax_xy_tight_[i]);
  }
  clr(ax_z_);
}

double DobMpcSolver::funnelLateralHalfWidth(double h_m) const {
  const double h = std::max(0.0, h_m);
  if (h < params_.funnel_top_h_m) {
    return params_.slot_half_width_m + params_.wing_slope_tan * std::max(0.0, h - 0.03);
  }
  const double w_top = params_.slot_half_width_m + params_.wing_slope_tan * std::max(0.0, params_.funnel_top_h_m - 0.03);
  return w_top + params_.approach_slope_tan * (h - params_.funnel_top_h_m);
}

void DobMpcSolver::backwardPass(AxisModel &ax, const Eigen::Vector3d &w) {
  const double rho_x = std::max(1e-3, params_.admm_rho_x);
  const double rho_u = std::max(1e-3, params_.admm_rho_u);

  const Eigen::Vector3d cN = -ax.q_term.cwiseProduct(ax.x_ref[N_]) + rho_x * (ax.y[N_] - ax.z[N_]);
  ax.p_vec[N_] = cN;

  for (int k = N_ - 1; k >= 0; --k) {
    const Eigen::Vector3d ck = -ax.q_stage.cwiseProduct(ax.x_ref[k]) + rho_x * (ax.y[k] - ax.z[k]);
    const Eigen::Vector3d Pw_p = ax.P[k + 1] * w + ax.p_vec[k + 1];
    const double d_lin = rho_u * (ax.eta[k] - ax.zeta[k]) + ax.B.dot(Pw_p);
    ax.p_vec[k] = ck + ax.A.transpose() * Pw_p - ax.K[k].transpose() * d_lin;
  }
}

void DobMpcSolver::forwardPass(AxisModel &ax, const Eigen::Vector3d &x0, const Eigen::Vector3d &w) {
  const double rho_u = std::max(1e-3, params_.admm_rho_u);
  ax.x[0] = x0;
  for (int k = 0; k < N_; ++k) {
    const Eigen::Vector3d Pw_p = ax.P[k + 1] * w + ax.p_vec[k + 1];
    const double d_lin = rho_u * (ax.eta[k] - ax.zeta[k]) + ax.B.dot(Pw_p);
    ax.du[k] = -ax.K[k].dot(ax.x[k]) - ax.inv_S[k] * d_lin;
    ax.x[k + 1] = ax.A * ax.x[k] + ax.B * ax.du[k] + w;
  }
}

MpcSolution DobMpcSolver::solve(const MpcReference &ref) {
  const auto t_start = std::chrono::steady_clock::now();

  AxisModel *xy = ref.tight_funnel ? ax_xy_tight_ : ax_xy_;
  AxisModel &az = ax_z_;

  // Disturbance additive vector w = [c_u * tau * d, (1 - e) * tau * d, 0]
  Eigen::Vector3d w[3];
  for (int i = 0; i < 2; ++i) {
    const double td = xy[i].tau_v * ref.d_hat_d[i];
    w[i] = Eigen::Vector3d(xy[i].c_u * td, xy[i].one_minus_e * td, 0.0);
  }
  {
    const double td = az.tau_v * ref.d_hat_d[2];
    w[2] = Eigen::Vector3d(az.c_u * td, az.one_minus_e * td, 0.0);
  }

  // Initial augmented states [p, v, u_prev]
  const Eigen::Vector3d x0[3] = {
      Eigen::Vector3d(ref.pos_d.x(), ref.vel_d.x(), ref.u_prev_d.x()),
      Eigen::Vector3d(ref.pos_d.y(), ref.vel_d.y(), ref.u_prev_d.y()),
      Eigen::Vector3d(ref.pos_d.z(), ref.vel_d.z(), ref.u_prev_d.z()),
  };

  // Build references and recursively feasible V-funnel corridor bounds across horizon
  constexpr double kDecay = 0.82;
  const double cur_abs_x = std::abs(ref.pos_d.x() - ref.target_pos_xy_d.x());
  const double cur_abs_y = std::abs(ref.pos_d.y() - ref.target_pos_xy_d.y());
  double z_ref_k = ref.hold_alt_mode ? ref.hold_z_d_m : ref.pos_d.z();
  double decay_pow = 1.0;

  for (int k = 0; k <= N_; ++k) {
    if (!ref.hold_alt_mode && k > 0) {
      z_ref_k = std::min(0.0, z_ref_k + ref.target_vz_down_ms * dt_);
    }
    const double h_k = std::max(0.0, -z_ref_k);

    // Taper horizontal speed cap smoothly near the slot
    const double frac_h = std::clamp((h_k - 0.12) / 0.80, 0.0, 1.0);
    v_xy_lim_[k] = params_.v_xy_max_low_ms + frac_h * (params_.v_xy_max_high_ms - params_.v_xy_max_low_ms);

    const double y_cone = funnelLateralHalfWidth(h_k);
    const double x_cone = y_cone + 0.085;  // Slot is longer along +X than narrow 86 mm Y width
    const double y_lim = std::max(y_cone, (cur_abs_y + 0.025) * decay_pow);
    const double x_lim = std::max(x_cone, (cur_abs_x + 0.025) * decay_pow);
    decay_pow *= kDecay;

    const double u_eq_x = -xy[0].tau_v * ref.d_hat_d.x();
    const double u_eq_y = -xy[1].tau_v * ref.d_hat_d.y();
    const double vz_ref = ref.hold_alt_mode ? 0.0 : ref.target_vz_down_ms;
    const double u_eq_z = vz_ref - az.tau_v * ref.d_hat_d.z();

    xy[0].x_ref[k] = Eigen::Vector3d(ref.target_pos_xy_d.x(), 0.0, u_eq_x);
    xy[1].x_ref[k] = Eigen::Vector3d(ref.target_pos_xy_d.y(), 0.0, u_eq_y);
    az.x_ref[k] = Eigen::Vector3d(z_ref_k, vz_ref, u_eq_z);

    xy[0].p_min[k] = ref.target_pos_xy_d.x() - x_lim;
    xy[0].p_max[k] = ref.target_pos_xy_d.x() + x_lim;
    xy[1].p_min[k] = ref.target_pos_xy_d.y() - y_lim;
    xy[1].p_max[k] = ref.target_pos_xy_d.y() + y_lim;
    xy[0].v_min[k] = -v_xy_lim_[k] - 0.35;
    xy[0].v_max[k] = v_xy_lim_[k] + 0.35;
    xy[1].v_min[k] = -v_xy_lim_[k] - 0.35;
    xy[1].v_max[k] = v_xy_lim_[k] + 0.35;

    az.p_min[k] = -6.0;
    az.p_max[k] = 0.05;
    az.v_min[k] = -params_.v_z_climb_max_ms - 0.25;
    az.v_max[k] = params_.v_z_down_max_ms + 0.25;
  }

  // Shift warm-start slack variables by 1 step for faster convergence
  auto shiftWarm = [this](AxisModel &ax) {
    for (int k = 0; k < N_; ++k) {
      ax.z[k] = ax.z[k + 1];
      ax.y[k] = ax.y[k + 1];
    }
    ax.z[N_] = ax.z[N_ - 1];
    ax.y[N_] = Eigen::Vector3d::Zero();
    for (int k = 0; k < N_ - 1; ++k) {
      ax.zeta[k] = ax.zeta[k + 1];
      ax.eta[k] = ax.eta[k + 1];
    }
    ax.eta[N_ - 1] = 0.0;
  };
  shiftWarm(xy[0]);
  shiftWarm(xy[1]);
  shiftWarm(az);

  int iter = 0;
  double max_primal = 1e9;
  const int max_iters = std::max(5, params_.admm_max_iters);

  for (iter = 1; iter <= max_iters; ++iter) {
    // 1. Riccati unconstrained LQR subproblems
    backwardPass(xy[0], w[0]);
    forwardPass(xy[0], x0[0], w[0]);
    backwardPass(xy[1], w[1]);
    forwardPass(xy[1], x0[1], w[1]);
    backwardPass(az, w[2]);
    forwardPass(az, x0[2], w[2]);

    // 2. Projection onto V-funnel corridor + coupled 2D velocity disk + accel box
    max_primal = 0.0;
    // Stage k=0 state is fixed by x0
    xy[0].z[0] = x0[0];
    xy[1].z[0] = x0[1];
    az.z[0] = x0[2];

    for (int k = 1; k <= N_; ++k) {
      // Position & velocity box projections
      for (int i = 0; i < 2; ++i) {
        const Eigen::Vector3d tx = xy[i].x[k] + xy[i].y[k];
        xy[i].z[k][0] = std::clamp(tx[0], xy[i].p_min[k], xy[i].p_max[k]);
        xy[i].z[k][1] = std::clamp(tx[1], xy[i].v_min[k], xy[i].v_max[k]);
      }
      // Coupled 2D Euclidean disk projection for horizontal commanded velocity u_{k-1}
      const double ux_t = xy[0].x[k][2] + xy[0].y[k][2];
      const double uy_t = xy[1].x[k][2] + xy[1].y[k][2];
      const double u_norm = std::hypot(ux_t, uy_t);
      const double u_lim = v_xy_lim_[k - 1];
      if (u_norm > u_lim && u_norm > 1e-9) {
        const double sc = u_lim / u_norm;
        xy[0].z[k][2] = ux_t * sc;
        xy[1].z[k][2] = uy_t * sc;
      } else {
        xy[0].z[k][2] = ux_t;
        xy[1].z[k][2] = uy_t;
      }

      // Z axis box projections (u_z_min = -v_climb, u_z_max = +v_down)
      const Eigen::Vector3d tz = az.x[k] + az.y[k];
      az.z[k][0] = std::clamp(tz[0], az.p_min[k], az.p_max[k]);
      az.z[k][1] = std::clamp(tz[1], az.v_min[k], az.v_max[k]);
      az.z[k][2] = std::clamp(tz[2], -params_.v_z_climb_max_ms, params_.v_z_down_max_ms);
    }

    for (int k = 0; k < N_; ++k) {
      for (int i = 0; i < 2; ++i) {
        const double tu = xy[i].du[k] + xy[i].eta[k];
        xy[i].zeta[k] = std::clamp(tu, -xy[i].du_max, xy[i].du_max);
      }
      const double tuz = az.du[k] + az.eta[k];
      az.zeta[k] = std::clamp(tuz, -az.du_max, az.du_max);
    }

    // 3. Dual updates & primal residual check
    for (int k = 1; k <= N_; ++k) {
      for (int i = 0; i < 2; ++i) {
        const Eigen::Vector3d r = xy[i].x[k] - xy[i].z[k];
        xy[i].y[k] += r;
        max_primal = std::max(max_primal, r.cwiseAbs().maxCoeff());
      }
      const Eigen::Vector3d rz = az.x[k] - az.z[k];
      az.y[k] += rz;
      max_primal = std::max(max_primal, rz.cwiseAbs().maxCoeff());
    }
    for (int k = 0; k < N_; ++k) {
      for (int i = 0; i < 2; ++i) {
        const double ru = xy[i].du[k] - xy[i].zeta[k];
        xy[i].eta[k] += ru;
        max_primal = std::max(max_primal, std::abs(ru));
      }
      const double ruz = az.du[k] - az.zeta[k];
      az.eta[k] += ruz;
      max_primal = std::max(max_primal, std::abs(ruz));
    }

    if (iter >= 6 && max_primal <= params_.admm_tol) {
      break;
    }
  }

  MpcSolution sol;
  sol.iterations = iter;
  sol.primal_res = max_primal;
  sol.converged = (max_primal <= params_.admm_tol * 5.0);

  // Use projected slack u_0 and strictly enforce slew/disk/box limits
  sol.u_cmd_d = Eigen::Vector3d(xy[0].z[1][2], xy[1].z[1][2], az.z[1][2]);
  sol.u_cmd_d.x() = std::clamp(sol.u_cmd_d.x(), ref.u_prev_d.x() - xy[0].du_max, ref.u_prev_d.x() + xy[0].du_max);
  sol.u_cmd_d.y() = std::clamp(sol.u_cmd_d.y(), ref.u_prev_d.y() - xy[1].du_max, ref.u_prev_d.y() + xy[1].du_max);
  sol.u_cmd_d.z() = std::clamp(sol.u_cmd_d.z(), ref.u_prev_d.z() - az.du_max, ref.u_prev_d.z() + az.du_max);
  const double ux_lim = v_xy_lim_[0];
  const double hnorm = sol.u_cmd_d.head<2>().norm();
  if (hnorm > ux_lim && hnorm > 1e-9) {
    sol.u_cmd_d.head<2>() *= (ux_lim / hnorm);
  }
  sol.u_cmd_d.z() = std::clamp(sol.u_cmd_d.z(), -params_.v_z_climb_max_ms, params_.v_z_down_max_ms);

  // Feedforward acceleration from command slew (zero steady-state double-counting with ArduPilot I/P)
  const double du_x = sol.u_cmd_d.x() - ref.u_prev_d.x();
  const double du_y = sol.u_cmd_d.y() - ref.u_prev_d.y();
  const double du_z = sol.u_cmd_d.z() - ref.u_prev_d.z();
  sol.a_ff_d.x() = params_.ff_accel_gain_xy * std::clamp(du_x / dt_, -params_.a_xy_max_mss, params_.a_xy_max_mss);
  sol.a_ff_d.y() = params_.ff_accel_gain_xy * std::clamp(du_y / dt_, -params_.a_xy_max_mss, params_.a_xy_max_mss);
  sol.a_ff_d.z() = params_.ff_accel_gain_z * std::clamp(du_z / dt_, -params_.a_z_max_mss, params_.a_z_max_mss);

  sol.pred_pos_d.reserve(N_ + 1);
  for (int k = 0; k <= N_; ++k) {
    sol.pred_pos_d.emplace_back(xy[0].x[k][0], xy[1].x[k][0], az.x[k][0]);
  }

  const auto t_end = std::chrono::steady_clock::now();
  sol.solve_time_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
  return sol;
}

}  // namespace xb_mpc

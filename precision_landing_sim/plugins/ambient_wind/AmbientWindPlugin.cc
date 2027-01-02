// AmbientWindPlugin.cc
//
// Synchronous 1 kHz Gazebo Harmonic 8.15.0 model plugin simulating realistic
// atmospheric boundary-layer wind for quadrotor precision landing experiments:
//   1. Logarithmic wind shear (z0 = 0.03 m, z_ref = 2.0 m) + dock V-funnel
//      wind-shadow shelter (auto-discovered via ECM dock model name).
//   2. Slow wind direction meandering (OU, tau = 8 s) + deterministic
//      MIL-F-8785C 1-cosine wind gusts (with slight direction veer & vertical draft).
//   3. 3-axis altitude-dependent Dryden/OU continuous turbulence (fixed seed).
//   4. 2-component aerodynamic wrench on base_link:
//        - Quadratic body drag: F_body = 0.5 * rho * Cd * A_eff * |v_rel| * v_rel
//          plus tilt torque tau = r_cp x F_body.
//        - Rotor parasitic/flapping drag (Faessler, Franchi & Scaramuzza,
//          IEEE RA-L 2018, DOI:10.1109/LRA.2017.2776353), strictly zero when
//          rotors are stopped (|omega_i| <= omega_deadband).
//
// All unmeasured aerodynamic coefficients are marked PROVISIONAL.

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/float_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace xb_aero
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

std::string toLower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return s;
}

bool parseBoolStr(const std::string &raw, bool fallback)
{
  std::string v = toLower(raw);
  if (v == "1" || v == "true" || v == "on" || v == "yes")
    return true;
  if (v == "0" || v == "false" || v == "off" || v == "no")
    return false;
  return fallback;
}

double smoothstep01(double t)
{
  const double c = std::clamp(t, 0.0, 1.0);
  return c * c * (3.0 - 2.0 * c);
}

}  // namespace

class AmbientWindPlugin
    : public gz::sim::System,
      public gz::sim::ISystemConfigure,
      public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &/*_ecm*/,
                 gz::sim::EventManager &/*_eventMgr*/) override
  {
    this->modelEntity_ = _entity;
    this->model_ = gz::sim::Model(_entity);

    if (_sdf)
    {
      if (_sdf->HasElement("enabled"))
        this->enabled_ = _sdf->Get<bool>("enabled");
      if (_sdf->HasElement("base_link_name"))
        this->baseLinkName_ = _sdf->Get<std::string>("base_link_name");
      if (_sdf->HasElement("dock_model_name"))
        this->dockModelName_ = _sdf->Get<std::string>("dock_model_name");
      if (_sdf->HasElement("dock_pose"))
        this->fallbackDockPose_ = _sdf->Get<gz::math::Pose3d>("dock_pose");
      if (_sdf->HasElement("telemetry_topic"))
        this->telemetryTopic_ = _sdf->Get<std::string>("telemetry_topic");
      if (_sdf->HasElement("telemetry_rate_hz"))
        this->telemetryRateHz_ = std::max(1.0, _sdf->Get<double>("telemetry_rate_hz"));

      if (_sdf->HasElement("wind_speed_mps"))
        this->windSpeedMps_ = std::max(0.0, _sdf->Get<double>("wind_speed_mps"));
      if (_sdf->HasElement("wind_dir_deg"))
        this->windDirDeg_ = _sdf->Get<double>("wind_dir_deg");
      if (_sdf->HasElement("gust_mps"))
        this->gustMps_ = std::max(0.0, _sdf->Get<double>("gust_mps"));
      if (_sdf->HasElement("gust_period_s"))
        this->gustPeriodS_ = std::max(1.0, _sdf->Get<double>("gust_period_s"));
      if (_sdf->HasElement("gust_duration_s"))
        this->gustDurationS_ = std::max(0.4, _sdf->Get<double>("gust_duration_s"));
      if (_sdf->HasElement("gust_start_s"))
        this->gustStartS_ = std::max(0.0, _sdf->Get<double>("gust_start_s"));
      if (_sdf->HasElement("gust_jitter"))
        this->gustJitter_ = std::clamp(_sdf->Get<double>("gust_jitter"), 0.0, 0.75);
      if (_sdf->HasElement("turb_intensity"))
        this->turbIntensity_ = std::clamp(_sdf->Get<double>("turb_intensity"), 0.0, 1.0);
      if (_sdf->HasElement("seed"))
        this->seed_ = _sdf->Get<uint64_t>("seed");

      // PROVISIONAL aerodynamic overrides
      if (_sdf->HasElement("cd"))
        this->cd_ = std::max(0.0, _sdf->Get<double>("cd"));
      if (_sdf->HasElement("kd_rotor"))
        this->kdRotor_ = std::max(0.0, _sdf->Get<double>("kd_rotor"));
      if (_sdf->HasElement("r_cp_x"))
        this->rCpX_ = _sdf->Get<double>("r_cp_x");
      if (_sdf->HasElement("yaw_turb_gain"))
        this->kYawTurb_ = std::max(0.0, _sdf->Get<double>("yaw_turb_gain"));
    }

    // Runtime environment overrides (higher priority than SDF).
    if (const char *env = std::getenv("XB_WIND_ENABLED"))
      this->enabled_ = parseBoolStr(env, this->enabled_);
    if (const char *env = std::getenv("XB_WIND_SPEED_MPS"))
      this->windSpeedMps_ = std::max(0.0, std::strtod(env, nullptr));
    if (const char *env = std::getenv("XB_WIND_DIR_DEG"))
      this->windDirDeg_ = std::strtod(env, nullptr);
    if (const char *env = std::getenv("XB_WIND_GUST_MPS"))
      this->gustMps_ = std::max(0.0, std::strtod(env, nullptr));
    if (const char *env = std::getenv("XB_WIND_GUST_PERIOD_S"))
      this->gustPeriodS_ = std::max(1.0, std::strtod(env, nullptr));
    if (const char *env = std::getenv("XB_WIND_GUST_START_S"))
      this->gustStartS_ = std::max(0.0, std::strtod(env, nullptr));
    if (const char *env = std::getenv("XB_WIND_GUST_JITTER"))
      this->gustJitter_ = std::clamp(std::strtod(env, nullptr), 0.0, 0.75);
    if (const char *env = std::getenv("XB_WIND_TURB"))
      this->turbIntensity_ = std::clamp(std::strtod(env, nullptr), 0.0, 1.0);
    if (const char *env = std::getenv("XB_WIND_RCP_X"))
      this->rCpX_ = std::strtod(env, nullptr);
    if (const char *env = std::getenv("XB_WIND_YAW_TURB"))
      this->kYawTurb_ = std::max(0.0, std::strtod(env, nullptr));
    if (const char *env = std::getenv("XB_WIND_SEED"))
      this->seed_ = static_cast<uint64_t>(std::max<long long>(0, std::strtoll(env, nullptr, 10)));

    this->rCpBody_.Set(this->rCpX_, 0.0, 0.025);
    this->rng_.seed(this->seed_);
    this->gustRng_.seed(this->seed_ ^ 0x9E3779B97F4A7C15ULL);
    this->telemetryPeriodS_ = 1.0 / this->telemetryRateHz_;
    this->pub_ = this->node_.Advertise<gz::msgs::Float_V>(this->telemetryTopic_);

    gzmsg << "[AmbientWindPlugin] Configured on [" << this->modelEntity_
          << "] enabled=" << this->enabled_
          << " V=" << this->windSpeedMps_ << " m/s"
          << " dir=" << this->windDirDeg_ << " deg"
          << " gust=" << this->gustMps_ << " m/s (T=" << this->gustPeriodS_
          << " s, jitter=" << this->gustJitter_ << ")"
          << " turb=" << this->turbIntensity_
          << " r_cp_x=" << this->rCpX_ << " m"
          << " yaw_turb=" << this->kYawTurb_
          << " seed=" << this->seed_
          << " topic=" << this->telemetryTopic_ << "\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
      return;

    if (!this->entitiesResolved_)
      this->resolveEntities(_ecm);
    if (this->baseLinkEntity_ == gz::sim::kNullEntity)
      return;

    if (!this->dockResolved_ && !this->dockModelName_.empty())
      this->resolveDock(_ecm);

    const double simTimeS = std::chrono::duration<double>(_info.simTime).count();
    const double dt = std::clamp(std::chrono::duration<double>(_info.dt).count(), 1e-6, 0.05);

    // If disabled, do NOT apply any wrench; still publish zeroed telemetry at 50 Hz.
    if (!this->enabled_)
    {
      this->maybePublishTelemetry(simTimeS, gz::math::Vector3d::Zero,
          gz::math::Vector3d::Zero, gz::math::Vector3d::Zero, 0.0, 0.0);
      return;
    }

    const gz::math::Pose3d basePose = gz::sim::worldPose(this->baseLinkEntity_, _ecm);
    const gz::math::Quaterniond qBase = basePose.Rot();
    gz::sim::Link baseLink(this->baseLinkEntity_);
    const auto vLinkOpt = baseLink.WorldLinearVelocity(_ecm);
    const gz::math::Vector3d vLinkW = vLinkOpt ? *vLinkOpt : gz::math::Vector3d::Zero;

    // Resolve dock pose (auto-discovered ECM or configured fallback).
    const gz::math::Pose3d dockPose = (this->dockEntity_ != gz::sim::kNullEntity)
        ? gz::sim::worldPose(this->dockEntity_, _ecm)
        : this->fallbackDockPose_;
    const gz::math::Vector3d pBodyD = dockPose.Inverse().CoordPositionAdd(basePose.Pos());

    // ------------------------------------------------------------------
    // 1. Logarithmic atmospheric boundary-layer wind shear (z0=0.03, z_ref=2.0 m)
    // ------------------------------------------------------------------
    const double zSafe = std::max(basePose.Pos().Z(), 0.08);
    static const double kLogRef = std::log(2.0 / 0.03);
    const double sShear = std::clamp(std::log(zSafe / 0.03) / kLogRef, 0.25, 1.25);

    // ------------------------------------------------------------------
    // 2. Dock V-funnel wind-shadow shelter (attenuates down to 0.30 in slot)
    // ------------------------------------------------------------------
    double sShelter = 1.0;
    if (std::abs(pBodyD.X()) < 0.30 && std::abs(pBodyD.Y()) < 0.22 && pBodyD.Z() < 0.20)
    {
      const double wx = 1.0 - smoothstep01((std::abs(pBodyD.X()) - 0.18) / 0.12);
      const double wy = 1.0 - smoothstep01((std::abs(pBodyD.Y()) - 0.10) / 0.12);
      const double wz = 1.0 - smoothstep01((pBodyD.Z() - 0.06) / 0.14);
      sShelter = 1.0 - 0.70 * (wx * wy * wz);
    }

    // ------------------------------------------------------------------
    // 3. Slow direction meandering + MIL-F-8785C 1-cosine wind gusts
    // ------------------------------------------------------------------
    this->stepOu(this->etaDir_, dt, 8.0);
    double dirRad = this->windDirDeg_ * (kPi / 180.0) + (this->etaDir_ * 8.0 * kPi / 180.0);

    double gustFactor = 0.0;
    double gustMag = 0.0;
    double gustVz = 0.0;
    if (this->gustMps_ > 0.0 && this->gustPeriodS_ > 0.5)
    {
      if (this->gustJitter_ <= 1e-6)
      {
        if (simTimeS >= this->gustStartS_)
        {
          const double tRel = simTimeS - this->gustStartS_;
          const int64_t gustIdx = static_cast<int64_t>(tRel / this->gustPeriodS_);
          const double tMod = tRel - static_cast<double>(gustIdx) * this->gustPeriodS_;
          if (tMod >= 0.0 && tMod < this->gustDurationS_)
          {
            const double u = tMod / this->gustDurationS_;
            gustFactor = 0.5 * (1.0 - std::cos(2.0 * kPi * u));
            gustMag = this->gustMps_ * gustFactor;
            // Deterministic direction veer (±12 deg) and mild vertical draft per gust cycle.
            const double sgn = (gustIdx % 2 == 0) ? 1.0 : -1.0;
            dirRad += sgn * 0.2094395 * gustFactor * 0.6;  // ~±7.2 deg
            gustVz = sgn * 0.12 * gustMag;
          }
        }
      }
      else
      {
        if (!this->gustSchedInit_)
        {
          this->gustSchedInit_ = true;
          const double u0 = 0.5 * (1.0 + this->uni_(this->gustRng_));  // [0, 1]
          this->nextGustStartS_ = std::max(0.2, this->gustStartS_ + this->gustJitter_ * this->gustPeriodS_ * u0);
        }
        if (simTimeS >= this->nextGustStartS_)
        {
          this->activeGustStartS_ = this->nextGustStartS_;
          this->activeGustDurS_ = std::max(
              0.6, this->gustDurationS_ * (1.0 + 0.25 * this->gustJitter_ * this->uni_(this->gustRng_)));
          this->activeGustVeerRad_ = (18.0 * kPi / 180.0) * this->uni_(this->gustRng_);
          this->activeGustVzSign_ = this->uni_(this->gustRng_);
          const double gap = std::max(
              this->activeGustDurS_ + 0.4,
              this->gustPeriodS_ * (1.0 + this->gustJitter_ * this->uni_(this->gustRng_)));
          this->nextGustStartS_ = this->activeGustStartS_ + gap;
        }
        if (simTimeS >= this->activeGustStartS_ && simTimeS < (this->activeGustStartS_ + this->activeGustDurS_))
        {
          const double u = (simTimeS - this->activeGustStartS_) / this->activeGustDurS_;
          gustFactor = 0.5 * (1.0 - std::cos(2.0 * kPi * u));
          gustMag = this->gustMps_ * gustFactor;
          dirRad += this->activeGustVeerRad_ * gustFactor;
          gustVz = 0.15 * this->activeGustVzSign_ * gustMag;
        }
      }
    }

    const double vMeanEff = this->windSpeedMps_ * sShear * sShelter;
    const double vGustEff = gustMag * sShear * sShelter;
    const double vHoriz = vMeanEff + vGustEff;

    // ------------------------------------------------------------------
    // 4. Altitude-dependent 3-axis Dryden/OU continuous turbulence
    // ------------------------------------------------------------------
    const double lScaleH = std::clamp(2.5 * zSafe + 1.5, 1.0, 15.0);
    const double lScaleV = std::clamp(1.2 * zSafe + 0.8, 1.0, 10.0);
    const double vAdvect = std::max(this->windSpeedMps_ + gustMag * 0.5, 1.5);
    const double tauH = std::clamp(lScaleH / vAdvect, 0.18, 2.5);
    const double tauV = std::clamp(lScaleV / vAdvect, 0.18, 2.0);
    this->stepOu(this->etaTurb_[0], dt, tauH);
    this->stepOu(this->etaTurb_[1], dt, tauH);
    this->stepOu(this->etaTurb_[2], dt, tauV);

    const double vBaseRef = std::max(vHoriz, 0.0);
    const double sigmaXY = this->turbIntensity_ * vBaseRef;
    const double sigmaZ = 0.55 * sigmaXY;

    const gz::math::Vector3d vWindW(
        vHoriz * std::cos(dirRad) + sigmaXY * this->etaTurb_[0],
        vHoriz * std::sin(dirRad) + sigmaXY * this->etaTurb_[1],
        gustVz * sShelter + sigmaZ * this->etaTurb_[2]);

    // ------------------------------------------------------------------
    // 5. Aerodynamic body drag + rotor parasitic/flapping drag (Faessler 2018)
    // ------------------------------------------------------------------
    const gz::math::Vector3d vRelW = vWindW - vLinkW;
    const gz::math::Vector3d vRelB = qBase.RotateVectorReverse(vRelW);
    const double vRelNorm = vRelB.Length();

    // Quadratic body drag (PROVISIONAL: rho=1.225, Cd=1.15, Ax=0.042, Ay=0.048, Az=0.095 m^2)
    const double dynScale = 0.5 * this->airDensity_ * this->cd_ * vRelNorm;
    const gz::math::Vector3d fBodyB(
        dynScale * this->areaX_ * vRelB.X(),
        dynScale * this->areaY_ * vRelB.Y(),
        dynScale * this->areaZ_ * vRelB.Z());

    // Rotor drag proportional to sum(omega_i above deadband) — strictly 0 when disarmed.
    double omegaSum = 0.0;
    for (std::size_t i = 0; i < 4; ++i)
    {
      if (this->rotorJointEntities_[i] == gz::sim::kNullEntity)
        continue;
      gz::sim::Joint j(this->rotorJointEntities_[i]);
      const auto velOpt = j.Velocity(_ecm);
      if (velOpt && !velOpt->empty())
      {
        const double absW = std::abs((*velOpt)[0]);
        if (absW > this->omegaDeadband_)
          omegaSum += (absW - this->omegaDeadband_);
      }
    }
    const gz::math::Vector3d fRotorB(
        this->kdRotor_ * omegaSum * vRelB.X(),
        this->kdRotor_ * omegaSum * vRelB.Y(),
        0.0);

    // Rotational yaw turbulence (MIL-HDBK-1797 Dryden-inspired, PROVISIONAL).
    static constexpr double kRotorSpanM = 0.495;
    const double tauYaw = std::clamp(3.0 * kRotorSpanM / (kPi * vAdvect), 0.12, 1.2);
    this->stepOu(this->etaYawTurb_, dt, tauYaw);
    const double vRelHorizSq = vRelB.X() * vRelB.X() + vRelB.Y() * vRelB.Y();
    const double qDynHoriz = 0.5 * this->airDensity_ * vRelHorizSq;
    const double tauYawTurbB = this->kYawTurb_ * this->turbIntensity_
        * qDynHoriz * this->areaY_ * kRotorSpanM * this->etaYawTurb_;

    const gz::math::Vector3d fTotB = fBodyB + fRotorB;
    gz::math::Vector3d tauB = this->rCpBody_.Cross(fBodyB);
    tauB.Z() += tauYawTurbB;

    const gz::math::Vector3d fTotW = qBase.RotateVector(fTotB);
    const gz::math::Vector3d tauTotW = qBase.RotateVector(tauB);

    baseLink.AddWorldWrench(_ecm, fTotW, tauTotW);
    this->maybePublishTelemetry(simTimeS, vWindW, fTotW, tauTotW, gustFactor, fRotorB.Length());
  }

private:
  void stepOu(double &state, double dt, double tau)
  {
    const double a = std::exp(-dt / std::max(tau, 1e-3));
    const double s = std::sqrt(std::max(0.0, 1.0 - a * a));
    state = a * state + s * this->normal_(this->rng_);
  }

  void resolveEntities(gz::sim::EntityComponentManager &_ecm)
  {
    this->baseLinkEntity_ = this->model_.LinkByName(_ecm, this->baseLinkName_);
    if (this->baseLinkEntity_ != gz::sim::kNullEntity)
    {
      gz::sim::Link baseLink(this->baseLinkEntity_);
      baseLink.EnableVelocityChecks(_ecm, true);
    }
    for (std::size_t i = 0; i < 4; ++i)
    {
      const auto je = this->model_.JointByName(_ecm, this->rotorJointNames_[i]);
      this->rotorJointEntities_[i] = je;
      if (je != gz::sim::kNullEntity)
      {
        gz::sim::Joint j(je);
        j.EnableVelocityCheck(_ecm, true);
      }
    }
    if (this->baseLinkEntity_ != gz::sim::kNullEntity)
      this->entitiesResolved_ = true;
  }

  void resolveDock(gz::sim::EntityComponentManager &_ecm)
  {
    _ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
        [&](const gz::sim::Entity &_ent,
            const gz::sim::components::Model *,
            const gz::sim::components::Name *_name) -> bool
        {
          if (_name->Data() == this->dockModelName_)
          {
            this->dockEntity_ = _ent;
            this->dockResolved_ = true;
            return false;
          }
          return true;
        });
  }

  void maybePublishTelemetry(double simTimeS,
                             const gz::math::Vector3d &vWindW,
                             const gz::math::Vector3d &fTotW,
                             const gz::math::Vector3d &tauTotW,
                             double gustFactor,
                             double fRotorNorm)
  {
    if (simTimeS - this->lastTelemetrySimTimeS_ < this->telemetryPeriodS_ &&
        this->lastTelemetrySimTimeS_ >= 0.0)
      return;
    this->lastTelemetrySimTimeS_ = simTimeS;

    gz::msgs::Float_V msg;
    msg.add_data(simTimeS);                    // [0]  sim_time_s
    msg.add_data(this->enabled_ ? 1.0 : 0.0);  // [1]  enabled_flag
    msg.add_data(vWindW.X());                  // [2]  vw_x (m/s)
    msg.add_data(vWindW.Y());                  // [3]  vw_y (m/s)
    msg.add_data(vWindW.Z());                  // [4]  vw_z (m/s)
    msg.add_data(fTotW.X());                   // [5]  Fw_x (N)
    msg.add_data(fTotW.Y());                   // [6]  Fw_y (N)
    msg.add_data(fTotW.Z());                   // [7]  Fw_z (N)
    msg.add_data(tauTotW.X());                 // [8]  tau_x (N*m)
    msg.add_data(tauTotW.Y());                 // [9]  tau_y (N*m)
    msg.add_data(gustFactor);                  // [10] gust_factor [0..1]
    msg.add_data(fRotorNorm);                  // [11] F_rotor_drag_norm (N)
    msg.add_data(tauTotW.Z());                 // [12] tau_z (N*m)
    this->pub_.Publish(msg);
  }

  gz::sim::Entity modelEntity_{gz::sim::kNullEntity};
  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::sim::Entity baseLinkEntity_{gz::sim::kNullEntity};
  std::array<gz::sim::Entity, 4> rotorJointEntities_{
      gz::sim::kNullEntity, gz::sim::kNullEntity,
      gz::sim::kNullEntity, gz::sim::kNullEntity};
  std::array<std::string, 4> rotorJointNames_{
      "rotor_0_joint", "rotor_1_joint", "rotor_2_joint", "rotor_3_joint"};

  std::string baseLinkName_{"base_link"};
  std::string dockModelName_{"landing_dock_optimal"};
  gz::sim::Entity dockEntity_{gz::sim::kNullEntity};
  gz::math::Pose3d fallbackDockPose_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  bool entitiesResolved_{false};
  bool dockResolved_{false};

  // Wind settings
  bool enabled_{false};
  double windSpeedMps_{0.0};
  double windDirDeg_{90.0};
  double gustMps_{0.0};
  double gustPeriodS_{6.0};
  double gustDurationS_{2.2};
  double gustStartS_{1.5};
  double gustJitter_{0.35};
  double turbIntensity_{0.18};

  // Jittered gust scheduler state
  bool gustSchedInit_{false};
  double nextGustStartS_{0.0};
  double activeGustStartS_{-1e9};
  double activeGustDurS_{2.2};
  double activeGustVeerRad_{0.0};
  double activeGustVzSign_{0.0};

  // PROVISIONAL aerodynamic parameters for 1.800 kg xb_drone
  double airDensity_{1.225};
  double cd_{1.15};
  double areaX_{0.042};
  double areaY_{0.048};
  double areaZ_{0.095};
  double kdRotor_{1.8e-4};
  double omegaDeadband_{30.0};
  double rCpX_{-0.004};
  double kYawTurb_{0.035};
  gz::math::Vector3d rCpBody_{-0.004, 0.0, 0.025};

  uint64_t seed_{42};
  std::mt19937_64 rng_{42};
  std::mt19937_64 gustRng_{42};
  std::normal_distribution<double> normal_{0.0, 1.0};
  std::uniform_real_distribution<double> uni_{-1.0, 1.0};
  double etaDir_{0.0};
  std::array<double, 3> etaTurb_{0.0, 0.0, 0.0};
  double etaYawTurb_{0.0};

  // Telemetry publisher
  std::string telemetryTopic_{"/xb_drone/wind/state"};
  double telemetryRateHz_{50.0};
  double telemetryPeriodS_{0.02};
  double lastTelemetrySimTimeS_{-1.0};
  gz::transport::Node node_;
  gz::transport::Node::Publisher pub_;
};

}  // namespace xb_aero

GZ_ADD_PLUGIN(
    xb_aero::AmbientWindPlugin,
    gz::sim::System,
    xb_aero::AmbientWindPlugin::ISystemConfigure,
    xb_aero::AmbientWindPlugin::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
    xb_aero::AmbientWindPlugin,
    "xb_aero::AmbientWindPlugin")

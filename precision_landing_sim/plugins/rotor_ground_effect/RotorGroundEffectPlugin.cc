// RotorGroundEffectPlugin.cc
//
// Synchronous 1 kHz Gazebo Harmonic 8.15.0 model plugin modeling:
//   1. Per-rotor vertical In-Ground Effect (IGE) lift boost with quadrotor
//      neighbor-image & fuselage fountain factor (Cheeseman & Bennett 1955;
//      Sanchez-Cuevas, Heredia & Ollero 2017, DOI:10.1155/2017/1823056;
//      Conyers, Rutherford & Valavanis 2018, DOI:10.1109/ICRA.2018.8461035),
//      smoothly clamped near the surface to prevent numerical blow-up.
//   2. Asymmetric downwash recirculation inside the 42 deg V-funnel landing dock
//      (inspired by Powers et al. 2013, DOI:10.1007/978-3-319-00065-7_21).
//   3. Deterministic fixed-seed 6-DOF band-limited Ornstein-Uhlenbeck (OU)
//      turbulence whose amplitude grows near the ground / inside the dock slot.
//
// Hard guarantee: All three components scale strictly with live rotor angular
// speed (omega_i^2 above deadband). When disarmed / motors stopped, zero wrench
// is applied.
//
// All unmeasured aerodynamic coefficients are marked PROVISIONAL.

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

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

double softplusFloor(double x, double floorVal, double beta)
{
  // Smooth C^inf approximation of max(x, floorVal)
  const double z = (x - floorVal) / beta;
  if (z > 30.0)
    return x;
  if (z < -30.0)
    return floorVal;
  return floorVal + beta * std::log1p(std::exp(z));
}

double smoothstepFade(double x, double xStart, double xEnd)
{
  // Returns 1 for x <= xStart, 0 for x >= xEnd, cubic smooth in between.
  if (x <= xStart)
    return 1.0;
  if (x >= xEnd)
    return 0.0;
  const double t = (x - xStart) / (xEnd - xStart);
  return 1.0 - t * t * (3.0 - 2.0 * t);
}

// Analytical upper-surface elevation (m, dock_base FLU) matching
// models/landing_dock_optimal/model.sdf.
double dockSurfaceZ(double xd, double yd)
{
  const double ax = std::abs(xd);
  const double ay = std::abs(yd);
  if (ax > 0.265 || ay > 0.340)
    return 0.0;

  // Inner slot floor (86 mm wide, 420 mm long, 7 mm relief pocket x >= 0.082 m)
  if (ax <= 0.210 && ay <= 0.043)
    return (xd >= 0.082) ? 0.005 : 0.012;

  // 42 deg V-funnel wings
  static const double kTan42 = std::tan(42.0 * kPi / 180.0);
  if (ax <= 0.210 && ay <= 0.182)
    return std::clamp(0.012 + (ay - 0.043) * kTan42, 0.012, 0.135);

  // 4 lowered corner ArUco decks (150x150 mm flush at Z = 0.08036 m)
  if (ax >= 0.060 && ax <= 0.210 && ay > 0.182 && ay <= 0.332)
    return 0.08036;

  // Front/rear end flares (45 mm @ 25 deg)
  static const double kTan25 = std::tan(25.0 * kPi / 180.0);
  if (ax > 0.210 && ax <= 0.256 && ay <= 0.083)
    return 0.012 + (ax - 0.210) * kTan25;

  return 0.0;
}

}  // namespace

class RotorGroundEffectPlugin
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

    // Read SDF configuration (all aerodynamic coefficients are PROVISIONAL).
    if (_sdf)
    {
      if (_sdf->HasElement("enabled"))
        this->enabled_ = _sdf->Get<bool>("enabled");
      if (_sdf->HasElement("preset"))
        this->preset_ = toLower(_sdf->Get<std::string>("preset"));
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

      if (_sdf->HasElement("enable_ige"))
        this->enableIge_ = _sdf->Get<bool>("enable_ige");
      if (_sdf->HasElement("enable_recirc"))
        this->enableRecirc_ = _sdf->Get<bool>("enable_recirc");
      if (_sdf->HasElement("enable_turb"))
        this->enableTurb_ = _sdf->Get<bool>("enable_turb");

      if (_sdf->HasElement("rotor_radius_m"))
        this->rotorRadius_ = _sdf->Get<double>("rotor_radius_m");
      if (_sdf->HasElement("thrust_coeff_kt"))
        this->thrustCoeffKt_ = _sdf->Get<double>("thrust_coeff_kt");
      if (_sdf->HasElement("omega_deadband_rad_s"))
        this->omegaDeadband_ = _sdf->Get<double>("omega_deadband_rad_s");
      if (_sdf->HasElement("mg_ref_n"))
        this->mgRef_ = _sdf->Get<double>("mg_ref_n");

      if (_sdf->HasElement("k_ige"))
        this->kIge_ = _sdf->Get<double>("k_ige");
      if (_sdf->HasElement("k_body_fountain"))
        this->kBodyFountain_ = _sdf->Get<double>("k_body_fountain");
      if (_sdf->HasElement("delta_f_max"))
        this->deltaFMax_ = _sdf->Get<double>("delta_f_max");
      if (_sdf->HasElement("h_min_m"))
        this->hMin_ = _sdf->Get<double>("h_min_m");
      if (_sdf->HasElement("h_fade_start_m"))
        this->hFadeStart_ = _sdf->Get<double>("h_fade_start_m");
      if (_sdf->HasElement("h_fade_end_m"))
        this->hFadeEnd_ = _sdf->Get<double>("h_fade_end_m");

      if (_sdf->HasElement("k_recirc"))
        this->kRecirc_ = _sdf->Get<double>("k_recirc");
      if (_sdf->HasElement("recirc_fx_n"))
        this->recircFxN_ = _sdf->Get<double>("recirc_fx_n");
      if (_sdf->HasElement("recirc_fy_n"))
        this->recircFyN_ = _sdf->Get<double>("recirc_fy_n");
      if (_sdf->HasElement("recirc_tx_nm"))
        this->recircTxNm_ = _sdf->Get<double>("recirc_tx_nm");
      if (_sdf->HasElement("recirc_ty_nm"))
        this->recircTyNm_ = _sdf->Get<double>("recirc_ty_nm");
      if (_sdf->HasElement("recirc_tz_nm"))
        this->recircTzNm_ = _sdf->Get<double>("recirc_tz_nm");

      if (_sdf->HasElement("k_turb"))
        this->kTurb_ = _sdf->Get<double>("k_turb");
      if (_sdf->HasElement("turb_tau_s"))
        this->turbTauS_ = std::max(0.02, _sdf->Get<double>("turb_tau_s"));
      if (_sdf->HasElement("turb_sigma_fxy_n"))
        this->turbSigmaFxy_ = _sdf->Get<double>("turb_sigma_fxy_n");
      if (_sdf->HasElement("turb_sigma_fz_n"))
        this->turbSigmaFz_ = _sdf->Get<double>("turb_sigma_fz_n");
      if (_sdf->HasElement("turb_sigma_txy_nm"))
        this->turbSigmaTxy_ = _sdf->Get<double>("turb_sigma_txy_nm");
      if (_sdf->HasElement("turb_sigma_tz_nm"))
        this->turbSigmaTz_ = _sdf->Get<double>("turb_sigma_tz_nm");
      if (_sdf->HasElement("seed"))
        this->seed_ = _sdf->Get<uint64_t>("seed");
    }

    // Apply preset from SDF first, then let XB_GROUND_EFFECT override.
    this->applyPreset(this->preset_, /*fromEnv=*/false);

    if (const char *envPreset = std::getenv("XB_GROUND_EFFECT"))
    {
      const std::string p = toLower(envPreset);
      if (!p.empty() && p != "default")
        this->applyPreset(p, /*fromEnv=*/true);
    }

    // Per-component environment variable overrides for ablation tests.
    if (const char *envIge = std::getenv("XB_GE_IGE"))
      this->enableIge_ = parseBoolStr(envIge, this->enableIge_);
    if (const char *envRec = std::getenv("XB_GE_RECIRC"))
      this->enableRecirc_ = parseBoolStr(envRec, this->enableRecirc_);
    if (const char *envTurb = std::getenv("XB_GE_TURB"))
      this->enableTurb_ = parseBoolStr(envTurb, this->enableTurb_);
    if (const char *envSeed = std::getenv("XB_GE_SEED"))
    {
      char *endPtr = nullptr;
      const unsigned long long parsed = std::strtoull(envSeed, &endPtr, 10);
      if (endPtr != envSeed)
        this->seed_ = static_cast<uint64_t>(parsed);
    }

    this->rng_.seed(this->seed_);
    this->telemetryPeriodS_ = 1.0 / this->telemetryRateHz_;
    this->pub_ = this->node_.Advertise<gz::msgs::Float_V>(this->telemetryTopic_);

    gzmsg << "[RotorGroundEffectPlugin] preset=" << this->preset_
          << " enabled=" << (this->enabled_ ? 1 : 0)
          << " ige=" << (this->enableIge_ ? this->kIge_ : 0.0)
          << " (max=" << this->deltaFMax_ << ")"
          << " recirc=" << (this->enableRecirc_ ? this->kRecirc_ : 0.0)
          << " turb=" << (this->enableTurb_ ? this->kTurb_ : 0.0)
          << " seed=" << this->seed_
          << " topic=" << this->telemetryTopic_
          << " [PROVISIONAL aero params]" << std::endl;
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->entitiesResolved_)
      this->resolveEntities(_ecm);

    if (this->baseLinkEntity_ == gz::sim::kNullEntity)
      return;

    if (_info.paused)
      return;

    const double dt = std::chrono::duration<double>(_info.dt).count();
    if (dt <= 0.0 || dt > 0.1)
      return;

    const double simTimeS = std::chrono::duration<double>(_info.simTime).count();

    if (!this->dockResolved_)
      this->resolveDockEntity(_ecm);

    const auto basePose = gz::sim::worldPose(this->baseLinkEntity_, _ecm);
    const gz::math::Pose3d dockPose =
        (this->dockEntity_ != gz::sim::kNullEntity)
            ? gz::sim::worldPose(this->dockEntity_, _ecm)
            : this->fallbackDockPose_;
    const gz::math::Pose3d dockInv = dockPose.Inverse();

    // Read live rotor angular velocities and compute baseline static thrust.
    std::array<double, 4> tOge{};
    double tOgeTot = 0.0;
    double maxAbsOmega = 0.0;
    for (std::size_t i = 0; i < 4; ++i)
    {
      if (this->rotorJointEntities_[i] == gz::sim::kNullEntity)
        continue;
      gz::sim::Joint joint(this->rotorJointEntities_[i]);
      const auto velOpt = joint.Velocity(_ecm);
      if (!velOpt || velOpt->empty())
        continue;
      const double omega = std::abs((*velOpt)[0]);
      if (omega > maxAbsOmega)
        maxAbsOmega = omega;
      if (omega > this->omegaDeadband_)
      {
        const double ti = this->thrustCoeffKt_ *
            (omega * omega - this->omegaDeadband_ * this->omegaDeadband_);
        tOge[i] = ti;
        tOgeTot += ti;
      }
    }

    // Advance OU turbulence state deterministically every active step so fixed
    // seed remains synchronized even across transient idle/thrust periods.
    double alpha = std::exp(-dt / this->turbTauS_);
    double sigmaStep = std::sqrt(std::max(0.0, 1.0 - alpha * alpha));
    if (this->enabled_ && this->enableTurb_ && tOgeTot > 0.0)
    {
      for (std::size_t k = 0; k < 6; ++k)
        this->eta_[k] = alpha * this->eta_[k] + sigmaStep * this->normal_(this->rng_);
    }
    else
    {
      // Decay cleanly toward zero while stopped/disabled
      for (std::size_t k = 0; k < 6; ++k)
        this->eta_[k] *= alpha;
    }

    // Hard zero-when-disarmed / disabled gate.
    if (!this->enabled_ || tOgeTot <= 0.0)
    {
      this->maybePublishTelemetry(simTimeS, 0.0, 0.0, 0.0, 0.0,
          gz::math::Vector3d::Zero, gz::math::Vector3d::Zero,
          gz::math::Vector3d::Zero, gz::math::Vector3d::Zero,
          gz::math::Vector3d::Zero, maxAbsOmega);
      return;
    }

    const double sT = std::clamp(tOgeTot / this->mgRef_, 0.0, 2.5);
    const gz::math::Quaterniond qBase = basePose.Rot();
    const gz::math::Quaterniond qDock = dockPose.Rot();

    // ------------------------------------------------------------------
    // Component 1: Per-rotor vertical IGE boost (Sanchez-Cuevas 2017 Eq. 8)
    // ------------------------------------------------------------------
    gz::math::Vector3d fIgeBody = gz::math::Vector3d::Zero;
    gz::math::Vector3d tauIgeBody = gz::math::Vector3d::Zero;
    double sumHRot = 0.0;
    double sumDeltaF = 0.0;
    int activeRotors = 0;

    static constexpr double kAdjDist = 0.350;      // m (adjacent rotor spacing)
    static constexpr double kDiagDist = 0.4949747; // m (diagonal rotor spacing)
    static constexpr double kBodyDist = 0.2474874; // m (rotor to body center)
    const double r2 = this->rotorRadius_ * this->rotorRadius_;
    const double sampleOff = 0.60 * this->rotorRadius_;
    const std::array<gz::math::Vector3d, 5> diskOffsets = {
        gz::math::Vector3d(0.0, 0.0, 0.0),
        gz::math::Vector3d(sampleOff, 0.0, 0.0),
        gz::math::Vector3d(-sampleOff, 0.0, 0.0),
        gz::math::Vector3d(0.0, sampleOff, 0.0),
        gz::math::Vector3d(0.0, -sampleOff, 0.0),
    };

    for (std::size_t i = 0; i < 4; ++i)
    {
      const gz::math::Vector3d pRotW =
          basePose.Pos() + qBase.RotateVector(this->rotorPosBody_[i]);

      // 5-point rotor disk average of underlying ground/dock surface height.
      double zSurfSum = 0.0;
      for (const auto &offW : diskOffsets)
      {
        const gz::math::Vector3d pSampleW = pRotW + offW;
        const gz::math::Vector3d pSampleD = dockInv.CoordPositionAdd(pSampleW);
        zSurfSum += dockPose.Pos().Z() + dockSurfaceZ(pSampleD.X(), pSampleD.Y());
      }
      const double zSurfAvg = zSurfSum * 0.2;
      const double hRaw = pRotW.Z() - zSurfAvg;
      sumHRot += hRaw;

      if (this->enableIge_ && tOge[i] > 0.0)
      {
        const double hEff = softplusFloor(hRaw, this->hMin_, 0.020);
        const double wFade = smoothstepFade(hRaw, this->hFadeStart_, this->hFadeEnd_);
        if (wFade > 0.0)
        {
          const double h2 = hEff * hEff;
          const double rhoSelf = (this->rotorRadius_ / (4.0 * hEff)) *
              (this->rotorRadius_ / (4.0 * hEff));
          const double rhoAdj = 2.0 * r2 * hEff /
              std::pow(kAdjDist * kAdjDist + 4.0 * h2, 1.5);
          const double rhoDiag = r2 * hEff /
              std::pow(kDiagDist * kDiagDist + 4.0 * h2, 1.5);
          const double rhoBody = this->kBodyFountain_ * r2 * hEff /
              std::pow(kBodyDist * kBodyDist + 4.0 * h2, 1.5);
          const double rho = std::clamp(rhoSelf + rhoAdj + rhoDiag + rhoBody, 0.0, 0.72);
          const double rawBoost = this->kIge_ * wFade * (rho / (1.0 - rho));
          const double deltaF = this->deltaFMax_ * std::tanh(rawBoost / this->deltaFMax_);

          const gz::math::Vector3d fRotorB(0.0, 0.0, deltaF * tOge[i]);
          fIgeBody += fRotorB;
          tauIgeBody += (this->rotorPosBody_[i] - this->comBody_).Cross(fRotorB);
          sumDeltaF += deltaF;
          ++activeRotors;
        }
      }
    }

    const double meanHRot = sumHRot * 0.25;
    const double meanDeltaF = (activeRotors > 0) ? (sumDeltaF / activeRotors) : 0.0;
    const gz::math::Vector3d fIgeW = qBase.RotateVector(fIgeBody);
    const gz::math::Vector3d tauIgeW = qBase.RotateVector(tauIgeBody);

    // ------------------------------------------------------------------
    // Component 2: Asymmetric 42 deg V-funnel downwash recirculation
    // ------------------------------------------------------------------
    const gz::math::Vector3d pBodyD = dockInv.CoordPositionAdd(basePose.Pos());
    const double xd = pBodyD.X();
    const double yd = pBodyD.Y();
    const double hBody = pBodyD.Z() - 0.012;

    double wDock = 0.0;
    if (hBody <= 0.90 && std::abs(xd) <= 0.60 && std::abs(yd) <= 0.55)
    {
      const double fx = xd / 0.32;
      const double fy = yd / 0.30;
      wDock = std::exp(-(fx * fx * fx * fx)) *
          std::exp(-(fy * fy * fy * fy)) *
          std::exp(-std::max(0.0, hBody) / 0.22);
    }

    gz::math::Vector3d fRecDock = gz::math::Vector3d::Zero;
    gz::math::Vector3d tauRecDock = gz::math::Vector3d::Zero;
    if (this->enableRecirc_ && wDock > 1e-4)
    {
      const double aRec = this->kRecirc_ * sT * wDock;
      const double xiX = std::tanh(xd / 0.140);
      const double xiY = std::tanh(yd / 0.060);
      fRecDock.Set(
          aRec * this->recircFxN_ * xiX,
          aRec * this->recircFyN_ * xiY,
          0.0);
      tauRecDock.Set(
          aRec * this->recircTxNm_ * xiY,
          aRec * this->recircTyNm_ * xiX,
          aRec * this->recircTzNm_ * xiY);
    }
    const gz::math::Vector3d fRecW = qDock.RotateVector(fRecDock);
    const gz::math::Vector3d tauRecW = qDock.RotateVector(tauRecDock);

    // ------------------------------------------------------------------
    // Component 3: Deterministic OU turbulence (scales near ground/dock)
    // ------------------------------------------------------------------
    gz::math::Vector3d fTurbW = gz::math::Vector3d::Zero;
    gz::math::Vector3d tauTurbW = gz::math::Vector3d::Zero;
    if (this->enableTurb_)
    {
      const double hGround = std::max(0.0, basePose.Pos().Z());
      const double wProx = 0.10 + 0.90 * std::exp(-hGround / 0.30) + 0.60 * wDock;
      const double amp = this->kTurb_ * sT * wProx;
      fTurbW.Set(
          amp * this->turbSigmaFxy_ * this->eta_[0],
          amp * this->turbSigmaFxy_ * this->eta_[1],
          amp * this->turbSigmaFz_ * this->eta_[2]);
      const gz::math::Vector3d tauTurbB(
          amp * this->turbSigmaTxy_ * this->eta_[3],
          amp * this->turbSigmaTxy_ * this->eta_[4],
          amp * this->turbSigmaTz_ * this->eta_[5]);
      tauTurbW = qBase.RotateVector(tauTurbB);
    }

    // Apply total wrench additively to base_link in world frame (1 kHz).
    const gz::math::Vector3d fTotW = fIgeW + fRecW + fTurbW;
    const gz::math::Vector3d tauTotW = tauIgeW + tauRecW + tauTurbW;
    gz::sim::Link baseLink(this->baseLinkEntity_);
    baseLink.AddWorldWrench(_ecm, fTotW, tauTotW);

    this->maybePublishTelemetry(simTimeS, tOgeTot, meanHRot, meanDeltaF,
        fIgeW.Z(), fRecDock, tauRecDock, fTurbW, fTotW,
        tauTotW, maxAbsOmega);
  }

private:
  void applyPreset(const std::string &presetRaw, bool fromEnv)
  {
    const std::string p = toLower(presetRaw);
    if (p == "off" || p == "0" || p == "false" || p == "none")
    {
      this->preset_ = "off";
      this->enabled_ = false;
    }
    else if (p == "nominal" || p == "on" || p == "1" || p == "true")
    {
      this->preset_ = "nominal";
      this->enabled_ = true;
      this->kIge_ = 1.0;
      this->deltaFMax_ = 0.35;
      this->kRecirc_ = 1.0;
      this->kTurb_ = 1.0;
    }
    else if (p == "strong" || p == "high" || p == "stress")
    {
      this->preset_ = "strong";
      this->enabled_ = true;
      this->kIge_ = 1.6;
      this->deltaFMax_ = 0.55;
      this->kRecirc_ = 2.0;
      this->kTurb_ = 2.0;
    }
    else if (fromEnv)
    {
      gzwarn << "[RotorGroundEffectPlugin] Unknown XB_GROUND_EFFECT='"
             << presetRaw << "', keeping preset='" << this->preset_ << "'."
             << std::endl;
    }
  }

  void resolveEntities(gz::sim::EntityComponentManager &_ecm)
  {
    this->baseLinkEntity_ = this->model_.LinkByName(_ecm, this->baseLinkName_);
    if (this->baseLinkEntity_ == gz::sim::kNullEntity)
      return;

    // Ensure WorldPose component is maintained on base_link.
    gz::sim::Link(this->baseLinkEntity_).EnableVelocityChecks(_ecm, false);

    bool allJointsFound = true;
    for (std::size_t i = 0; i < 4; ++i)
    {
      const auto jEnt = this->model_.JointByName(_ecm, this->rotorJointNames_[i]);
      this->rotorJointEntities_[i] = jEnt;
      if (jEnt == gz::sim::kNullEntity)
      {
        allJointsFound = false;
      }
      else
      {
        gz::sim::Joint(jEnt).EnableVelocityCheck(_ecm, true);
      }
    }
    if (allJointsFound)
      this->entitiesResolved_ = true;
  }

  void resolveDockEntity(const gz::sim::EntityComponentManager &_ecm)
  {
    gz::sim::Entity exact = gz::sim::kNullEntity;
    gz::sim::Entity prefixMatch = gz::sim::kNullEntity;

    _ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
        [&](const gz::sim::Entity &_entity,
            const gz::sim::components::Model *,
            const gz::sim::components::Name *_name) -> bool
        {
          if (_name->Data() == this->dockModelName_)
          {
            exact = _entity;
            return false;
          }
          if (prefixMatch == gz::sim::kNullEntity &&
              _name->Data().rfind("landing_dock", 0) == 0)
          {
            prefixMatch = _entity;
          }
          return true;
        });

    if (exact != gz::sim::kNullEntity)
    {
      this->dockEntity_ = exact;
      this->dockResolved_ = true;
    }
    else if (prefixMatch != gz::sim::kNullEntity)
    {
      this->dockEntity_ = prefixMatch;
      this->dockResolved_ = true;
    }
  }

  void maybePublishTelemetry(double simTimeS,
                             double tOgeTot,
                             double meanHRot,
                             double meanDeltaF,
                             double fIgeZ,
                             const gz::math::Vector3d &fRecDock,
                             const gz::math::Vector3d &tauRecDock,
                             const gz::math::Vector3d &fTurbW,
                             const gz::math::Vector3d &fTotW,
                             const gz::math::Vector3d &/*tauTotW*/,
                             double maxAbsOmega)
  {
    if (simTimeS - this->lastTelemetrySimTimeS_ < this->telemetryPeriodS_ &&
        this->lastTelemetrySimTimeS_ >= 0.0)
      return;
    this->lastTelemetrySimTimeS_ = simTimeS;

    gz::msgs::Float_V msg;
    msg.add_data(simTimeS);                                   // [0]  sim_time_s
    msg.add_data(this->enabled_ ? 1.0 : 0.0);                 // [1]  enabled_flag
    msg.add_data(tOgeTot);                                    // [2]  T_oge_tot (N)
    msg.add_data(meanHRot);                                   // [3]  mean_h_rotor (m)
    msg.add_data(meanDeltaF);                                 // [4]  mean_delta_f (frac)
    msg.add_data(fIgeZ);                                      // [5]  F_ige_w.Z (N)
    msg.add_data(fRecDock.X());                               // [6]  F_rec_d.X (N)
    msg.add_data(fRecDock.Y());                               // [7]  F_rec_d.Y (N)
    msg.add_data(tauRecDock.X());                             // [8]  tau_rec_d.X (N*m)
    msg.add_data(fTurbW.X());                                 // [9]  F_turb_w.X (N)
    msg.add_data(fTurbW.Y());                                 // [10] F_turb_w.Y (N)
    msg.add_data(fTurbW.Z());                                 // [11] F_turb_w.Z (N)
    msg.add_data(fTotW.Z());                                  // [12] F_tot_w.Z (N)
    msg.add_data(maxAbsOmega);                                // [13] max_abs_omega (rad/s)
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
  std::array<gz::math::Vector3d, 4> rotorPosBody_{
      gz::math::Vector3d(0.175, -0.175, 0.17418),
      gz::math::Vector3d(-0.175, 0.175, 0.17418),
      gz::math::Vector3d(0.175, 0.175, 0.17418),
      gz::math::Vector3d(-0.175, -0.175, 0.17418)};
  gz::math::Vector3d comBody_{0.01008, 0.00011, 0.05522};

  std::string baseLinkName_{"base_link"};
  std::string dockModelName_{"landing_dock_optimal"};
  gz::sim::Entity dockEntity_{gz::sim::kNullEntity};
  gz::math::Pose3d fallbackDockPose_{3.20, 1.40, 0.0, 0.0, 0.0, 0.5235988};
  bool entitiesResolved_{false};
  bool dockResolved_{false};

  // Presets & toggles
  bool enabled_{true};
  std::string preset_{"nominal"};
  bool enableIge_{true};
  bool enableRecirc_{true};
  bool enableTurb_{true};

  // Rotor & vehicle reference constants (PROVISIONAL calibrated to model.sdf)
  double rotorRadius_{0.1524};
  double thrustCoeffKt_{3.144e-5};
  double omegaDeadband_{30.0};
  double mgRef_{17.652};

  // Component 1: Vertical IGE (PROVISIONAL)
  double kIge_{1.0};
  double kBodyFountain_{0.50};
  double deltaFMax_{0.35};
  double hMin_{0.085};
  double hFadeStart_{0.48};
  double hFadeEnd_{0.68};

  // Component 2: Asymmetric V-funnel recirculation (PROVISIONAL)
  double kRecirc_{1.0};
  double recircFxN_{0.35};
  double recircFyN_{0.65};
  double recircTxNm_{-0.065};
  double recircTyNm_{0.035};
  double recircTzNm_{0.025};

  // Component 3: Band-limited OU turbulence (PROVISIONAL)
  double kTurb_{1.0};
  double turbTauS_{0.25};
  double turbSigmaFxy_{0.22};
  double turbSigmaFz_{0.30};
  double turbSigmaTxy_{0.018};
  double turbSigmaTz_{0.010};
  uint64_t seed_{42};
  std::mt19937_64 rng_{42};
  std::normal_distribution<double> normal_{0.0, 1.0};
  std::array<double, 6> eta_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  // Telemetry publisher
  std::string telemetryTopic_{"/xb_drone/ground_effect/state"};
  double telemetryRateHz_{50.0};
  double telemetryPeriodS_{0.02};
  double lastTelemetrySimTimeS_{-1.0};
  gz::transport::Node node_;
  gz::transport::Node::Publisher pub_;
};

}  // namespace xb_aero

GZ_ADD_PLUGIN(
    xb_aero::RotorGroundEffectPlugin,
    gz::sim::System,
    xb_aero::RotorGroundEffectPlugin::ISystemConfigure,
    xb_aero::RotorGroundEffectPlugin::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
    xb_aero::RotorGroundEffectPlugin,
    "xb_aero::RotorGroundEffectPlugin")

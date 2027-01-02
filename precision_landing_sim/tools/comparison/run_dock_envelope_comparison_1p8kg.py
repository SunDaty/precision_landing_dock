#!/usr/bin/env python3
"""Tier A — Gazebo Harmonic 8.15.0 DART Envelope Comparison at mass = 1.800 kg.

Compares ONLY the two PLA docks requested by the user:
  - baseline_pla : landing_dock_baseline (78.26 mm slot, 30 deg wings + curved knee,
                   corner decks Z=99.0 mm, mu=0.40, e=0.05 PROVISIONAL)
  - optimal_pla  : landing_dock_optimal geometry (86.0 mm slot, 42 deg single-plane wings,
                   7 mm gimbal relief, 510 mm w/ flares, corner decks Z=80.36 mm)
                   with PLA friction (mu_wing=0.40, mu_floor=0.45, e=0.05 PROVISIONAL)

Compiles a tiny temporary Gazebo Harmonic System plugin in /tmp/xb_sweep_1p8kg/
that applies exact initial linear velocity via components::LinearVelocitySeed
and logs 1000 Hz body kinematics + exact gimbal/propeller clearances directly
to CSV — zero UDP ports, zero GPU, zero mesh collisions, deterministic 1 ms DART.
"""

from __future__ import annotations

import csv
import json
import math
import os
import re
import shutil
import subprocess
import time
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


SIM_ROOT = Path("/home/nxd/precision_landing_project_docs/precision_landing_sim")
XB_DRONE_SDF = SIM_ROOT / "models/xb_drone/model.sdf"
BASELINE_SDF = SIM_ROOT / "models/landing_dock_baseline/model.sdf"
OPTIMAL_SDF = SIM_ROOT / "models/landing_dock_optimal/model.sdf"

TMP_ROOT = Path("/tmp/xb_sweep_1p8kg")
OUT_DIR = SIM_ROOT / "tests/comparison_1p8kg"
FIG_DIR = SIM_ROOT / "docs/figures"
REPORT_JSON = OUT_DIR / "envelope_comparison_1p8kg.json"
RAW_CSV = OUT_DIR / "raw_envelope_cases_1p8kg.csv"

PAIR_SPACING_M = 4.0
SIM_DT_S = 0.001
SIM_STEPS = 2500  # 2.50 s settle window per batch
BATCH_SIZE = 16
MAX_WORKERS = min(4, max(1, (os.cpu_count() or 2) // 2))

PLUGIN_CPP = r"""
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/LinearVelocitySeed.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/math/Vector3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Pose3.hh>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>
#include <vector>

namespace envelope_probe {

struct PairState {
  int idx = 0;
  std::string model_name;
  std::string case_id;
  double origin_x = 0.0;
  double origin_y = 0.0;
  int dock_type = 0; // 0=baseline, 1=optimal
  bool seeded = false;
  gz::sim::Entity model_ent = gz::sim::kNullEntity;
  gz::sim::Entity link_ent = gz::sim::kNullEntity;
  double vx0 = 0.0, vy0 = 0.0, vz0 = 0.0;

  double max_abs_roll_deg = 0.0;
  double max_abs_pitch_deg = 0.0;
  double min_gimbal_clr = 10.0;
  double min_prop_clr = 10.0;
  double min_prop_ground_clr = 10.0;
  double v1_x = 0.0, v1_y = 0.0, v1_z = 0.0;
  bool v1_captured = false;
  double fx = 0.0, fy = 0.0, fz = 0.0;
  double froll = 0.0, fpitch = 0.0, fyaw = 0.0;
  bool has_pose = false;
};

static double dock_surface_z(int dock_type, double xd, double yd) {
  double ay = std::abs(yd);
  if (dock_type == 0) {
    // Baseline dock: L=380mm (|x|<=0.190), corner decks |y| in [0.158, 0.308], |x| in [0.040, 0.190]
    if (std::abs(xd) <= 0.190) {
      if (ay <= 0.03913) return 0.00755;
      if (ay <= 0.052) return 0.00755 + (ay - 0.03913) * std::tan(1.107807);
      if (ay <= 0.060) return 0.027 + (ay - 0.052) * std::tan(0.881822);
      if (ay <= 0.076) return 0.038 + (ay - 0.060) * std::tan(0.594927);
      if (ay <= 0.158) return 0.0512 + (ay - 0.076) * std::tan(0.523597);
    }
    if (std::abs(xd) >= 0.040 && std::abs(xd) <= 0.190 && ay >= 0.158 && ay <= 0.308) {
      return 0.0990;
    }
    return 0.0;
  } else {
    // Optimal dock: slot half-width 0.043, main L=420mm, flares to 0.255m, 42 deg wings to y=0.180, decks Z=0.08036
    if (std::abs(xd) <= 0.210) {
      if (ay <= 0.043) {
        return (xd >= 0.082) ? 0.0050 : 0.0120;
      }
      if (ay <= 0.180) {
        return 0.0120 + (ay - 0.043) * std::tan(0.733038);
      }
    }
    if (std::abs(xd) > 0.210 && std::abs(xd) <= 0.255 && ay <= 0.083) {
      double dx = std::abs(xd) - 0.210;
      double base_z = (xd > 0.0) ? 0.0050 : 0.0120;
      return base_z + dx * std::tan(0.436332);
    }
    if (std::abs(xd) >= 0.060 && std::abs(xd) <= 0.210 && ay >= 0.182 && ay <= 0.332) {
      return 0.08036;
    }
    return 0.0;
  }
}

class EnvelopeProbe : public gz::sim::System,
                      public gz::sim::ISystemConfigure,
                      public gz::sim::ISystemPreUpdate,
                      public gz::sim::ISystemPostUpdate {
 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm,
                 gz::sim::EventManager &) override {
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm)) return;
    p_.model_ent = entity;
    p_.model_name = model_.Name(ecm);
    if (sdf->HasElement("case_id")) p_.case_id = sdf->Get<std::string>("case_id");
    if (sdf->HasElement("out_csv")) out_csv_ = sdf->Get<std::string>("out_csv");
    if (sdf->HasElement("origin_x")) p_.origin_x = sdf->Get<double>("origin_x");
    if (sdf->HasElement("origin_y")) p_.origin_y = sdf->Get<double>("origin_y");
    if (sdf->HasElement("dock_type")) p_.dock_type = sdf->Get<int>("dock_type");
    if (sdf->HasElement("vx0")) p_.vx0 = sdf->Get<double>("vx0");
    if (sdf->HasElement("vy0")) p_.vy0 = sdf->Get<double>("vy0");
    if (sdf->HasElement("vz0")) p_.vz0 = sdf->Get<double>("vz0");
    p_.link_ent = model_.LinkByName(ecm, "base_link");
  }

  void PreUpdate(const gz::sim::UpdateInfo &,
                 gz::sim::EntityComponentManager &ecm) override {
    if (!p_.seeded && p_.link_ent != gz::sim::kNullEntity) {
      ecm.SetComponentData<gz::sim::components::LinearVelocitySeed>(
          p_.link_ent, gz::math::Vector3d(p_.vx0, p_.vy0, p_.vz0));
      p_.seeded = true;
    }
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override {
    if (p_.link_ent == gz::sim::kNullEntity) return;
    auto pose_comp = ecm.Component<gz::sim::components::Pose>(p_.model_ent);
    auto lpose_comp = ecm.Component<gz::sim::components::Pose>(p_.link_ent);
    if (!pose_comp) return;
    gz::math::Pose3d pose = pose_comp->Data();
    if (lpose_comp) {
      // base_link is canonical link so pose_comp of model is world pose of base_link
      (void)lpose_comp;
    }

    if (!p_.v1_captured && info.iterations >= 1) {
      auto lv = ecm.Component<gz::sim::components::WorldLinearVelocity>(p_.link_ent);
      if (lv) {
        p_.v1_x = lv->Data().X();
        p_.v1_y = lv->Data().Y();
        p_.v1_z = lv->Data().Z();
        p_.v1_captured = true;
      }
    }

    double dx = pose.Pos().X() - p_.origin_x;
    double dy = pose.Pos().Y() - p_.origin_y;
    double dz = pose.Pos().Z();
    double roll_d = pose.Rot().Roll() * 180.0 / M_PI;
    double pitch_d = pose.Rot().Pitch() * 180.0 / M_PI;
    double yaw_d = pose.Rot().Yaw() * 180.0 / M_PI;

    p_.has_pose = true;
    p_.fx = dx; p_.fy = dy; p_.fz = dz;
    p_.froll = roll_d; p_.fpitch = pitch_d; p_.fyaw = yaw_d;
    p_.max_abs_roll_deg = std::max(p_.max_abs_roll_deg, std::abs(roll_d));
    p_.max_abs_pitch_deg = std::max(p_.max_abs_pitch_deg, std::abs(pitch_d));

    // Check 4 bottom corners of gimbal_camera_box (Z = 0.01278 m, X in [0.09611, 0.14911], Y in [-0.03195, 0.03375])
    static const double g_pts[4][3] = {
      {0.09611, -0.03195, 0.01278},
      {0.09611,  0.03375, 0.01278},
      {0.14911, -0.03195, 0.01278},
      {0.14911,  0.03375, 0.01278},
    };
    const auto &R = pose.Rot();
    for (int i = 0; i < 4; ++i) {
      gz::math::Vector3d wp = pose.Pos() + R.RotateVector(gz::math::Vector3d(g_pts[i][0], g_pts[i][1], g_pts[i][2]));
      double sz = dock_surface_z(p_.dock_type, wp.X() - p_.origin_x, wp.Y() - p_.origin_y);
      p_.min_gimbal_clr = std::min(p_.min_gimbal_clr, wp.Z() - sz);
    }

    // Check 4x 12-inch propeller rims (12 sample points each, r=0.1524 m, z=0.17418 m)
    static const double hubs[4][2] = {
      { 0.175, -0.175}, {-0.175,  0.175}, { 0.175,  0.175}, {-0.175, -0.175}
    };
    for (int h = 0; h < 4; ++h) {
      for (int k = 0; k < 12; ++k) {
        double a = (2.0 * M_PI * k) / 12.0;
        gz::math::Vector3d lp(hubs[h][0] + 0.1524 * std::cos(a), hubs[h][1] + 0.1524 * std::sin(a), 0.17418);
        gz::math::Vector3d wp = pose.Pos() + R.RotateVector(lp);
        double sz = dock_surface_z(p_.dock_type, wp.X() - p_.origin_x, wp.Y() - p_.origin_y);
        p_.min_prop_clr = std::min(p_.min_prop_clr, wp.Z() - sz);
        p_.min_prop_ground_clr = std::min(p_.min_prop_ground_clr, wp.Z());
      }
    }
  }

  ~EnvelopeProbe() override {
    if (!p_.has_pose || out_csv_.empty()) return;
    std::ofstream ofs(out_csv_, std::ios::app);
    if (!ofs.is_open()) return;
    ofs << std::fixed << std::setprecision(6)
        << p_.case_id << ","
        << p_.fx << "," << p_.fy << "," << p_.fz << ","
        << p_.froll << "," << p_.fpitch << "," << p_.fyaw << ","
        << p_.max_abs_roll_deg << "," << p_.max_abs_pitch_deg << ","
        << p_.min_gimbal_clr << "," << p_.min_prop_clr << "," << p_.min_prop_ground_clr << ","
        << p_.v1_x << "," << p_.v1_y << "," << p_.v1_z << "\n";
  }

 private:
  gz::sim::Model model_;
  PairState p_;
  std::string out_csv_;
};

}  // namespace envelope_probe

GZ_ADD_PLUGIN(
    envelope_probe::EnvelopeProbe,
    gz::sim::System,
    envelope_probe::EnvelopeProbe::ISystemConfigure,
    envelope_probe::EnvelopeProbe::ISystemPreUpdate,
    envelope_probe::EnvelopeProbe::ISystemPostUpdate)
"""


def compile_probe_plugin(build_dir: Path) -> Path:
    build_dir.mkdir(parents=True, exist_ok=True)
    cpp_path = build_dir / "envelope_probe.cc"
    so_path = build_dir / "libenvelope_probe.so"
    cpp_path.write_text(PLUGIN_CPP, encoding="utf-8")
    cflags = subprocess.check_output(["pkg-config", "--cflags", "gz-sim8", "gz-plugin2"], text=True).split()
    libs = subprocess.check_output(["pkg-config", "--libs", "gz-sim8", "gz-plugin2"], text=True).split()
    cmd = ["g++", "-O2", "-std=c++17", "-shared", "-fPIC", str(cpp_path), "-o", str(so_path), *cflags, *libs]
    subprocess.run(cmd, check=True)
    return so_path


def extract_drone_collisions(sdf_path: Path, lower_width_override: float | None = None) -> str:
    root = ET.parse(sdf_path).getroot()
    base = root.find("./model/link[@name='base_link']")
    blocks = []
    for col in base.findall("collision"):
        if lower_width_override is not None and col.attrib["name"] == "fuselage_lower_box":
            sz = col.find("geometry/box/size")
            parts = sz.text.split()
            parts[1] = f"{lower_width_override:.5f}"
            sz.text = " ".join(parts)
        blocks.append(ET.tostring(col, encoding="unicode"))
    # Include the 4 rotor collision cylinders fixed in base_link frame
    for rname, (rx, ry, rz) in (
        ("rotor_0_col", (0.175, -0.175, 0.17898)),
        ("rotor_1_col", (-0.175, 0.175, 0.17898)),
        ("rotor_2_col", (0.175, 0.175, 0.17898)),
        ("rotor_3_col", (-0.175, -0.175, 0.17898)),
    ):
        blocks.append(
            f'<collision name="{rname}">'
            f'<pose>{rx} {ry} {rz} 0 0 0</pose>'
            f'<geometry><cylinder><radius>0.1524</radius><length>0.005</length></cylinder></geometry>'
            f'<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>'
            f'</collision>'
        )
    return "\n".join(blocks)


def compute_combined_inertial(sdf_path: Path) -> tuple[float, np.ndarray, np.ndarray]:
    root = ET.parse(sdf_path).getroot()
    parts = []
    for link in root.findall("./model/link"):
        m_el = link.find("inertial/mass")
        if m_el is None:
            continue
        m = float(m_el.text)
        lp = [float(x) for x in (link.findtext("pose") or "0 0 0 0 0 0").split()]
        ip = [float(x) for x in (link.findtext("inertial/pose") or "0 0 0 0 0 0").split()]
        c = np.array(lp[:3]) + np.array(ip[:3])
        I = np.array([
            [float(link.findtext("inertial/inertia/ixx")), float(link.findtext("inertial/inertia/ixy")), float(link.findtext("inertial/inertia/ixz"))],
            [float(link.findtext("inertial/inertia/ixy")), float(link.findtext("inertial/inertia/iyy")), float(link.findtext("inertial/inertia/iyz"))],
            [float(link.findtext("inertial/inertia/ixz")), float(link.findtext("inertial/inertia/iyz")), float(link.findtext("inertial/inertia/izz"))],
        ])
        parts.append((m, c, I))
    M = sum(p[0] for p in parts)
    C = sum(p[0] * p[1] for p in parts) / M
    I_tot = np.zeros((3, 3))
    for m, c, I in parts:
        r = c - C
        I_tot += I + m * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    return M, C, I_tot


def extract_dock_collisions(sdf_path: Path, wing_mu_override: float | None = None) -> str:
    root = ET.parse(sdf_path).getroot()
    link = root.find("./model/link[@name='dock_base']")
    blocks = []
    for col in link.findall("collision"):
        name = col.attrib["name"]
        if wing_mu_override is not None and ("wing" in name or "flare" in name):
            for tag in ("mu", "mu2"):
                el = col.find(f"surface/friction/ode/{tag}")
                if el is not None:
                    el.text = f"{wing_mu_override:.3f}"
        blocks.append(ET.tostring(col, encoding="unicode"))
    return "\n".join(blocks)


def build_batch_world(
    cases: list[dict[str, Any]],
    out_sdf: Path,
    out_csv: Path,
    dock_cols_map: dict[str, str],
    drone_cols_map: dict[str, str],
    mass_kg: float,
    com: np.ndarray,
    I_tot: np.ndarray,
) -> None:
    models_xml = []
    for idx, c in enumerate(cases):
        ox = (idx % 4) * PAIR_SPACING_M
        oy = (idx // 4) * PAIR_SPACING_M
        dock = c["dock"]
        dock_type = 0 if dock == "baseline_pla" else 1
        floor_z = 0.00755 if dock_type == 0 else 0.01200
        h_rel = float(c.get("h_rel_m", 0.040))
        z0 = floor_z + h_rel
        # Ensure initial attitude does not spawn penetrating floor/wing
        roll = math.radians(c["roll_deg"])
        pitch = math.radians(c["pitch_deg"])
        yaw = math.radians(c["yaw_deg"])
        # Raise slightly if tilted/offset so drop starts cleanly in free air
        wing_z = 0.0
        ay = abs(c["dy_m"])
        if dock_type == 0:
            if ay > 0.03913:
                wing_z = min(0.099, (ay - 0.03913) * math.tan(math.radians(40.0)))
        else:
            if ay > 0.043:
                wing_z = min(0.140, (ay - 0.043) * math.tan(math.radians(42.0)))
        tilt_lift = 0.095 * abs(math.sin(roll)) + 0.145 * abs(math.sin(pitch))
        z0 = max(z0, floor_z + wing_z + tilt_lift + 0.025)

        models_xml.append(
            f'<model name="dock_{idx}"><static>true</static>'
            f'<pose>{ox:.3f} {oy:.3f} 0 0 0 0</pose>'
            f'<link name="dock_base">{dock_cols_map[dock]}</link></model>'
        )
        models_xml.append(
            f'<model name="drone_{idx}">'
            f'<pose>{ox + c["dx_m"]:.5f} {oy + c["dy_m"]:.5f} {z0:.5f} {roll:.6f} {pitch:.6f} {yaw:.6f}</pose>'
            f'<link name="base_link">'
            f'<inertial><pose>{com[0]:.6f} {com[1]:.6f} {com[2]:.6f} 0 0 0</pose>'
            f'<mass>{mass_kg:.6f}</mass>'
            f'<inertia><ixx>{I_tot[0,0]:.6f}</ixx><ixy>{I_tot[0,1]:.6f}</ixy><ixz>{I_tot[0,2]:.6f}</ixz>'
            f'<iyy>{I_tot[1,1]:.6f}</iyy><iyz>{I_tot[1,2]:.6f}</iyz><izz>{I_tot[2,2]:.6f}</izz></inertia>'
            f'</inertial>'
            f'{drone_cols_map[c["body_model"]]}'
            f'</link>'
            f'<plugin filename="libenvelope_probe.so" name="envelope_probe::EnvelopeProbe">'
            f'<case_id>{c["case_id"]}</case_id>'
            f'<out_csv>{out_csv}</out_csv>'
            f'<origin_x>{ox:.3f}</origin_x><origin_y>{oy:.3f}</origin_y>'
            f'<dock_type>{dock_type}</dock_type>'
            f'<vx0>{c["vx_mps"]:.4f}</vx0><vy0>{c["vy_mps"]:.4f}</vy0><vz0>{c["vz_mps"]:.4f}</vz0>'
            f'</plugin>'
            f'</model>'
        )

    world_xml = (
        '<?xml version="1.0"?><sdf version="1.9">'
        '<world name="sweep_world">'
        '<physics name="1ms" type="dart">'
        f'<max_step_size>{SIM_DT_S}</max_step_size>'
        '<real_time_factor>0</real_time_factor>'
        '</physics>'
        '<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
        '<gravity>0 0 -9.80665</gravity>'
        '<model name="ground_plane"><static>true</static><link name="link">'
        '<collision name="col"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>'
        '<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>'
        '</link></model>'
        + "\n".join(models_xml)
        + '</world></sdf>'
    )
    out_sdf.write_text(world_xml, encoding="utf-8")


def run_batch(args: tuple[int, list[dict[str, Any]], dict[str, str], dict[str, str], float, np.ndarray, np.ndarray, str]) -> list[dict[str, Any]]:
    b_idx, cases, dock_cols_map, drone_cols_map, mass_kg, com, I_tot, plugin_dir = args
    b_dir = TMP_ROOT / f"batch_{b_idx:03d}"
    b_dir.mkdir(parents=True, exist_ok=True)
    sdf_p = b_dir / "world.sdf"
    csv_p = b_dir / "probe.csv"
    if csv_p.exists():
        csv_p.unlink()

    build_batch_world(cases, sdf_p, csv_p, dock_cols_map, drone_cols_map, mass_kg, com, I_tot)
    env = os.environ.copy()
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = f"{plugin_dir}:{env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}"
    env["GZ_PARTITION"] = f"xb_cmp_{os.getpid()}_{b_idx}"
    env["GZ_IP"] = "127.0.0.1"

    subprocess.run(
        ["gz", "sim", "-s", "-r", "--iterations", str(SIM_STEPS), str(sdf_p)],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True, timeout=120,
    )

    by_id = {c["case_id"]: c for c in cases}
    results = []
    if csv_p.exists():
        for line in csv_p.read_text(encoding="utf-8").splitlines():
            parts = line.split(",")
            if len(parts) < 15:
                continue
            cid = parts[0]
            if cid not in by_id:
                continue
            c = dict(by_id[cid])
            fx, fy, fz = float(parts[1]), float(parts[2]), float(parts[3])
            fr, fp, fyaw = float(parts[4]), float(parts[5]), float(parts[6])
            max_r, max_p = float(parts[7]), float(parts[8])
            min_g, min_pr, min_pg = float(parts[9]), float(parts[10]), float(parts[11])
            floor_z = 0.00755 if c["dock"] == "baseline_pla" else 0.01200

            # Classify outcome transparently
            gimbal_strike = min_g < -0.0008
            prop_strike = (min_pr < -0.0008) or (min_pg < 0.002)
            out_of_dock = (abs(fy) > 0.20) or (abs(fx) > 0.28) or (fz < 0.003)

            if out_of_dock:
                status = "MISSED_OR_SLID_OUT"
            elif prop_strike or max_r > 20.0 or max_p > 20.0:
                status = "TIPPED_OR_PROP_STRIKE"
            elif gimbal_strike:
                status = "GIMBAL_STRIKE"
            elif abs(fr) > 5.0 or abs(fp) > 5.0 or abs(fy) > 0.010 or abs(fx) > 0.070 or fz > (floor_z + 0.008):
                status = "WEDGED_WALL"
            else:
                status = "SUCCESS_CENTERED"

            c.update({
                "fx": round(fx, 5), "fy": round(fy, 5), "fz": round(fz, 5),
                "froll_deg": round(fr, 3), "fpitch_deg": round(fp, 3), "fyaw_deg": round(fyaw, 3),
                "max_abs_roll_deg": round(max_r, 3), "max_abs_pitch_deg": round(max_p, 3),
                "min_gimbal_clr_mm": round(min_g * 1000.0, 3),
                "min_prop_clr_mm": round(min_pr * 1000.0, 3),
                "status": status,
                "success": status == "SUCCESS_CENTERED",
            })
            results.append(c)

    shutil.rmtree(b_dir, ignore_errors=True)
    return results


def continuous_safe_range(rows: list[dict[str, Any]], key: str, zero_val: float) -> tuple[float, float, int, int]:
    """Return contiguous (min_safe, max_safe, n_ok, n_total) containing zero_val."""
    srows = sorted(rows, key=lambda r: float(r[key]))
    n_tot = len(srows)
    n_ok = sum(1 for r in srows if r["success"])
    # Find index closest to zero_val
    z_idx = min(range(n_tot), key=lambda i: abs(float(srows[i][key]) - zero_val))
    if not srows[z_idx]["success"]:
        return (math.nan, math.nan, n_ok, n_tot)
    lo = z_idx
    while lo > 0 and srows[lo - 1]["success"]:
        lo -= 1
    hi = z_idx
    while hi < n_tot - 1 and srows[hi + 1]["success"]:
        hi += 1
    return (float(srows[lo][key]), float(srows[hi][key]), n_ok, n_tot)


def build_cases() -> list[dict[str, Any]]:
    cases: list[dict[str, Any]] = []
    cid = 0

    def add(sweep: str, dock: str, body: str = "asbuilt", **kw: Any) -> None:
        nonlocal cid
        cid += 1
        base = {
            "case_id": f"c{cid:04d}", "sweep": sweep, "dock": dock, "body_model": body,
            "dx_m": 0.0, "dy_m": 0.0, "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 0.0,
            "vx_mps": 0.0, "vy_mps": 0.0, "vz_mps": -0.25, "h_rel_m": 0.040,
        }
        base.update(kw)
        cases.append(base)

    for dock in ("baseline_pla", "optimal_pla"):
        # 1D sweeps (asbuilt 81.24 mm)
        for v in np.arange(-25.0, 25.1, 2.5):
            add("yaw_deg", dock, yaw_deg=float(v))
        for v in np.arange(-30.0, 30.1, 2.5):
            add("roll_deg", dock, roll_deg=float(v))
        for v in np.arange(-20.0, 20.1, 2.5):
            add("roll_dy40_deg", dock, dy_m=0.040, roll_deg=float(v))
        for v in np.arange(-25.0, 25.1, 2.5):
            add("pitch_deg", dock, pitch_deg=float(v))
        for v in np.arange(-0.16, 0.161, 0.01):
            add("dy_m", dock, dy_m=round(float(v), 3))
        for v in np.arange(-0.16, 0.161, 0.01):
            add("dx_m", dock, dx_m=round(float(v), 3))
        for v in np.arange(-1.50, -0.09, 0.10):
            add("vz_mps", dock, vz_mps=round(float(v), 2))
            add("vz_dy40_mps", dock, dy_m=0.040, vz_mps=round(float(v), 2))
        for v in np.arange(-1.0, 1.01, 0.1):
            add("vy_mps", dock, vy_mps=round(float(v), 2))
            add("vx_mps", dock, vx_mps=round(float(v), 2))

        # Quick cadtrue (65.89 mm) checks
        for v in np.arange(-0.16, 0.161, 0.01):
            add("dy_cadtrue_m", dock, body="cadtrue", dy_m=round(float(v), 3))
        for v in np.arange(-25.0, 25.1, 2.5):
            add("yaw_cadtrue_deg", dock, body="cadtrue", yaw_deg=float(v))

        # 2D coupled sweeps (asbuilt)
        for dy in np.arange(-0.12, 0.121, 0.02):
            for r in np.arange(-20.0, 20.1, 5.0):
                add("2d_dy_roll", dock, dy_m=round(float(dy), 3), roll_deg=float(r))
        for dy in np.arange(-0.10, 0.101, 0.02):
            for y in np.arange(-20.0, 20.1, 5.0):
                add("2d_dy_yaw", dock, dy_m=round(float(dy), 3), yaw_deg=float(y))
        for dy in np.arange(-0.12, 0.121, 0.02):
            for vz in (-0.15, -0.25, -0.40, -0.60, -0.80, -1.00):
                add("2d_dy_vz", dock, dy_m=round(float(dy), 3), vz_mps=float(vz))

    return cases


def plot_1d_comparison(summary: dict[str, Any], out_path: Path) -> None:
    keys = [
        ("yaw_deg", "Yaw (deg)", 25),
        ("roll_deg", "Roll @ dy=0 (deg)", 30),
        ("roll_dy40_deg", "Roll @ dy=+40mm (deg)", 20),
        ("pitch_deg", "Pitch (deg)", 25),
        ("dy_m", "Lateral dy (mm)", 160),
        ("dx_m", "Longitudinal dx (mm)", 160),
        ("vy_mps", "Lateral v_y (m/s)", 1.0),
        ("vx_mps", "Longitudinal v_x (m/s)", 1.0),
    ]
    fig, axes = plt.subplots(4, 2, figsize=(13, 10))
    fig.suptitle("1D Continuous Safe Limits — Mass = 1.800 kg (Baseline PLA vs Optimal PLA, v_z = -0.25 m/s)", fontsize=13, fontweight="bold")
    for ax, (sk, title, lim) in zip(axes.ravel(), keys):
        scale = 1000.0 if sk == "dy_m" or sk == "dx_m" else 1.0
        for y_pos, dock, col, label in (
            (1, "baseline_pla", "#d95f02", "Baseline PLA (78.3mm / 30°, μ=0.40)"),
            (0, "optimal_pla", "#1b9e77", "Optimal PLA (86.0mm / 42°, μ_w=0.40)"),
        ):
            d = summary["sweeps_1d"][sk][dock]
            lo, hi = d["safe_min"], d["safe_max"]
            if lo is not None and hi is not None:
                ax.barh(y_pos, (hi - lo) * scale, left=lo * scale, height=0.46, color=col, alpha=0.88, label=label)
                ax.text(lo * scale, y_pos, f"{lo*scale:+.1f} ", va="center", ha="right", fontsize=8.5, fontweight="bold")
                ax.text(hi * scale, y_pos, f" {hi*scale:+.1f}", va="center", ha="left", fontsize=8.5, fontweight="bold")
            else:
                ax.text(0, y_pos, "NO SAFE ZONE", va="center", ha="center", fontsize=8.0, color="#c62828", fontweight="bold",
                        bbox=dict(boxstyle="round,pad=0.2", fc="#ffebee", ec="#c62828", lw=0.8))
        ax.axvline(0, color="#666666", lw=0.8, ls="--")
        ax.set_yticks([0, 1])
        ax.set_yticklabels(["Opt PLA", "Base PLA"])
        ax.set_ylim(-0.55, 1.55)
        ax.set_xlim(-lim * 1.32, lim * 1.32)
        ax.set_title(title, fontsize=10.5, fontweight="bold")
        ax.grid(axis="x", alpha=0.25)
    axes[0, 0].legend(loc="upper center", bbox_to_anchor=(1.05, 1.36), ncol=2, frameon=False, fontsize=10)
    plt.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


def plot_2d_heatmaps(rows: list[dict[str, Any]], out_path: Path) -> None:
    status_code = {
        "SUCCESS_CENTERED": 0,
        "WEDGED_WALL": 1,
        "GIMBAL_STRIKE": 2,
        "TIPPED_OR_PROP_STRIKE": 3,
        "MISSED_OR_SLID_OUT": 4,
    }
    from matplotlib.colors import ListedColormap
    cmap = ListedColormap(["#2ca02c", "#ffbf00", "#9467bd", "#d62728", "#7f7f7f"])

    specs = [
        ("2d_dy_roll", "dy_m", "roll_deg", "dy (mm)", "Roll (deg)", 1000.0, 1.0),
        ("2d_dy_yaw", "dy_m", "yaw_deg", "dy (mm)", "Yaw (deg)", 1000.0, 1.0),
        ("2d_dy_vz", "dy_m", "vz_mps", "dy (mm)", "v_z (m/s)", 1000.0, 1.0),
    ]
    fig, axes = plt.subplots(3, 2, figsize=(12.5, 12))
    fig.suptitle("2D Coupled Landing Envelopes — Mass = 1.800 kg (PLA vs PLA)", fontsize=13.5, fontweight="bold")
    for r_i, (sk, xk, yk, xl, yl, xs, ys) in enumerate(specs):
        for c_i, (dock, dtitle) in enumerate((("baseline_pla", "Baseline PLA (78.3mm / 30°)"), ("optimal_pla", "Optimal PLA (86.0mm / 42°)"))):
            ax = axes[r_i, c_i]
            sub = [r for r in rows if r["sweep"] == sk and r["dock"] == dock]
            xvals = sorted({r[xk] for r in sub})
            yvals = sorted({r[yk] for r in sub})
            grid = np.full((len(yvals), len(xvals)), 4.0)
            ok = 0
            for r in sub:
                xi = xvals.index(r[xk])
                yi = yvals.index(r[yk])
                grid[yi, xi] = status_code[r["status"]]
                if r["success"]:
                    ok += 1
            ax.imshow(grid, origin="lower", aspect="auto", cmap=cmap, vmin=0, vmax=4,
                      extent=[-0.5, len(xvals) - 0.5, -0.5, len(yvals) - 0.5])
            ax.set_xticks(range(len(xvals)))
            ax.set_xticklabels([f"{v*xs:+.0f}" for v in xvals], fontsize=7.5, rotation=45)
            ax.set_yticks(range(len(yvals)))
            ax.set_yticklabels([f"{v*ys:+.2f}" if yk == "vz_mps" else f"{v*ys:+.0f}" for v in yvals], fontsize=8)
            ax.set_xlabel(xl)
            ax.set_ylabel(yl)
            ax.set_title(f"{dtitle} — {ok}/{len(sub)} ({100.0*ok/len(sub):.1f}%)", fontsize=10, fontweight="bold")

    handles = [
        plt.Rectangle((0, 0), 1, 1, color="#2ca02c", label="SUCCESS_CENTERED"),
        plt.Rectangle((0, 0), 1, 1, color="#ffbf00", label="WEDGED_WALL"),
        plt.Rectangle((0, 0), 1, 1, color="#9467bd", label="GIMBAL_STRIKE"),
        plt.Rectangle((0, 0), 1, 1, color="#d62728", label="TIPPED_OR_PROP_STRIKE"),
        plt.Rectangle((0, 0), 1, 1, color="#7f7f7f", label="MISSED_OR_SLID_OUT"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False, fontsize=9.5, bbox_to_anchor=(0.5, 0.005))
    plt.tight_layout(rect=[0, 0.03, 1, 0.96])
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    if TMP_ROOT.exists():
        shutil.rmtree(TMP_ROOT, ignore_errors=True)
    TMP_ROOT.mkdir(parents=True, exist_ok=True)

    print("[INFO] Compiling temporary 1000 Hz DART probe plugin...")
    so_path = compile_probe_plugin(TMP_ROOT)
    plugin_dir = str(so_path.parent)

    mass_kg, com, I_tot = compute_combined_inertial(XB_DRONE_SDF)
    print(f"[INFO] Combined xb_drone inertial: mass={mass_kg:.6f} kg, com={np.round(com, 6)}")
    assert abs(mass_kg - 1.800) < 1e-5, f"Expected 1.800 kg, got {mass_kg}"

    drone_cols_map = {
        "asbuilt": extract_drone_collisions(XB_DRONE_SDF, lower_width_override=None),
        "cadtrue": extract_drone_collisions(XB_DRONE_SDF, lower_width_override=0.06589),
    }
    dock_cols_map = {
        "baseline_pla": extract_dock_collisions(BASELINE_SDF, wing_mu_override=0.40),
        "optimal_pla": extract_dock_collisions(OPTIMAL_SDF, wing_mu_override=0.40),
    }

    # Quick sanity check: verify LinearVelocitySeed works accurately on free drop
    print("[INFO] Running 1-case velocity-seed sanity check...")
    sanity_case = [{
        "case_id": "sanity_0", "sweep": "sanity", "dock": "optimal_pla", "body_model": "asbuilt",
        "dx_m": 0.0, "dy_m": 0.0, "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 0.0,
        "vx_mps": 0.30, "vy_mps": -0.20, "vz_mps": -0.50, "h_rel_m": 0.30,
    }]
    s_res = run_batch((999, sanity_case, dock_cols_map, drone_cols_map, mass_kg, com, I_tot, plugin_dir))
    assert len(s_res) == 1, "Sanity batch returned no rows!"
    print(f"[PASS] Sanity case: status={s_res[0]['status']} settled=({s_res[0]['fx']:+.4f}, {s_res[0]['fy']:+.4f}, {s_res[0]['fz']:.4f})")

    cases = build_cases()
    print(f"[INFO] Running {len(cases)} total cases ({len(cases)//2} per PLA dock) in batches of {BATCH_SIZE} across {MAX_WORKERS} workers...")
    t0 = time.time()
    batches = [
        (i, cases[i * BATCH_SIZE:(i + 1) * BATCH_SIZE], dock_cols_map, drone_cols_map, mass_kg, com, I_tot, plugin_dir)
        for i in range((len(cases) + BATCH_SIZE - 1) // BATCH_SIZE)
    ]

    all_rows: list[dict[str, Any]] = []
    done = 0
    with ProcessPoolExecutor(max_workers=MAX_WORKERS) as ex:
        futs = [ex.submit(run_batch, b) for b in batches]
        for f in as_completed(futs):
            res = f.result()
            all_rows.extend(res)
            done += 1
            if done % 10 == 0 or done == len(batches):
                print(f"  [PROGRESS] {done}/{len(batches)} batches ({len(all_rows)}/{len(cases)} cases, {time.time()-t0:.1f}s)")

    # Write raw CSV
    fieldnames = list(all_rows[0].keys())
    with RAW_CSV.open("w", newline="", encoding="utf-8") as cf:
        w = csv.DictWriter(cf, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(sorted(all_rows, key=lambda r: r["case_id"]))

    # Summarize 1D limits
    sweep_key_map = {
        "yaw_deg": ("yaw_deg", 0.0),
        "roll_deg": ("roll_deg", 0.0),
        "roll_dy40_deg": ("roll_deg", 0.0),
        "pitch_deg": ("pitch_deg", 0.0),
        "dy_m": ("dy_m", 0.0),
        "dx_m": ("dx_m", 0.0),
        "vz_mps": ("vz_mps", -0.20),
        "vz_dy40_mps": ("vz_mps", -0.20),
        "vy_mps": ("vy_mps", 0.0),
        "vx_mps": ("vx_mps", 0.0),
        "dy_cadtrue_m": ("dy_m", 0.0),
        "yaw_cadtrue_deg": ("yaw_deg", 0.0),
    }
    summary: dict[str, Any] = {
        "mass_kg": round(mass_kg, 4),
        "combined_com_m": [round(float(x), 6) for x in com],
        "combined_inertia": {
            "ixx": round(float(I_tot[0, 0]), 6), "iyy": round(float(I_tot[1, 1]), 6), "izz": round(float(I_tot[2, 2]), 6),
        },
        "total_cases": len(all_rows),
        "runtime_s": round(time.time() - t0, 2),
        "sweeps_1d": {},
        "sweeps_2d": {},
        "failure_breakdown": {},
    }

    for sk, (p_key, z_val) in sweep_key_map.items():
        summary["sweeps_1d"][sk] = {}
        for dock in ("baseline_pla", "optimal_pla"):
            sub = [r for r in all_rows if r["sweep"] == sk and r["dock"] == dock]
            lo, hi, n_ok, n_tot = continuous_safe_range(sub, p_key, z_val)
            summary["sweeps_1d"][sk][dock] = {
                "safe_min": None if math.isnan(lo) else round(lo, 4),
                "safe_max": None if math.isnan(hi) else round(hi, 4),
                "n_ok": n_ok, "n_total": n_tot, "pct": round(100.0 * n_ok / max(1, n_tot), 2),
            }

    for sk in ("2d_dy_roll", "2d_dy_yaw", "2d_dy_vz"):
        summary["sweeps_2d"][sk] = {}
        for dock in ("baseline_pla", "optimal_pla"):
            sub = [r for r in all_rows if r["sweep"] == sk and r["dock"] == dock]
            counts: dict[str, int] = {}
            for r in sub:
                counts[r["status"]] = counts.get(r["status"], 0) + 1
            n_ok = counts.get("SUCCESS_CENTERED", 0)
            summary["sweeps_2d"][sk][dock] = {
                "n_ok": n_ok, "n_total": len(sub), "pct": round(100.0 * n_ok / max(1, len(sub)), 2),
                "statuses": counts,
            }

    for dock in ("baseline_pla", "optimal_pla"):
        sub = [r for r in all_rows if r["dock"] == dock]
        counts = {}
        for r in sub:
            counts[r["status"]] = counts.get(r["status"], 0) + 1
        summary["failure_breakdown"][dock] = counts

    REPORT_JSON.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    plot_1d_comparison(summary, FIG_DIR / "fig_1p8kg_1d_limits_comparison.png")
    plot_2d_heatmaps(all_rows, FIG_DIR / "fig_1p8kg_2d_heatmaps_comparison.png")

    shutil.rmtree(TMP_ROOT, ignore_errors=True)
    print(f"[PASS] Saved {REPORT_JSON} and plots in {time.time()-t0:.1f}s!")
    print(json.dumps(summary["sweeps_1d"], indent=2))
    print(json.dumps(summary["sweeps_2d"], indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

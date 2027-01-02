#!/usr/bin/env python3
"""Reconstruct the original baseline landing dock model (landing_dock_baseline)
from read-only SolidWorks STEP file Be_dap_chinh_goc.STEP.

Runs with `.venv/bin/python` (requires `OCP` and `trimesh`).
Outputs to: precision_landing_sim/models/landing_dock_baseline/
  - meshes/visual/landing_dock_body.stl   (tessellated STEP in FLU, m)
  - meshes/visual/aruco_corner_mounts.stl (4x 150x150 mm corner decks + outer walls)
  - meshes/visual/aruco_quad_1x1.obj      (copied from landing_dock_optimal)
  - materials/textures/aruco_mip_36h12_id0..6.png (copied from landing_dock_optimal)
  - model.config & model.sdf              (17 analytical box collisions, mu=0.40 PLA, e=0.05)
"""

from __future__ import annotations

import shutil
from pathlib import Path

import numpy as np
import trimesh
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS


STEP_PATH = Path("/home/nxd/precision_landing_project_docs/Be_dap_chinh_goc.STEP")
SIM_ROOT = Path("/home/nxd/precision_landing_project_docs/precision_landing_sim")
OPT_DIR = SIM_ROOT / "models/landing_dock_optimal"
OUT_DIR = SIM_ROOT / "models/landing_dock_baseline"
MESH_DIR = OUT_DIR / "meshes/visual"
TEX_DIR = OUT_DIR / "materials/textures"


def step_to_flu(x_mm: float, y_mm: float, z_mm: float) -> tuple[float, float, float]:
    """Convert Be_dap_chinh_goc.STEP (mm) -> dock_base FLU (m)."""
    return (
        (y_mm - 10.0) / 1000.0,
        -x_mm / 1000.0,
        (z_mm + 0.01) / 1000.0,
    )


def tessellate_step_to_stl(step_path: Path, out_stl: Path) -> trimesh.Trimesh:
    reader = STEPControl_Reader()
    status = reader.ReadFile(str(step_path))
    if status != 1:
        raise RuntimeError(f"Failed to read STEP file: {step_path} (status={status})")
    reader.TransferRoots()
    shape = reader.OneShape()

    # Fine linear & angular deflection for clean funnel visuals
    BRepMesh_IncrementalMesh(shape, 0.25, False, 0.2, True)

    verts: list[tuple[float, float, float]] = []
    faces: list[tuple[int, int, int]] = []
    v_offset = 0

    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            trsf = loc.Transformation()
            n_nodes = tri.NbNodes()
            n_tris = tri.NbTriangles()
            for i in range(1, n_nodes + 1):
                p = tri.Node(i).Transformed(trsf)
                verts.append(step_to_flu(p.X(), p.Y(), p.Z()))
            reversed_face = face.Orientation() == TopAbs_REVERSED
            for i in range(1, n_tris + 1):
                n1, n2, n3 = tri.Triangle(i).Get()
                if reversed_face:
                    faces.append((v_offset + n1 - 1, v_offset + n3 - 1, v_offset + n2 - 1))
                else:
                    faces.append((v_offset + n1 - 1, v_offset + n2 - 1, v_offset + n3 - 1))
            v_offset += n_nodes
        explorer.Next()

    mesh = trimesh.Trimesh(vertices=np.array(verts, dtype=np.float64), faces=np.array(faces, dtype=np.int64), process=False)
    out_stl.parent.mkdir(parents=True, exist_ok=True)
    mesh.export(str(out_stl))
    return mesh


def build_corner_mounts_stl(out_stl: Path) -> trimesh.Trimesh:
    """Create 4 corner ArUco decks (150x150x4 mm @ Z_top=0.099 m) + outer support walls."""
    parts: list[trimesh.Trimesh] = []
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            plate = trimesh.creation.box(extents=(0.150, 0.150, 0.004))
            plate.apply_translation((sx * 0.115, sy * 0.233, 0.097))
            parts.append(plate)
            leg = trimesh.creation.box(extents=(0.150, 0.008, 0.095))
            leg.apply_translation((sx * 0.115, sy * 0.304, 0.0475))
            parts.append(leg)
    combined = trimesh.util.concatenate(parts)
    out_stl.parent.mkdir(parents=True, exist_ok=True)
    combined.export(str(out_stl))
    return combined


def write_model_config(path: Path) -> None:
    path.write_text(
        """<?xml version="1.0"?>
<model>
  <name>landing_dock_baseline</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>

  <author>
    <name>precision_landing_sim team</name>
    <email>team@precision-landing-sim.local</email>
  </author>

  <description>
    Reconstructed original baseline PLA landing dock from read-only SolidWorks
    Be_dap_chinh_goc.STEP for head-to-head comparison against landing_dock_optimal.
    Includes 17 analytical box collisions (78.26 mm slot, 30.0 deg wings,
    curved knee 34.09/50.52/63.47 deg, 4 corner decks at Z=99.0 mm, mu=0.40 PLA,
    e=0.05 PROVISIONAL) and 7x DICT_ARUCO_MIP_36h12 tags.
  </description>
</model>
""",
        encoding="utf-8",
    )


def _collision_box(name: str, pose: str, size: str, mu: float = 0.40, e: float = 0.05, comment: str = "") -> str:
    c_line = f"      <!-- {comment} -->\n" if comment else ""
    return (
        f"{c_line}"
        f'      <collision name="{name}">\n'
        f"        <pose>{pose}</pose>\n"
        f"        <geometry><box><size>{size}</size></box></geometry>\n"
        f"        <surface>\n"
        f"          <contact><ode><min_depth>0.0005</min_depth><max_vel>10.0</max_vel></ode></contact>\n"
        f"          <bounce><restitution_coefficient>{e:.2f}</restitution_coefficient><threshold>0.2</threshold></bounce>\n"
        f"          <!-- PROVISIONAL dry FDM PLA (DART uses min(mu1, mu2)) -->\n"
        f"          <friction><ode><mu>{mu:.2f}</mu><mu2>{mu:.2f}</mu2></ode></friction>\n"
        f"        </surface>\n"
        f"      </collision>\n"
    )


def _aruco_visual(name: str, pose: str, scale: float, tex_name: str, comment: str = "") -> str:
    c_line = f"      <!-- {comment} -->\n" if comment else ""
    return (
        f"{c_line}"
        f'      <visual name="{name}">\n'
        f"        <cast_shadows>false</cast_shadows>\n"
        f"        <pose>{pose}</pose>\n"
        f"        <geometry>\n"
        f"          <mesh>\n"
        f"            <uri>model://landing_dock_baseline/meshes/visual/aruco_quad_1x1.obj</uri>\n"
        f"            <scale>{scale:.5f} {scale:.5f} 1.0</scale>\n"
        f"          </mesh>\n"
        f"        </geometry>\n"
        f"        <material>\n"
        f"          <ambient>0.90 0.90 0.90 1</ambient>\n"
        f"          <diffuse>1.00 1.00 1.00 1</diffuse>\n"
        f"          <specular>0.02 0.02 0.02 1</specular>\n"
        f"          <pbr><metal>\n"
        f"            <albedo_map>model://landing_dock_baseline/materials/textures/{tex_name}</albedo_map>\n"
        f"            <metalness>0.0</metalness>\n"
        f"            <roughness>0.92</roughness>\n"
        f"          </metal></pbr>\n"
        f"        </material>\n"
        f"      </visual>\n"
    )


def write_model_sdf(path: Path) -> None:
    aruco_block = "".join(
        [
            _aruco_visual("aruco_id0_slot_micro_visual", "0.12261 0.00000 0.00775 0 0 0", 0.01500, "aruco_mip_36h12_id0.png", "ID 0: quad 0.015 m / black 0.012 m"),
            _aruco_visual("aruco_id1_fl_visual", "0.11500 0.23300 0.09920 0 0 0", 0.15000, "aruco_mip_36h12_id1.png", "ID 1 (FL): quad 0.150 m / black 0.120 m"),
            _aruco_visual("aruco_id2_fr_visual", "0.11500 -0.23300 0.09920 0 0 0", 0.15000, "aruco_mip_36h12_id2.png", "ID 2 (FR): quad 0.150 m / black 0.120 m"),
            _aruco_visual("aruco_id3_rl_visual", "-0.11500 0.23300 0.09920 0 0 0", 0.15000, "aruco_mip_36h12_id3.png", "ID 3 (RL): quad 0.150 m / black 0.120 m"),
            _aruco_visual("aruco_id4_rr_visual", "-0.11500 -0.23300 0.09920 0 0 0", 0.15000, "aruco_mip_36h12_id4.png", "ID 4 (RR): quad 0.150 m / black 0.120 m"),
            _aruco_visual("aruco_id5_slot_med_fwd_visual", "0.16200 0.00000 0.00775 0 0 0", 0.04875, "aruco_mip_36h12_id5.png", "ID 5: quad 0.04875 m / black 0.039 m"),
            _aruco_visual("aruco_id6_slot_med_aft_visual", "0.08900 0.00000 0.00775 0 0 0", 0.03750, "aruco_mip_36h12_id6.png", "ID 6: quad 0.03750 m / black 0.030 m"),
        ]
    )

    col_block = "".join(
        [
            _collision_box("slot_floor_col", "0.00000 0.00000 0.003775 0 0 0", "0.38000 0.07826 0.00755", comment="1. Flat slot floor: 78.26 mm, top Z = +0.00755 m"),
            _collision_box("wall_lower_left_col", "0.00000 0.04635 0.01754 1.107807 0 0", "0.38000 0.02434 0.00400", comment="2-3. Lower steep walls (63.47 deg)"),
            _collision_box("wall_lower_right_col", "0.00000 -0.04635 0.01754 -1.107807 0 0", "0.38000 0.02434 0.00400"),
            _collision_box("wall_knee1_left_col", "0.00000 0.05554 0.03291 0.881822 0 0", "0.38000 0.01258 0.00400", comment="4-5. Curved knee 1 (50.52 deg)"),
            _collision_box("wall_knee1_right_col", "0.00000 -0.05554 0.03291 -0.881822 0 0", "0.38000 0.01258 0.00400"),
            _collision_box("wall_knee2_left_col", "0.00000 0.06812 0.04347 0.594927 0 0", "0.38000 0.02173 0.00400", comment="6-7. Curved knee 2 (34.09 deg)"),
            _collision_box("wall_knee2_right_col", "0.00000 -0.06812 0.04347 -0.594927 0 0", "0.38000 0.02173 0.00400"),
            _collision_box("wing_30deg_left_col", "0.00000 0.11779 0.07304 0.523597 0 0", "0.38000 0.09420 0.00400", comment="8-9. Upper 30.0 deg funnel wings"),
            _collision_box("wing_30deg_right_col", "0.00000 -0.11779 0.07304 -0.523597 0 0", "0.38000 0.09420 0.00400"),
            _collision_box("corner_plate_fl_col", "0.11500 0.23300 0.09700 0 0 0", "0.15000 0.15000 0.00400", comment="10-13. Corner decks (top Z = +0.099 m)"),
            _collision_box("corner_plate_fr_col", "0.11500 -0.23300 0.09700 0 0 0", "0.15000 0.15000 0.00400"),
            _collision_box("corner_plate_rl_col", "-0.11500 0.23300 0.09700 0 0 0", "0.15000 0.15000 0.00400"),
            _collision_box("corner_plate_rr_col", "-0.11500 -0.23300 0.09700 0 0 0", "0.15000 0.15000 0.00400"),
            _collision_box("corner_leg_fl_col", "0.11500 0.30400 0.04750 0 0 0", "0.15000 0.00800 0.09500", comment="14-17. Outer support legs"),
            _collision_box("corner_leg_fr_col", "0.11500 -0.30400 0.04750 0 0 0", "0.15000 0.00800 0.09500"),
            _collision_box("corner_leg_rl_col", "-0.11500 0.30400 0.04750 0 0 0", "0.15000 0.00800 0.09500"),
            _collision_box("corner_leg_rr_col", "-0.11500 -0.30400 0.04750 0 0 0", "0.15000 0.00800 0.09500"),
        ]
    )

    sdf = f"""<?xml version="1.0"?>
<!--
  landing_dock_baseline — Original Baseline PLA Dock (Be_dap_chinh_goc.STEP)
  Slot width: 78.26 mm | Floor Z: 7.55 mm | Wings: 30.0 deg | Knee: 34.09/50.52/63.47 deg
  Corner decks: 150x150 mm at Z_top = 99.0 mm | Length: 380 mm
  PROVISIONAL PLA friction: mu = mu2 = 0.40, restitution = 0.05
  ArUco: 7-tag 3-tier DICT_ARUCO_MIP_36h12 (black/quad = 0.80)
-->
<sdf version="1.9">
  <model name="landing_dock_baseline">
    <static>true</static>
    <pose>0 0 0 0 0 0</pose>
    <link name="dock_base">
      <visual name="dock_body_visual">
        <geometry>
          <mesh><uri>model://landing_dock_baseline/meshes/visual/landing_dock_body.stl</uri></mesh>
        </geometry>
        <material>
          <ambient>0.24 0.26 0.28 1</ambient>
          <diffuse>0.32 0.34 0.37 1</diffuse>
          <specular>0.12 0.12 0.13 1</specular>
          <pbr><metal><metalness>0.0</metalness><roughness>0.60</roughness></metal></pbr>
        </material>
      </visual>
      <visual name="aruco_mounts_visual">
        <geometry>
          <mesh><uri>model://landing_dock_baseline/meshes/visual/aruco_corner_mounts.stl</uri></mesh>
        </geometry>
        <material>
          <ambient>0.20 0.22 0.24 1</ambient>
          <diffuse>0.26 0.28 0.31 1</diffuse>
          <specular>0.10 0.10 0.11 1</specular>
          <pbr><metal><metalness>0.0</metalness><roughness>0.60</roughness></metal></pbr>
        </material>
      </visual>
{aruco_block}
      <!-- ==================== ANALYTICAL COLLISIONS (17 boxes) ==================== -->
{col_block}
    </link>
  </model>
</sdf>
"""
    path.write_text(sdf, encoding="utf-8")


def main() -> int:
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    TEX_DIR.mkdir(parents=True, exist_ok=True)

    print(f"[INFO] Tessellating {STEP_PATH} ...")
    body = tessellate_step_to_stl(STEP_PATH, MESH_DIR / "landing_dock_body.stl")
    print(f"[INFO] Body STL bounds (m): min={np.round(body.bounds[0], 5)} max={np.round(body.bounds[1], 5)} faces={len(body.faces)}")

    mounts = build_corner_mounts_stl(MESH_DIR / "aruco_corner_mounts.stl")
    print(f"[INFO] Mounts STL bounds (m): min={np.round(mounts.bounds[0], 5)} max={np.round(mounts.bounds[1], 5)} faces={len(mounts.faces)}")

    shutil.copy2(OPT_DIR / "meshes/visual/aruco_quad_1x1.obj", MESH_DIR / "aruco_quad_1x1.obj")
    for tid in range(7):
        name = f"aruco_mip_36h12_id{tid}.png"
        shutil.copy2(OPT_DIR / "materials/textures" / name, TEX_DIR / name)

    write_model_config(OUT_DIR / "model.config")
    write_model_sdf(OUT_DIR / "model.sdf")
    print(f"[PASS] Built {OUT_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

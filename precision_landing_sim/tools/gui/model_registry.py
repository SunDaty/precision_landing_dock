#!/usr/bin/env python3
"""Plug-and-play Multi-Version Model Registry for precision_landing_sim.

Auto-discovers every subfolder under `precision_landing_sim/models/*/` that
contains `model.sdf`. Reads optional `model_meta.json` if present; otherwise
infers role (`drone` or `dock`), geometry, friction defaults, camera specs,
and ArUco tag layouts directly from `model.sdf` XML.
"""

from __future__ import annotations

import json
import math
import os
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


SIM_ROOT = Path("/home/nxd/precision_landing_project_docs/precision_landing_sim")
MODELS_DIR = SIM_ROOT / "models"


def _parse_floats(text: str | None, expected: int, default: float = 0.0) -> tuple[float, ...]:
    if not text:
        return tuple(default for _ in range(expected))
    vals = [float(x) for x in text.strip().split()]
    if len(vals) < expected:
        vals.extend([default] * (expected - len(vals)))
    return tuple(vals[:expected])


def _is_floor_col(name: str) -> bool:
    n = name.lower()
    return "floor" in n


def _is_wing_or_wall_col(name: str) -> bool:
    n = name.lower()
    return ("wing" in n) or ("wall" in n) or ("knee" in n) or ("flare" in n)


def _compute_yz_box_segment(pose: tuple[float, ...], size: tuple[float, ...]) -> tuple[tuple[float, float], tuple[float, float], float]:
    """Compute top-surface 2D line segment (y0, z0) -> (y1, z1) in YZ plane for a roll-rotated box."""
    _px, py, pz, roll, _pitch, _yaw = pose
    _sx, sy, sz = size
    # For a box rotated around +X by `roll`, local +Y -> (cos r, sin r), local +Z -> (-sin r, cos r)
    ty, tz = math.cos(roll), math.sin(roll)
    ny, nz = -math.sin(roll), math.cos(roll)
    # Choose normal facing upward (nz >= 0) so we draw the contact top surface
    if nz < 0:
        ny, nz = -ny, -nz
    cy = py + 0.5 * sz * ny
    cz = pz + 0.5 * sz * nz
    p0 = (cy - 0.5 * sy * ty, cz - 0.5 * sy * tz)
    p1 = (cy + 0.5 * sy * ty, cz + 0.5 * sy * tz)
    return p0, p1, abs(math.degrees(roll))


def _infer_aruco_tier(tag_id: int, black_side_m: float, name: str) -> str:
    nl = name.lower()
    if "micro" in nl or black_side_m <= 0.018:
        return "tier3_micro"
    if "med" in nl or "slot" in nl or black_side_m <= 0.060:
        return "tier2_slot_med"
    return "tier1_corner"


def _parse_aruco_id(name: str) -> int | None:
    m = re.search(r"aruco_id(\d+)", name.lower())
    if m:
        return int(m.group(1))
    m2 = re.search(r"id(\d+)", name.lower())
    if m2:
        return int(m2.group(1))
    return None


@dataclass
class BoxSegmentYZ:
    name: str
    p0: tuple[float, float]
    p1: tuple[float, float]
    angle_deg: float
    kind: str  # "floor" | "wing" | "deck" | "leg" | "other"


@dataclass
class ArUcoTagSpec:
    tag_id: int
    name: str
    tier: str
    center_xyz: tuple[float, float, float]
    black_side_m: float
    quad_side_m: float


@dataclass
class ModelSpec:
    name: str
    role: str  # "drone" | "dock"
    path: Path
    sdf_path: Path
    display_name: str = ""
    description: str = ""
    has_meta_json: bool = False

    # Dock fields
    floor_z_m: float = 0.012
    slot_width_m: float = 0.086
    wing_angle_deg: float = 42.0
    mu_wing_default: float = 0.22
    mu_floor_default: float = 0.45
    restitution_default: float = 0.05
    yz_segments: list[BoxSegmentYZ] = field(default_factory=list)
    aruco_tags: dict[int, ArUcoTagSpec] = field(default_factory=dict)
    aruco_dict: str = "DICT_ARUCO_MIP_36h12"
    aruco_black_ratio: float = 0.80
    dock_bbox_y_half_m: float = 0.332
    dock_top_z_m: float = 0.135

    # Drone fields
    total_mass_kg: float = 1.800
    lower_width_m: float = 0.08124
    lower_height_m: float = 0.04352
    com_xyz_m: tuple[float, float, float] = (0.01008, 0.00011, 0.05522)
    camera_topic: str = "/xb_drone/camera/image"
    camera_pose_body: tuple[float, float, float, float, float, float] = (
        0.12261, 0.00090, 0.01128, 0.0, 1.5707963, 0.0
    )
    camera_width: int = 2560
    camera_height: int = 1440
    camera_hfov_rad: float = 1.3962634
    gimbal_bottom_z_m: float = 0.01278
    gimbal_front_x_m: float = 0.14911
    prop_radius_m: float = 0.1524
    prop_z_m: float = 0.17418
    prop_y_m: float = 0.175
    has_ground_effect_plugin: bool = False
    has_ardupilot_plugin: bool = False
    ge_telemetry_topic: str = "/xb_drone/ground_effect/state"
    ge_rotor_radius_m: float = 0.1524
    rotor_joints: list[str] = field(default_factory=list)


def _parse_model_spec(model_dir: Path) -> ModelSpec | None:
    sdf_path = model_dir / "model.sdf"
    if not sdf_path.is_file():
        return None
    try:
        tree = ET.parse(sdf_path)
        root = tree.getroot()
    except Exception:
        return None

    model_el = root.find("model")
    if model_el is None:
        return None

    meta_path = model_dir / "model_meta.json"
    meta: dict[str, Any] = {}
    has_meta = False
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            has_meta = True
        except Exception:
            meta = {}

    model_name = model_el.attrib.get("name", model_dir.name)
    is_static = (model_el.findtext("static") or "").strip().lower() in ("1", "true")
    has_rotors = any(
        "rotor" in (j.attrib.get("name", "").lower()) for j in model_el.findall("joint")
    )
    has_cam = any(
        s.attrib.get("type", "").lower() == "camera" for s in model_el.findall(".//sensor")
    )

    role = str(meta.get("role", "")).lower().strip()
    if role not in ("drone", "dock"):
        role = "dock" if (is_static and not has_rotors and not has_cam) else "drone"

    spec = ModelSpec(
        name=model_dir.name,
        role=role,
        path=model_dir,
        sdf_path=sdf_path,
        display_name=str(meta.get("display_name") or model_name),
        description=str(meta.get("description") or ""),
        has_meta_json=has_meta,
    )

    if role == "dock":
        floor_z_candidates: list[float] = []
        slot_w_candidates: list[float] = []
        wing_angles: list[float] = []
        mu_wings: list[float] = []
        mu_floors: list[float] = []
        rests: list[float] = []
        max_y = 0.16
        max_z = 0.08
        segments: list[BoxSegmentYZ] = []

        for col in model_el.findall(".//collision"):
            cname = col.attrib.get("name", "")
            box_el = col.find("geometry/box/size")
            if box_el is None or not box_el.text:
                continue
            pose = _parse_floats(col.findtext("pose"), 6, 0.0)
            size = _parse_floats(box_el.text, 3, 0.0)
            p0, p1, ang = _compute_yz_box_segment(pose, size)
            max_y = max(max_y, abs(p0[0]), abs(p1[0]), abs(pose[1]) + 0.5 * size[1])
            max_z = max(max_z, p0[1], p1[1], pose[2] + 0.5 * size[2])

            mu_txt = col.findtext("surface/friction/ode/mu")
            mu_val = float(mu_txt) if mu_txt is not None else None
            e_txt = col.findtext("surface/bounce/restitution_coefficient")
            if e_txt is not None:
                rests.append(float(e_txt))

            cnl = cname.lower()
            if _is_floor_col(cname):
                kind = "floor"
                top_z = pose[2] + 0.5 * size[2]
                if "relief" not in cnl:
                    floor_z_candidates.append(top_z)
                    slot_w_candidates.append(size[1])
                if mu_val is not None:
                    mu_floors.append(mu_val)
            elif "wing" in cnl or "wall" in cnl or "knee" in cnl:
                kind = "wing"
                if "wing" in cnl and 5.0 <= ang <= 85.0:
                    wing_angles.append(ang)
                if mu_val is not None:
                    mu_wings.append(mu_val)
            elif "plate" in cnl or "deck" in cnl:
                kind = "deck"
            elif "leg" in cnl:
                kind = "leg"
            else:
                kind = "other"

            # Skip pure X-axis end flares from YZ cross section (they lie in front/rear)
            if "end_flare" not in cnl:
                segments.append(BoxSegmentYZ(name=cname, p0=p0, p1=p1, angle_deg=ang, kind=kind))

        spec.yz_segments = segments
        spec.dock_bbox_y_half_m = float(max_y)
        spec.dock_top_z_m = float(max_z)
        if floor_z_candidates:
            spec.floor_z_m = float(max(floor_z_candidates))
        if slot_w_candidates:
            spec.slot_width_m = float(max(slot_w_candidates))
        if wing_angles:
            spec.wing_angle_deg = float(sum(wing_angles) / len(wing_angles))
        if mu_wings:
            spec.mu_wing_default = float(sum(mu_wings) / len(mu_wings))
        if mu_floors:
            spec.mu_floor_default = float(sum(mu_floors) / len(mu_floors))
        if rests:
            spec.restitution_default = float(sum(rests) / len(rests))

        # Parse ArUco visual quads (or model_meta.json override)
        black_ratio = float(meta.get("aruco_black_ratio", 0.80))
        spec.aruco_black_ratio = black_ratio
        spec.aruco_dict = str(meta.get("aruco_dict", "DICT_ARUCO_MIP_36h12"))

        if isinstance(meta.get("aruco_tags"), dict) and meta["aruco_tags"]:
            for k, v in meta["aruco_tags"].items():
                tid = int(k)
                quad_m = float(v.get("quad_side_m", v["black_side_m"] / black_ratio))
                spec.aruco_tags[tid] = ArUcoTagSpec(
                    tag_id=tid,
                    name=str(v.get("name", f"TAG_{tid}")),
                    tier=str(v.get("tier", _infer_aruco_tier(tid, float(v["black_side_m"]), ""))),
                    center_xyz=tuple(float(x) for x in v["center_xyz"]),
                    black_side_m=float(v["black_side_m"]),
                    quad_side_m=quad_m,
                )
        else:
            for vis in model_el.findall(".//visual"):
                vname = vis.attrib.get("name", "")
                if "aruco" not in vname.lower() or "mount" in vname.lower():
                    continue
                tid = _parse_aruco_id(vname)
                if tid is None:
                    continue
                pose = _parse_floats(vis.findtext("pose"), 6, 0.0)
                scale_txt = vis.findtext("geometry/mesh/scale")
                scale = _parse_floats(scale_txt, 3, 1.0)[0]
                black_m = round(scale * black_ratio, 6)
                spec.aruco_tags[tid] = ArUcoTagSpec(
                    tag_id=tid,
                    name=vname.replace("aruco_", "").replace("_visual", "").upper(),
                    tier=_infer_aruco_tier(tid, black_m, vname),
                    center_xyz=(pose[0], pose[1], pose[2]),
                    black_side_m=black_m,
                    quad_side_m=scale,
                )

        # Apply explicit meta overrides if supplied
        for key in ("floor_z_m", "slot_width_m", "wing_angle_deg", "mu_wing_default", "mu_floor_default", "restitution_default"):
            if key in meta and meta[key] is not None:
                setattr(spec, key, float(meta[key]))

    else:
        # Drone parsing
        total_m = 0.0
        for link in model_el.findall("link"):
            m_txt = link.findtext("inertial/mass")
            if m_txt is not None:
                total_m += float(m_txt)
            if link.attrib.get("name") == "base_link":
                com = _parse_floats(link.findtext("inertial/pose"), 6, 0.0)
                spec.com_xyz_m = (com[0], com[1], com[2])
                for col in link.findall("collision"):
                    cn = col.attrib.get("name", "").lower()
                    if "fuselage_lower" in cn:
                        sz = _parse_floats(col.findtext("geometry/box/size"), 3, 0.0)
                        if sz[1] > 0:
                            spec.lower_width_m = sz[1]
                            spec.lower_height_m = sz[2]
                    elif "gimbal_camera" in cn:
                        gp = _parse_floats(col.findtext("pose"), 6, 0.0)
                        gs = _parse_floats(col.findtext("geometry/box/size"), 3, 0.0)
                        spec.gimbal_bottom_z_m = gp[2] - 0.5 * gs[2]
                        spec.gimbal_front_x_m = gp[0] + 0.5 * gs[0]
            cam_sensor = link.find("sensor[@type='camera']")
            if cam_sensor is not None:
                lpose = _parse_floats(link.findtext("pose"), 6, 0.0)
                spec.camera_pose_body = lpose
                topic = cam_sensor.findtext("topic")
                if topic:
                    spec.camera_topic = topic.strip()
                w = cam_sensor.findtext("camera/image/width")
                h = cam_sensor.findtext("camera/image/height")
                fov = cam_sensor.findtext("camera/horizontal_fov")
                if w:
                    spec.camera_width = int(float(w))
                if h:
                    spec.camera_height = int(float(h))
                if fov:
                    spec.camera_hfov_rad = float(fov)

        if total_m > 0:
            spec.total_mass_kg = round(total_m, 4)

        rotors = [
            j.attrib.get("name", "")
            for j in model_el.findall("joint")
            if j.attrib.get("type") == "revolute" and "rotor" in j.attrib.get("name", "").lower()
        ]
        spec.rotor_joints = sorted(rotors)

        for rlink in model_el.findall("link"):
            if "rotor_0" in rlink.attrib.get("name", "").lower():
                rp = _parse_floats(rlink.findtext("pose"), 6, 0.0)
                spec.prop_z_m = rp[2]
                spec.prop_y_m = abs(rp[1])
                rcyl = rlink.findtext("collision/geometry/cylinder/radius")
                if rcyl:
                    spec.prop_radius_m = float(rcyl)

        for pl in model_el.findall("plugin"):
            fn = (pl.attrib.get("filename") or "").lower()
            nm = (pl.attrib.get("name") or "").lower()
            if "rotorgroundeffect" in fn or "rotorgroundeffect" in nm:
                spec.has_ground_effect_plugin = True
                tt = pl.findtext("telemetry_topic")
                if tt:
                    spec.ge_telemetry_topic = tt.strip()
            if "ardupilot" in fn or "ardupilot" in nm:
                spec.has_ardupilot_plugin = True

        for key in ("total_mass_kg", "lower_width_m", "lower_height_m", "gimbal_bottom_z_m", "gimbal_front_x_m"):
            if key in meta and meta[key] is not None:
                setattr(spec, key, float(meta[key]))

    return spec


class ModelRegistry:
    """Discovers, queries, clones, and imports drone & dock model versions."""

    def __init__(self, models_dir: Path = MODELS_DIR) -> None:
        self.models_dir = Path(models_dir)
        self.drones: dict[str, ModelSpec] = {}
        self.docks: dict[str, ModelSpec] = {}
        self.refresh()

    def refresh(self) -> None:
        self.drones.clear()
        self.docks.clear()
        if not self.models_dir.is_dir():
            return
        for entry in sorted(self.models_dir.iterdir()):
            if not entry.is_dir() or entry.name.startswith("."):
                continue
            spec = _parse_model_spec(entry)
            if spec is None:
                continue
            if spec.role == "drone":
                self.drones[spec.name] = spec
            else:
                self.docks[spec.name] = spec

    def list_drones(self) -> list[str]:
        return sorted(self.drones.keys())

    def list_docks(self) -> list[str]:
        # Put optimal first when present
        keys = sorted(self.docks.keys())
        if "landing_dock_optimal" in keys:
            keys.remove("landing_dock_optimal")
            keys.insert(0, "landing_dock_optimal")
        return keys

    def write_meta_template(self, spec: ModelSpec, out_path: Path | None = None) -> Path:
        meta_path = out_path or (spec.path / "model_meta.json")
        if spec.role == "dock":
            data: dict[str, Any] = {
                "role": "dock",
                "display_name": spec.display_name,
                "description": spec.description or "Custom dock version",
                "floor_z_m": round(spec.floor_z_m, 5),
                "slot_width_m": round(spec.slot_width_m, 5),
                "wing_angle_deg": round(spec.wing_angle_deg, 2),
                "mu_wing_default": round(spec.mu_wing_default, 3),
                "mu_floor_default": round(spec.mu_floor_default, 3),
                "restitution_default": round(spec.restitution_default, 3),
                "aruco_dict": spec.aruco_dict,
                "aruco_black_ratio": spec.aruco_black_ratio,
                "aruco_tags": {
                    str(tid): {
                        "name": t.name,
                        "tier": t.tier,
                        "center_xyz": [round(x, 5) for x in t.center_xyz],
                        "black_side_m": round(t.black_side_m, 5),
                        "quad_side_m": round(t.quad_side_m, 5),
                    }
                    for tid, t in sorted(spec.aruco_tags.items())
                },
            }
        else:
            data = {
                "role": "drone",
                "display_name": spec.display_name,
                "description": spec.description or "Custom drone version",
                "total_mass_kg": round(spec.total_mass_kg, 4),
                "lower_width_m": round(spec.lower_width_m, 5),
                "lower_height_m": round(spec.lower_height_m, 5),
                "gimbal_bottom_z_m": round(spec.gimbal_bottom_z_m, 5),
                "gimbal_front_x_m": round(spec.gimbal_front_x_m, 5),
                "camera_topic": spec.camera_topic,
            }
        meta_path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
        return meta_path

    def _rewrite_model_uris(self, dst_dir: Path, old_name: str, new_name: str) -> None:
        sdf_p = dst_dir / "model.sdf"
        if sdf_p.is_file():
            txt = sdf_p.read_text(encoding="utf-8")
            txt = txt.replace(f"model://{old_name}/", f"model://{new_name}/")
            txt = re.sub(
                rf'(<model\s+name="){re.escape(old_name)}(")',
                rf"\1{new_name}\2",
                txt,
                count=1,
            )
            sdf_p.write_text(txt, encoding="utf-8")
        cfg_p = dst_dir / "model.config"
        if cfg_p.is_file():
            txt = cfg_p.read_text(encoding="utf-8")
            txt = re.sub(r"<name>.*?</name>", f"<name>{new_name}</name>", txt, count=1)
            cfg_p.write_text(txt, encoding="utf-8")

    def validate_sdf(self, sdf_path: Path) -> tuple[bool, str]:
        env = os.environ.copy()
        env.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
        env.pop("QT_QPA_FONTDIR", None)
        env["SDF_PATH"] = f"{self.models_dir}:{env.get('SDF_PATH', '')}"
        env["GZ_SIM_RESOURCE_PATH"] = f"{self.models_dir}:{env.get('GZ_SIM_RESOURCE_PATH', '')}"
        res = subprocess.run(["gz", "sdf", "-k", str(sdf_path)], capture_output=True, text=True, env=env, timeout=15)
        out = (res.stdout + "\n" + res.stderr).strip()
        ok = res.returncode == 0 and "Valid." in out and "Error" not in out
        return ok, out

    def clone_version(
        self,
        src_name: str,
        new_name: str,
        description: str = "",
        mass_scale: float | None = None,
        mu_wing_override: float | None = None,
        mu_floor_override: float | None = None,
    ) -> ModelSpec:
        new_name = re.sub(r"[^a-zA-Z0-9_\-]", "_", new_name.strip())
        if not new_name:
            raise ValueError("Tên version không được để trống.")
        dst_dir = self.models_dir / new_name
        if dst_dir.exists():
            raise FileExistsError(f"Thư mục model đã tồn tại: {dst_dir}")
        src_dir = self.models_dir / src_name
        if not src_dir.is_dir():
            raise FileNotFoundError(f"Không tìm thấy model nguồn: {src_dir}")

        shutil.copytree(src_dir, dst_dir)
        self._rewrite_model_uris(dst_dir, src_name, new_name)

        sdf_p = dst_dir / "model.sdf"
        if mass_scale is not None or mu_wing_override is not None or mu_floor_override is not None:
            tree = ET.parse(sdf_p)
            root = tree.getroot()
            model_el = root.find("model")
            if model_el is not None:
                if mass_scale is not None and mass_scale > 0:
                    for link in model_el.findall("link"):
                        m_el = link.find("inertial/mass")
                        if m_el is not None and m_el.text:
                            m_el.text = f"{float(m_el.text) * mass_scale:.5f}"
                        iner = link.find("inertial/inertia")
                        if iner is not None:
                            for tag in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
                                el = iner.find(tag)
                                if el is not None and el.text:
                                    el.text = f"{float(el.text) * mass_scale:.8f}"
                if mu_wing_override is not None or mu_floor_override is not None:
                    for col in model_el.findall(".//collision"):
                        cname = col.attrib.get("name", "")
                        target_mu = None
                        if mu_wing_override is not None and _is_wing_or_wall_col(cname):
                            target_mu = mu_wing_override
                        elif mu_floor_override is not None and _is_floor_col(cname):
                            target_mu = mu_floor_override
                        if target_mu is not None:
                            fr = col.find("surface/friction/ode")
                            if fr is not None:
                                for mt in ("mu", "mu2"):
                                    me = fr.find(mt)
                                    if me is not None:
                                        me.text = f"{target_mu:.3f}"
            tree.write(sdf_p, encoding="utf-8", xml_declaration=True)

        spec = _parse_model_spec(dst_dir)
        if spec is None:
            raise RuntimeError("Không thể parse model vừa tạo.")
        if description:
            spec.description = description
        self.write_meta_template(spec)
        self.refresh()
        return self.drones.get(new_name) or self.docks[new_name]

    def import_folder(self, src_dir: Path, new_name: str = "") -> ModelSpec:
        src_dir = Path(src_dir).resolve()
        if not (src_dir / "model.sdf").is_file():
            raise FileNotFoundError(f"Thư mục không chứa model.sdf: {src_dir}")
        name = re.sub(r"[^a-zA-Z0-9_\-]", "_", (new_name or src_dir.name).strip())
        dst_dir = self.models_dir / name
        if dst_dir.exists():
            raise FileExistsError(f"Thư mục model đã tồn tại: {dst_dir}")

        old_spec = _parse_model_spec(src_dir)
        old_name = src_dir.name
        if old_spec is not None:
            try:
                old_tree = ET.parse(src_dir / "model.sdf")
                old_m = old_tree.getroot().find("model")
                if old_m is not None and old_m.attrib.get("name"):
                    old_name = old_m.attrib["name"]
            except Exception:
                pass

        shutil.copytree(src_dir, dst_dir)
        if old_name != name:
            self._rewrite_model_uris(dst_dir, old_name, name)
        spec = _parse_model_spec(dst_dir)
        if spec is None:
            raise RuntimeError("Model import không hợp lệ.")
        if not (dst_dir / "model_meta.json").is_file():
            self.write_meta_template(spec)
        self.refresh()
        return self.drones.get(name) or self.docks[name]

#!/usr/bin/env python3
"""Registry for discovering, cloning, importing, and building C++/Qt landing controllers."""

from __future__ import annotations

import json
import re
import shutil
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

from .model_registry import SIM_ROOT

CPP_CORE_DIR = SIM_ROOT.parent / "precision_landing_core_cpp"
CONTROLLERS_DIR = CPP_CORE_DIR / "versions"


def _sanitize_name(raw: str) -> str:
    cleaned = re.sub(r"[^a-zA-Z0-9_-]+", "_", raw.strip()).strip("_")
    if not cleaned:
        raise ValueError("Tên version không hợp lệ (chỉ dùng chữ, số, _, -).")
    return cleaned


@dataclass
class ControllerSpec:
    name: str
    display_name: str
    description: str
    kind: str  # "cpp_cmake" | "executable" | "python"
    control_mode: str  # "precland_target" | "full_offboard"
    path: Path
    category: str = "custom"
    order: int = 50
    config_file: str = ""
    binary_rel: str = ""
    command: list[str] = field(default_factory=list)
    built: bool = False
    supports_hud_file: bool = False
    supports_hud_gz_topic: bool = False

    @property
    def executable_path(self) -> Path | None:
        if self.binary_rel:
            return self.path / self.binary_rel
        return None

    @property
    def rel_path_str(self) -> str:
        try:
            return str(self.path.relative_to(SIM_ROOT.parent))
        except ValueError:
            return str(self.path)

    @property
    def short_tag(self) -> str:
        if self.control_mode == "full_offboard":
            return "C++/Qt · MPC" if self.kind == "cpp_cmake" else f"{self.kind} · Offboard"
        if self.kind == "cpp_cmake":
            return "C++/Qt · PrecLand"
        return self.kind


def _parse_controller_meta(ctrl_dir: Path) -> ControllerSpec | None:
    meta_path = ctrl_dir / "controller_meta.json"
    if not meta_path.is_file():
        return None
    try:
        raw = json.loads(meta_path.read_text(encoding="utf-8"))
    except Exception:
        return None
    name = str(raw.get("name") or ctrl_dir.name)
    kind = str(raw.get("kind") or "cpp_cmake")
    binary_rel = str(raw.get("binary") or "")
    exe = (ctrl_dir / binary_rel) if binary_rel else None
    built = bool(exe is not None and exe.is_file())
    if kind == "python":
        cmd = [str(c) for c in (raw.get("command") or [])]
        built = bool(cmd)
    else:
        cmd = [str(exe)] if exe is not None else []
    return ControllerSpec(
        name=name,
        display_name=str(raw.get("display_name") or name),
        description=str(raw.get("description") or ""),
        kind=kind,
        control_mode=str(raw.get("control_mode") or "precland_target"),
        path=ctrl_dir,
        category=str(raw.get("category") or "custom"),
        order=int(raw.get("order", 50)),
        config_file=str(raw.get("config_file") or ""),
        binary_rel=binary_rel,
        command=cmd,
        built=built,
        supports_hud_file=bool(raw.get("supports_hud_file", False)),
        supports_hud_gz_topic=bool(raw.get("supports_hud_gz_topic", False)),
    )


class ControllerRegistry:
    """Discovers and manages pluggable landing controller versions for Tab 3."""

    def __init__(self, controllers_dir: Path = CONTROLLERS_DIR) -> None:
        self.controllers_dir = Path(controllers_dir)
        self.controllers: dict[str, ControllerSpec] = {}
        self.refresh()

    def refresh(self) -> None:
        self.controllers.clear()
        if not self.controllers_dir.is_dir():
            return
        for entry in sorted(self.controllers_dir.iterdir()):
            if not entry.is_dir() or entry.name.startswith("."):
                continue
            spec = _parse_controller_meta(entry)
            if spec is not None:
                self.controllers[spec.name] = spec

    def list_names(self) -> list[str]:
        return sorted(
            self.controllers.keys(),
            key=lambda k: (
                self.controllers[k].order,
                0 if self.controllers[k].control_mode == "full_offboard" else 1,
                k,
            ),
        )

    def get(self, name: str) -> ControllerSpec | None:
        return self.controllers.get(name)

    def clone_version(
        self,
        src_name: str,
        new_name: str,
        description: str = "",
        control_mode: str | None = None,
    ) -> ControllerSpec:
        src = self.controllers.get(src_name)
        if src is None:
            raise ValueError(f"Không tìm thấy controller gốc: {src_name}")
        clean = _sanitize_name(new_name)
        dst_dir = self.controllers_dir / clean
        if dst_dir.exists():
            raise FileExistsError(f"Version '{clean}' đã tồn tại tại {dst_dir}")

        shutil.copytree(
            src.path,
            dst_dir,
            ignore=shutil.ignore_patterns("build", "__pycache__", "*.o", "*.pyc"),
        )

        new_bin_name = f"xb_ctrl_{clean}"
        cmake_path = dst_dir / "CMakeLists.txt"
        old_bin_name = Path(src.binary_rel).name if src.binary_rel else f"xb_ctrl_{src.name}"
        if cmake_path.is_file() and old_bin_name:
            cmake_txt = cmake_path.read_text(encoding="utf-8")
            cmake_txt = cmake_txt.replace(old_bin_name, new_bin_name)
            cmake_txt = cmake_txt.replace("xb_mpc_v1_lib", f"xb_{clean}_lib")
            cmake_txt = cmake_txt.replace(f"{src.name}_lib", f"{clean}_lib")
            cmake_txt = cmake_txt.replace(src.name, clean)
            cmake_path.write_text(cmake_txt, encoding="utf-8")

        meta_path = dst_dir / "controller_meta.json"
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        meta["name"] = clean
        meta["display_name"] = f"C++/Qt {clean}"
        meta["category"] = "custom"
        meta["order"] = 30
        if description.strip():
            meta["description"] = description.strip()
        if control_mode:
            meta["control_mode"] = control_mode
        if src.kind == "cpp_cmake":
            meta["binary"] = f"build/{new_bin_name}"
        meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

        self.refresh()
        spec = self.controllers.get(clean)
        if spec is None:
            raise RuntimeError(f"Không đọc được controller_meta.json vừa tạo cho '{clean}'.")
        return spec

    def import_folder(
        self,
        src_dir: str | Path,
        new_name: str = "",
        kind: str = "cpp_cmake",
        control_mode: str = "precland_target",
        description: str = "",
        binary_rel: str = "",
    ) -> ControllerSpec:
        src_path = Path(src_dir).expanduser().resolve()
        if not src_path.is_dir():
            raise FileNotFoundError(f"Không tìm thấy thư mục: {src_path}")
        clean = _sanitize_name(new_name or src_path.name)
        dst_dir = self.controllers_dir / clean
        if dst_dir.exists():
            raise FileExistsError(f"Version '{clean}' đã tồn tại tại {dst_dir}")

        shutil.copytree(
            src_path,
            dst_dir,
            ignore=shutil.ignore_patterns("build", ".git", "__pycache__", "*.pyc"),
        )
        meta_path = dst_dir / "controller_meta.json"
        if not meta_path.is_file():
            default_bin = binary_rel.strip() or (f"build/xb_ctrl_{clean}" if kind == "cpp_cmake" else "")
            meta = {
                "name": clean,
                "display_name": f"{clean} ({kind})",
                "description": description.strip() or f"Imported from {src_path.name}",
                "kind": kind,
                "control_mode": control_mode,
                "binary": default_bin,
                "source_files": ["CMakeLists.txt"] if (dst_dir / "CMakeLists.txt").is_file() else [],
            }
            meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

        self.refresh()
        spec = self.controllers.get(clean)
        if spec is None:
            raise RuntimeError(f"Import thất bại: không parse được {meta_path}")
        return spec

    def build_version(self, spec: ControllerSpec, enable_gz_camera: bool = True) -> tuple[bool, str]:
        if spec.kind != "cpp_cmake":
            return True, f"Controller '{spec.name}' ({spec.kind}) không cần bước build CMake."
        cmake_file = spec.path / "CMakeLists.txt"
        if not cmake_file.is_file():
            return False, f"Không tìm thấy CMakeLists.txt trong {spec.path}"

        build_dir = spec.path / "build"
        gz_flag = "ON" if enable_gz_camera else "OFF"
        cfg_cmd = [
            "cmake",
            "-S", str(spec.path),
            "-B", str(build_dir),
            f"-DENABLE_GZ_CAMERA={gz_flag}",
            f"-DXB_CORE_ROOT={CPP_CORE_DIR}",
        ]
        bld_cmd = ["cmake", "--build", str(build_dir), "-j"]

        logs: list[str] = []
        for cmd in (cfg_cmd, bld_cmd):
            logs.append("$ " + " ".join(cmd))
            cp = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
            if cp.stdout:
                logs.append(cp.stdout.rstrip())
            if cp.stderr:
                logs.append(cp.stderr.rstrip())
            if cp.returncode != 0:
                return False, "\n".join(logs)

        self.refresh()
        updated = self.controllers.get(spec.name)
        if updated is not None and not updated.built:
            logs.append(f"Build hoàn tất nhưng chưa thấy binary tại: {updated.executable_path}")
            return False, "\n".join(logs)
        return True, "\n".join(logs)

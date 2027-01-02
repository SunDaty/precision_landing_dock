#!/usr/bin/env python3
"""Procedural Drone Skins & 3-Logo Decal Manager for the Verification GUI.

Applies skins (including Leopard / Da beo) and institutional logo decals
dynamically to temporary patched SDF models under ``/tmp/xb_gui_tab{1,2,3}/``
without ever modifying source CAD, ``models/*``, ``worlds/*``, or ``img/*``.

Logo placement:
  - Logo XB (``img/52022789-Photoroom.png``):
      placed on ``xb_drone`` right flank (-Y), left flank (+Y), and upper
      compute deck (+Z).
  - Logo DUT (``img/logo-bach-khoa-4-Photoroom.png``):
      placed inside the dock slot floor at ``X = +0.005 m`` (clear of ArUco).
  - Logo Khoa Cơ Khí (``img/logo-khoa-co-khi-dai-hoc-bach-khoa-da-nang-Photoroom.png``):
      tight-cropped to square and placed inside the dock slot floor at
      ``X = -0.105 m`` (clear of ArUco).
"""

from __future__ import annotations

import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from .model_registry import MODELS_DIR, ModelSpec

REPO_ROOT = Path(__file__).resolve().parents[3]
IMG_DIR = REPO_ROOT / "img"
LOGO_XB_PATH = IMG_DIR / "52022789-Photoroom.png"
LOGO_DUT_PATH = IMG_DIR / "logo-bach-khoa-4-Photoroom.png"
LOGO_MECH_PATH = IMG_DIR / "logo-khoa-co-khi-dai-hoc-bach-khoa-da-nang-Photoroom.png"

SKIN_CACHE_DIR = Path("/tmp/xb_gui_skins")
TEX_DIR = SKIN_CACHE_DIR / "textures"
LOGO_DIR = SKIN_CACHE_DIR / "logos"
MESH_DIR = SKIN_CACHE_DIR / "meshes"

SKIN_PRESETS: list[tuple[str, str]] = [
    ("default", "Mặc định (Gốc)"),
    ("leopard", "Da beo (Leopard)"),
    ("carbon", "Carbon đen (Twill)"),
    ("camo", "Camo quân sự (Woodland)"),
    ("xb_white_teal", "Trắng – Xanh XB"),
    ("racing_red", "Đỏ – Đen Racing"),
]

_VALID_SKIN_IDS = {sid for sid, _ in SKIN_PRESETS}


def _material_spec(
    ambient: tuple[float, float, float],
    diffuse: tuple[float, float, float],
    specular: tuple[float, float, float],
    metalness: float,
    roughness: float,
) -> dict[str, Any]:
    return {
        "ambient": ambient,
        "diffuse": diffuse,
        "specular": specular,
        "metalness": metalness,
        "roughness": roughness,
    }


_SKIN_MATERIALS: dict[str, dict[str, Any]] = {
    "leopard": {
        "tile_m": 0.16,
        "fuselage": _material_spec((0.86, 0.86, 0.86), (1.0, 1.0, 1.0), (0.10, 0.10, 0.10), 0.05, 0.72),
        "sliders_visual": _material_spec((0.26, 0.18, 0.08), (0.36, 0.25, 0.12), (0.50, 0.38, 0.20), 0.55, 0.42),
        "motors_visual": _material_spec((0.54, 0.38, 0.12), (0.72, 0.52, 0.18), (0.85, 0.68, 0.35), 0.75, 0.30),
        "gimbal_visual": _material_spec((0.08, 0.07, 0.06), (0.12, 0.11, 0.10), (0.25, 0.23, 0.20), 0.35, 0.48),
        "gps_visual": _material_spec((0.08, 0.07, 0.06), (0.12, 0.11, 0.10), (0.15, 0.14, 0.13), 0.12, 0.78),
    },
    "carbon": {
        "tile_m": 0.12,
        "fuselage": _material_spec((0.80, 0.80, 0.80), (1.0, 1.0, 1.0), (0.32, 0.32, 0.34), 0.25, 0.38),
        "sliders_visual": _material_spec((0.30, 0.32, 0.35), (0.42, 0.45, 0.49), (0.65, 0.68, 0.72), 0.68, 0.35),
        "motors_visual": _material_spec((0.60, 0.10, 0.09), (0.78, 0.14, 0.12), (0.86, 0.40, 0.38), 0.72, 0.30),
        "gimbal_visual": _material_spec((0.08, 0.09, 0.10), (0.14, 0.15, 0.17), (0.30, 0.32, 0.35), 0.40, 0.44),
        "gps_visual": _material_spec((0.06, 0.07, 0.08), (0.10, 0.11, 0.13), (0.16, 0.16, 0.18), 0.15, 0.76),
    },
    "camo": {
        "tile_m": 0.22,
        "fuselage": _material_spec((0.84, 0.84, 0.84), (1.0, 1.0, 1.0), (0.06, 0.06, 0.06), 0.05, 0.78),
        "sliders_visual": _material_spec((0.18, 0.22, 0.14), (0.26, 0.30, 0.20), (0.22, 0.24, 0.18), 0.18, 0.68),
        "motors_visual": _material_spec((0.20, 0.18, 0.14), (0.28, 0.26, 0.20), (0.32, 0.30, 0.24), 0.45, 0.55),
        "gimbal_visual": _material_spec((0.10, 0.11, 0.09), (0.16, 0.17, 0.14), (0.20, 0.20, 0.18), 0.20, 0.65),
        "gps_visual": _material_spec((0.09, 0.10, 0.08), (0.14, 0.15, 0.12), (0.15, 0.15, 0.13), 0.10, 0.82),
    },
    "xb_white_teal": {
        "tile_m": 0.20,
        "fuselage": _material_spec((0.88, 0.88, 0.88), (1.0, 1.0, 1.0), (0.28, 0.30, 0.32), 0.12, 0.40),
        "sliders_visual": _material_spec((0.07, 0.32, 0.38), (0.10, 0.44, 0.50), (0.45, 0.68, 0.74), 0.50, 0.36),
        "motors_visual": _material_spec((0.07, 0.32, 0.38), (0.10, 0.44, 0.50), (0.55, 0.75, 0.80), 0.68, 0.30),
        "gimbal_visual": _material_spec((0.14, 0.16, 0.18), (0.20, 0.23, 0.26), (0.35, 0.38, 0.42), 0.35, 0.45),
        "gps_visual": _material_spec((0.10, 0.12, 0.14), (0.16, 0.18, 0.20), (0.20, 0.22, 0.24), 0.15, 0.72),
    },
    "racing_red": {
        "tile_m": 0.20,
        "fuselage": _material_spec((0.84, 0.84, 0.84), (1.0, 1.0, 1.0), (0.35, 0.35, 0.35), 0.22, 0.36),
        "sliders_visual": _material_spec((0.62, 0.10, 0.08), (0.82, 0.14, 0.12), (0.90, 0.42, 0.40), 0.55, 0.32),
        "motors_visual": _material_spec((0.62, 0.10, 0.08), (0.82, 0.14, 0.12), (0.92, 0.46, 0.42), 0.72, 0.28),
        "gimbal_visual": _material_spec((0.08, 0.08, 0.09), (0.13, 0.13, 0.15), (0.32, 0.32, 0.34), 0.42, 0.42),
        "gps_visual": _material_spec((0.07, 0.07, 0.08), (0.11, 0.11, 0.13), (0.18, 0.18, 0.20), 0.15, 0.74),
    },
}


# =============================================================================
# Procedural Seamless 1024x1024 Skin Textures
# =============================================================================

def _draw_wrapped_ellipse(
    canvas: np.ndarray,
    cx: float,
    cy: float,
    rx: float,
    ry: float,
    angle_deg: float,
    color: tuple[int, int, int],
) -> None:
    h, w = canvas.shape[:2]
    ax = (max(1, int(round(rx))), max(1, int(round(ry))))
    for ox in (-w, 0, w):
        for oy in (-h, 0, h):
            px = int(round(cx + ox))
            py = int(round(cy + oy))
            if -max(ax) - 4 <= px <= w + max(ax) + 4 and -max(ax) - 4 <= py <= h + max(ax) + 4:
                cv2.ellipse(canvas, (px, py), ax, angle_deg, 0, 360, color, -1, lineType=cv2.LINE_AA)


def _blur_wrap(img: np.ndarray, ksize: tuple[int, int], sigma: float = 0.0) -> np.ndarray:
    """Separable GaussianBlur with exact toroidal wrap padding."""
    px = ksize[0] // 2 + 1
    py = ksize[1] // 2 + 1
    if img.ndim == 2:
        padded = np.pad(img, ((py, py), (px, px)), mode="wrap")
    else:
        padded = np.pad(img, ((py, py), (px, px), (0, 0)), mode="wrap")
    blurred = cv2.GaussianBlur(padded, ksize, sigma)
    return blurred[py : py + img.shape[0], px : px + img.shape[1]]


def _generate_leopard_texture(out_path: Path, size: int = 1024) -> Path:
    """Warm golden-ochre leopard fur with realistic organic C-shaped rosettes (seamless)."""
    rng = np.random.default_rng(202607)

    # Seamless low-frequency fur shading variation (periodic in [0, 2*pi))
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    tx = 2.0 * math.pi * xx / size
    ty = 2.0 * math.pi * yy / size
    shade = (
        0.55 * np.sin(tx * 2.0 + 0.4) * np.cos(ty * 2.0 - 0.7)
        + 0.35 * np.sin(tx * 3.0 - ty * 2.0 + 1.2)
        + 0.20 * np.cos(tx * 5.0 + ty * 4.0)
    )
    base_bgr = np.empty((size, size, 3), dtype=np.float32)
    base_bgr[:, :, 0] = 86.0 + 10.0 * shade   # B
    base_bgr[:, :, 1] = 170.0 + 14.0 * shade  # G
    base_bgr[:, :, 2] = 222.0 + 12.0 * shade  # R

    # Fine directional fur-strand grain (wrapped)
    grain = rng.normal(0.0, 14.0, (size, size)).astype(np.float32)
    grain = _blur_wrap(grain, (9, 3), 0)
    base_bgr += grain[:, :, None]
    canvas = np.clip(base_bgr, 0, 255).astype(np.uint8)

    # Organic leopard rosettes with Poisson-like min-spacing so spots stay well-balanced
    centers: list[tuple[float, float, float]] = []
    attempts = 0
    target_rosettes = 102
    while len(centers) < target_rosettes and attempts < 4000:
        attempts += 1
        cx = float(rng.uniform(0.0, size))
        cy = float(rng.uniform(0.0, size))
        rad = float(rng.uniform(30.0, 50.0))
        ok = True
        for ox, oy, orad in centers:
            dx = abs(cx - ox)
            dy = abs(cy - oy)
            dx = min(dx, size - dx)
            dy = min(dy, size - dy)
            if math.hypot(dx, dy) < (rad + orad) * 0.92:
                ok = False
                break
        if ok:
            centers.append((cx, cy, rad))

    inner_tawny = (46, 120, 182)
    dark_ring = (18, 22, 30)
    dark_edge = (28, 34, 46)

    for cx, cy, rad in centers:
        base_ang = float(rng.uniform(0.0, 360.0))
        # Warm amber-brown inner patch
        _draw_wrapped_ellipse(
            canvas, cx, cy, rad * 0.68, rad * 0.54, base_ang, inner_tawny
        )
        # 3–5 dark irregular petals forming a broken C/O rosette ring
        n_petals = int(rng.integers(3, 6))
        start_theta = float(rng.uniform(0.0, 2.0 * math.pi))
        step = (2.0 * math.pi) / n_petals
        for k in range(n_petals):
            th = start_theta + k * step + float(rng.uniform(-0.22, 0.22))
            px = cx + math.cos(th) * rad * float(rng.uniform(0.62, 0.78))
            py = cy + math.sin(th) * rad * float(rng.uniform(0.58, 0.76))
            prx = rad * float(rng.uniform(0.24, 0.36))
            pry = rad * float(rng.uniform(0.38, 0.56))
            pang = math.degrees(th) + float(rng.uniform(-18.0, 18.0))
            _draw_wrapped_ellipse(canvas, px, py, prx * 1.12, pry * 1.12, pang, dark_edge)
            _draw_wrapped_ellipse(canvas, px, py, prx, pry, pang, dark_ring)

    # Scatter smaller solid dark spots in open gaps
    for _ in range(72):
        cx = float(rng.uniform(0.0, size))
        cy = float(rng.uniform(0.0, size))
        too_close = False
        for ox, oy, orad in centers:
            dx = abs(cx - ox)
            dy = abs(cy - oy)
            dx = min(dx, size - dx)
            dy = min(dy, size - dy)
            if math.hypot(dx, dy) < orad * 1.05:
                too_close = True
                break
        if too_close:
            continue
        sx = float(rng.uniform(8.0, 16.0))
        sy = float(rng.uniform(6.0, 13.0))
        ang = float(rng.uniform(0.0, 360.0))
        _draw_wrapped_ellipse(canvas, cx, cy, sx, sy, ang, dark_ring)

    # Slight soft fur blend + subtle strand re-grain
    canvas = _blur_wrap(canvas, (3, 3), 0.7)
    micro = rng.normal(0.0, 4.0, (size, size)).astype(np.float32)
    micro = _blur_wrap(micro, (5, 1), 0)
    canvas = np.clip(canvas.astype(np.float32) + micro[:, :, None], 0, 255).astype(np.uint8)
    cv2.imwrite(str(out_path), canvas)
    return out_path


def _generate_carbon_texture(out_path: Path, size: int = 1024) -> Path:
    """2x2 twill woven carbon fiber pattern (seamless)."""
    cell = 16  # 64 cells per 1024 px -> crisp twill weave
    yy, xx = np.mgrid[0:size, 0:size]
    gx = xx // cell
    gy = yy // cell
    lx = (xx % cell).astype(np.float32) / cell
    ly = (yy % cell).astype(np.float32) / cell

    # 2x2 twill mask
    diag = (gx + gy) % 4
    warp = diag < 2

    # Rounded tow shading profile + fine fiber lines
    warp_shade = 0.52 + 0.48 * np.sin(math.pi * lx) + 0.08 * np.sin(24.0 * math.pi * ly)
    weft_shade = 0.48 + 0.48 * np.sin(math.pi * ly) + 0.08 * np.sin(24.0 * math.pi * lx)

    val = np.where(warp, 22.0 + 36.0 * warp_shade, 14.0 + 26.0 * weft_shade)
    val = np.clip(val, 10, 92).astype(np.uint8)
    canvas = np.empty((size, size, 3), dtype=np.uint8)
    canvas[:, :, 0] = np.clip(val.astype(np.int16) + 5, 0, 255).astype(np.uint8)
    canvas[:, :, 1] = val
    canvas[:, :, 2] = np.clip(val.astype(np.int16) - 2, 0, 255).astype(np.uint8)
    cv2.imwrite(str(out_path), canvas)
    return out_path


def _toroidal_field(rng: np.random.Generator, size: int, sigma: float) -> np.ndarray:
    grid = rng.normal(0.0, 1.0, (size, size)).astype(np.float32)
    f = np.fft.rfft2(grid)
    ky = np.fft.fftfreq(size)[:, None].astype(np.float32)
    kx = np.fft.rfftfreq(size)[None, :].astype(np.float32)
    k2 = kx * kx + ky * ky
    filt = np.exp(-2.0 * (math.pi ** 2) * (sigma ** 2) * k2)
    out = np.fft.irfft2(f * filt, s=(size, size)).astype(np.float32)
    out = (out - out.mean()) / (out.std() + 1e-6)
    return out


def _generate_camo_texture(out_path: Path, size: int = 1024) -> Path:
    """Seamless 4-tone woodland military camouflage."""
    rng = np.random.default_rng(77123)
    f1 = _toroidal_field(rng, size, sigma=48.0)
    f2 = _toroidal_field(rng, size, sigma=30.0)
    f3 = _toroidal_field(rng, size, sigma=22.0)

    # BGR tones: olive drab, forest green, earth tan, charcoal
    canvas = np.full((size, size, 3), (66, 100, 91), dtype=np.uint8)   # olive drab #5b6442
    canvas[f1 > 0.35] = (41, 66, 49)                                   # forest green #314229
    canvas[f2 > 0.52] = (107, 141, 156)                                # earth tan #9c8d6b
    canvas[f3 > 0.78] = (36, 41, 37)                                   # charcoal #252924

    grain = rng.normal(0.0, 4.0, (size, size)).astype(np.float32)
    canvas = np.clip(canvas.astype(np.float32) + grain[:, :, None], 0, 255).astype(np.uint8)
    cv2.imwrite(str(out_path), canvas)
    return out_path


def _generate_xb_white_teal_texture(out_path: Path, size: int = 1024) -> Path:
    """Pearl-white body with subtle panel lines & XB-teal geometric stripes."""
    canvas = np.full((size, size, 3), (244, 242, 240), dtype=np.uint8)  # pearl white
    teal = (124, 110, 25)       # #196e7c in BGR
    dark_teal = (86, 74, 16)
    slate = (212, 208, 202)

    # Diagonal chevron stripes (seamless by drawing period = size)
    for offset in range(-size, size * 2, 512):
        pts1 = np.array([
            [offset, 0], [offset + 96, 0], [offset + 96 + size, size], [offset + size, size]
        ], dtype=np.int32)
        cv2.fillPoly(canvas, [pts1], teal, lineType=cv2.LINE_AA)
        pts2 = np.array([
            [offset + 124, 0], [offset + 150, 0], [offset + 150 + size, size], [offset + 124 + size, size]
        ], dtype=np.int32)
        cv2.fillPoly(canvas, [pts2], dark_teal, lineType=cv2.LINE_AA)

    # Subtle technical grid panel lines
    for p in range(0, size, 256):
        cv2.line(canvas, (p, 0), (p, size), slate, 2)
        cv2.line(canvas, (0, p), (size, p), slate, 2)

    cv2.imwrite(str(out_path), canvas)
    return out_path


def _generate_racing_red_texture(out_path: Path, size: int = 1024) -> Path:
    """Matte carbon-black with crimson & white racing chevrons."""
    canvas = np.full((size, size, 3), (32, 28, 26), dtype=np.uint8)  # #1a1c20
    crimson = (36, 31, 204)  # #cc1f24 in BGR
    white = (238, 238, 240)
    dark_line = (48, 44, 42)

    for p in range(0, size, 128):
        cv2.line(canvas, (p, 0), (p, size), dark_line, 2)
        cv2.line(canvas, (0, p), (size, p), dark_line, 2)

    for offset in range(-size, size * 2, 512):
        pts_r = np.array([
            [offset, 0], [offset + 115, 0], [offset + 115 + size, size], [offset + size, size]
        ], dtype=np.int32)
        cv2.fillPoly(canvas, [pts_r], crimson, lineType=cv2.LINE_AA)
        pts_w = np.array([
            [offset + 135, 0], [offset + 162, 0], [offset + 162 + size, size], [offset + 135 + size, size]
        ], dtype=np.int32)
        cv2.fillPoly(canvas, [pts_w], white, lineType=cv2.LINE_AA)

    cv2.imwrite(str(out_path), canvas)
    return out_path


def ensure_skin_texture(skin_id: str) -> Path:
    TEX_DIR.mkdir(parents=True, exist_ok=True)
    out_path = TEX_DIR / f"skin_{skin_id}.png"
    if out_path.is_file():
        return out_path
    if skin_id == "leopard":
        return _generate_leopard_texture(out_path)
    if skin_id == "carbon":
        return _generate_carbon_texture(out_path)
    if skin_id == "camo":
        return _generate_camo_texture(out_path)
    if skin_id == "xb_white_teal":
        return _generate_xb_white_teal_texture(out_path)
    if skin_id == "racing_red":
        return _generate_racing_red_texture(out_path)
    raise ValueError(f"Unsupported skin_id: {skin_id}")


# =============================================================================
# Logo Decal Texture Preparation (Opaque RGB — Zero Black Alpha Artifacts)
# =============================================================================

def _rounded_rect_mask(h: int, w: int, margin: int, radius: int) -> np.ndarray:
    mask = np.zeros((h, w), dtype=np.uint8)
    x0, y0 = margin, margin
    x1, y1 = w - 1 - margin, h - 1 - margin
    r = max(1, min(radius, (x1 - x0) // 2, (y1 - y0) // 2))
    cv2.rectangle(mask, (x0 + r, y0), (x1 - r, y1), 255, -1)
    cv2.rectangle(mask, (x0, y0 + r), (x1, y1 - r), 255, -1)
    for cx, cy in ((x0 + r, y0 + r), (x1 - r, y0 + r), (x0 + r, y1 - r), (x1 - r, y1 - r)):
        cv2.circle(mask, (cx, cy), r, 255, -1, lineType=cv2.LINE_AA)
    return mask


def _prepare_logo_texture(
    src_path: Path,
    dst_path: Path,
    out_w: int,
    out_h: int,
    bg_bgr: tuple[int, int, int],
    border_bgr: tuple[int, int, int],
    outer_bgr: tuple[int, int, int],
    pad_frac: float = 0.08,
    margin_px: int = 8,
    radius_px: int = 26,
    border_px: int = 4,
) -> Path:
    if dst_path.is_file() and dst_path.stat().st_mtime >= src_path.stat().st_mtime:
        return dst_path
    dst_path.parent.mkdir(parents=True, exist_ok=True)
    raw = cv2.imread(str(src_path), cv2.IMREAD_UNCHANGED)
    if raw is None:
        raise FileNotFoundError(f"Could not read logo image: {src_path}")

    if raw.ndim == 3 and raw.shape[2] == 4:
        alpha = raw[:, :, 3]
        ys, xs = np.where(alpha > 15)
        if len(xs) > 0:
            crop = raw[ys.min() : ys.max() + 1, xs.min() : xs.max() + 1]
        else:
            crop = raw
    else:
        crop = raw

    ch, cw = crop.shape[:2]
    max_w = max(8, int(round(out_w * (1.0 - 2.0 * pad_frac))))
    max_h = max(8, int(round(out_h * (1.0 - 2.0 * pad_frac))))
    scale = min(max_w / cw, max_h / ch)
    nw = max(1, int(round(cw * scale)))
    nh = max(1, int(round(ch * scale)))
    resized = cv2.resize(crop, (nw, nh), interpolation=cv2.INTER_AREA)

    # Rounded badge card over outer_bgr (soft gray or matching trim — never black square border)
    canvas = np.full((out_h, out_w, 3), outer_bgr, dtype=np.uint8)
    outer_mask = _rounded_rect_mask(out_h, out_w, margin_px, radius_px)
    canvas[outer_mask > 127] = border_bgr
    inner_mask = _rounded_rect_mask(out_h, out_w, margin_px + border_px, max(4, radius_px - border_px))
    canvas[inner_mask > 127] = bg_bgr

    ox = (out_w - nw) // 2
    oy = (out_h - nh) // 2
    roi = canvas[oy : oy + nh, ox : ox + nw].astype(np.float32)
    if resized.ndim == 3 and resized.shape[2] == 4:
        a = resized[:, :, 3:4].astype(np.float32) / 255.0
        rgb = resized[:, :, :3].astype(np.float32)
        blended = rgb * a + roi * (1.0 - a)
    else:
        blended = resized[:, :, :3].astype(np.float32)
    canvas[oy : oy + nh, ox : ox + nw] = np.clip(blended, 0, 255).astype(np.uint8)

    cv2.imwrite(str(dst_path), canvas)
    return dst_path


def ensure_logo_textures() -> dict[str, Path]:
    LOGO_DIR.mkdir(parents=True, exist_ok=True)
    out: dict[str, Path] = {}
    if LOGO_XB_PATH.is_file():
        out["xb"] = _prepare_logo_texture(
            LOGO_XB_PATH,
            LOGO_DIR / "logo_xb_decal.png",
            out_w=512,
            out_h=256,
            bg_bgr=(250, 248, 246),
            border_bgr=(124, 110, 25),   # XB teal #196e7c
            outer_bgr=(44, 46, 50),
            pad_frac=0.09,
            margin_px=4,
            radius_px=28,
            border_px=6,
        )
    if LOGO_DUT_PATH.is_file():
        out["dut"] = _prepare_logo_texture(
            LOGO_DUT_PATH,
            LOGO_DIR / "logo_dut_decal.png",
            out_w=512,
            out_h=512,
            bg_bgr=(249, 246, 244),
            border_bgr=(202, 198, 194),  # soft neutral trim (never black ArUco border!)
            outer_bgr=(186, 180, 175),   # matches landing_dock_optimal slot floor gray
            pad_frac=0.07,
            margin_px=6,
            radius_px=42,
            border_px=4,
        )
    if LOGO_MECH_PATH.is_file():
        # Raw Khoa Cơ Khí PNG has "KHOA CƠ KHÍ" on the left and gear on the right;
        # rotate 90 deg CCW so text sits upright on top with blue gear on bottom.
        mech_rot = LOGO_DIR / "_mech_upright_src.png"
        if not mech_rot.is_file() or mech_rot.stat().st_mtime < LOGO_MECH_PATH.stat().st_mtime:
            raw_m = cv2.imread(str(LOGO_MECH_PATH), cv2.IMREAD_UNCHANGED)
            if raw_m is not None:
                cv2.imwrite(str(mech_rot), cv2.rotate(raw_m, cv2.ROTATE_90_CLOCKWISE))
        src_m = mech_rot if mech_rot.is_file() else LOGO_MECH_PATH
        out["mech"] = _prepare_logo_texture(
            src_m,
            LOGO_DIR / "logo_mech_decal.png",
            out_w=512,
            out_h=512,
            bg_bgr=(249, 246, 244),
            border_bgr=(202, 198, 194),
            outer_bgr=(186, 180, 175),
            pad_frac=0.07,
            margin_px=6,
            radius_px=42,
            border_px=4,
        )
    return out


# =============================================================================
# UV-Mapped Mesh Conversion (Binary STL -> Triplanar OBJ) & Decal Quads
# =============================================================================

def ensure_uv_obj_from_stl(stl_path: Path, tile_m: float = 0.16) -> Path:
    """Convert binary STL to a triplanar box-UV mapped OBJ (cached under /tmp/xb_gui_skins/meshes/)."""
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    tile_tag = int(round(tile_m * 1000))
    out_path = MESH_DIR / f"{stl_path.stem}_uv_{tile_tag}mm.obj"
    if out_path.is_file() and out_path.stat().st_mtime >= stl_path.stat().st_mtime:
        return out_path

    with stl_path.open("rb") as f:
        header = f.read(80)
        n_tris = struct.unpack("<I", f.read(4))[0]
        dt = np.dtype([("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("a", "<u2")])
        raw = f.read(n_tris * dt.itemsize)
        if len(raw) < n_tris * dt.itemsize:
            raise RuntimeError(f"Truncated binary STL ({len(header)}B header): {stl_path}")
        arr = np.frombuffer(raw, dtype=dt)

    verts = arr["v"].astype(np.float32)  # (N, 3, 3)
    e1 = verts[:, 1] - verts[:, 0]
    e2 = verts[:, 2] - verts[:, 0]
    cr = np.cross(e1, e2)
    norms_len = np.linalg.norm(cr, axis=1, keepdims=True)
    gn = np.where(norms_len > 1e-12, cr / np.maximum(norms_len, 1e-12), np.array([[0.0, 0.0, 1.0]], dtype=np.float32))

    # Triplanar dominant axis per triangle (0=X, 1=Y, 2=Z)
    dom = np.argmax(np.abs(gn), axis=1)  # (N,)
    inv_t = 1.0 / float(tile_m)
    uvs = np.empty((n_tris, 3, 2), dtype=np.float32)
    m_z = dom == 2
    m_y = dom == 1
    m_x = dom == 0
    if np.any(m_z):
        uvs[m_z, :, 0] = verts[m_z, :, 0] * inv_t
        uvs[m_z, :, 1] = verts[m_z, :, 1] * inv_t
    if np.any(m_y):
        uvs[m_y, :, 0] = verts[m_y, :, 0] * inv_t
        uvs[m_y, :, 1] = verts[m_y, :, 2] * inv_t
    if np.any(m_x):
        uvs[m_x, :, 0] = verts[m_x, :, 1] * inv_t
        uvs[m_x, :, 1] = verts[m_x, :, 2] * inv_t

    v_flat = verts.reshape(-1, 3)
    vt_flat = uvs.reshape(-1, 2)
    idx = np.arange(1, n_tris * 3 + 1, dtype=np.int32).reshape(n_tris, 3)
    n_idx = np.repeat(np.arange(1, n_tris + 1, dtype=np.int32)[:, None], 3, axis=1)

    with out_path.open("w", encoding="ascii") as out:
        out.write(f"# Triplanar UV-mapped OBJ from {stl_path.name} (tile={tile_m:.3f} m)\n")
        out.write(f"o {stl_path.stem}\n")
        # Fast chunked formatting via numpy
        np.savetxt(out, v_flat, fmt="v %.5f %.5f %.5f")
        np.savetxt(out, vt_flat, fmt="vt %.4f %.4f")
        np.savetxt(out, gn, fmt="vn %.4f %.4f %.4f")
        face_arr = np.column_stack([
            idx[:, 0], idx[:, 0], n_idx[:, 0],
            idx[:, 1], idx[:, 1], n_idx[:, 1],
            idx[:, 2], idx[:, 2], n_idx[:, 2],
        ])
        np.savetxt(out, face_arr, fmt="f %d/%d/%d %d/%d/%d %d/%d/%d")
    return out_path


def ensure_decal_quads() -> dict[str, Path]:
    """Write unit 1x1 oriented decal quad OBJs (cached under /tmp/xb_gui_skins/meshes/)."""
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    specs = {
        # Dock floor logo quad: matches aruco_quad_1x1.obj (image top -> +X, image right -> -Y, normal +Z)
        "top_dock": """# Unit 1x1 dock slot decal quad (normal +Z; image top -> +X, image right -> -Y)
o quad_top_dock
v  0.5  0.5  0.0
v -0.5  0.5  0.0
v -0.5 -0.5  0.0
v  0.5 -0.5  0.0
vt 0.0 1.0
vt 0.0 0.0
vt 1.0 0.0
vt 1.0 1.0
vn 0.0 0.0 1.0
f 1/1/1 2/2/1 3/3/1
f 1/1/1 3/3/1 4/4/1
""",
        # Drone top deck wide quad: normal +Z; image left -> -X, image right -> +X, image top -> +Y
        "top_xwide": """# Unit 1x1 drone top decal quad (normal +Z; reads L->R from -Y camera)
o quad_top_xwide
v -0.5  0.5  0.0
v -0.5 -0.5  0.0
v  0.5 -0.5  0.0
v  0.5  0.5  0.0
vt 0.0 1.0
vt 0.0 0.0
vt 1.0 0.0
vt 1.0 1.0
vn 0.0 0.0 1.0
f 1/1/1 2/2/1 3/3/1
f 1/1/1 3/3/1 4/4/1
""",
        # Drone right flank (-Y normal): viewer at -Y looking +Y -> left=-X, right=+X, top=+Z
        "side_neg_y": """# Unit 1x1 drone right flank decal quad (normal -Y)
o quad_side_neg_y
v -0.5  0.0  0.5
v -0.5  0.0 -0.5
v  0.5  0.0 -0.5
v  0.5  0.0  0.5
vt 0.0 1.0
vt 0.0 0.0
vt 1.0 0.0
vt 1.0 1.0
vn 0.0 -1.0 0.0
f 1/1/1 2/2/1 3/3/1
f 1/1/1 3/3/1 4/4/1
""",
        # Drone left flank (+Y normal): viewer at +Y looking -Y -> left=+X, right=-X, top=+Z
        "side_pos_y": """# Unit 1x1 drone left flank decal quad (normal +Y)
o quad_side_pos_y
v  0.5  0.0  0.5
v  0.5  0.0 -0.5
v -0.5  0.0 -0.5
v -0.5  0.0  0.5
vt 0.0 1.0
vt 0.0 0.0
vt 1.0 0.0
vt 1.0 1.0
vn 0.0 1.0 0.0
f 1/1/1 2/2/1 3/3/1
f 1/1/1 3/3/1 4/4/1
""",
    }
    paths: dict[str, Path] = {}
    for key, content in specs.items():
        p = MESH_DIR / f"quad_{key}.obj"
        if not p.is_file():
            p.write_text(content, encoding="ascii")
        paths[key] = p
    return paths


# =============================================================================
# SDF XML Patching Helpers
# =============================================================================

def _resolve_model_uri(uri: str, model_spec: ModelSpec) -> Path | None:
    if uri.startswith("file://"):
        p = Path(uri[7:])
        return p if p.is_file() else None
    if uri.startswith("model://"):
        rel = uri[len("model://") :]
        p = MODELS_DIR / rel
        if p.is_file():
            return p
        parts = rel.split("/", 1)
        if len(parts) == 2:
            p2 = model_spec.path / parts[1]
            if p2.is_file():
                return p2
    return None


def _replace_material_solid(vis_el: ET.Element, spec: dict[str, Any]) -> None:
    old = vis_el.find("material")
    if old is not None:
        vis_el.remove(old)
    mat = ET.SubElement(vis_el, "material")
    a = spec["ambient"]
    d = spec["diffuse"]
    s = spec["specular"]
    ET.SubElement(mat, "ambient").text = f"{a[0]:.2f} {a[1]:.2f} {a[2]:.2f} 1"
    ET.SubElement(mat, "diffuse").text = f"{d[0]:.2f} {d[1]:.2f} {d[2]:.2f} 1"
    ET.SubElement(mat, "specular").text = f"{s[0]:.2f} {s[1]:.2f} {s[2]:.2f} 1"
    pbr = ET.SubElement(mat, "pbr")
    metal = ET.SubElement(pbr, "metal")
    ET.SubElement(metal, "metalness").text = f"{spec['metalness']:.2f}"
    ET.SubElement(metal, "roughness").text = f"{spec['roughness']:.2f}"


def _replace_material_textured(vis_el: ET.Element, spec: dict[str, Any], tex_path: Path) -> None:
    old = vis_el.find("material")
    if old is not None:
        vis_el.remove(old)
    mat = ET.SubElement(vis_el, "material")
    a = spec["ambient"]
    d = spec["diffuse"]
    s = spec["specular"]
    ET.SubElement(mat, "ambient").text = f"{a[0]:.2f} {a[1]:.2f} {a[2]:.2f} 1"
    ET.SubElement(mat, "diffuse").text = f"{d[0]:.2f} {d[1]:.2f} {d[2]:.2f} 1"
    ET.SubElement(mat, "specular").text = f"{s[0]:.2f} {s[1]:.2f} {s[2]:.2f} 1"
    pbr = ET.SubElement(mat, "pbr")
    metal = ET.SubElement(pbr, "metal")
    ET.SubElement(metal, "albedo_map").text = f"file://{tex_path}"
    ET.SubElement(metal, "metalness").text = f"{spec['metalness']:.2f}"
    ET.SubElement(metal, "roughness").text = f"{spec['roughness']:.2f}"


def _append_decal_visual(
    link_el: ET.Element,
    name: str,
    pose_str: str,
    quad_obj_path: Path,
    scale_str: str,
    tex_path: Path,
    roughness: float = 0.72,
) -> None:
    # Remove any prior injected decal with the same name
    for old in list(link_el.findall("visual")):
        if old.attrib.get("name") == name:
            link_el.remove(old)
    vis = ET.SubElement(link_el, "visual", {"name": name})
    ET.SubElement(vis, "cast_shadows").text = "false"
    ET.SubElement(vis, "pose").text = pose_str
    geom = ET.SubElement(vis, "geometry")
    mesh = ET.SubElement(geom, "mesh")
    ET.SubElement(mesh, "uri").text = f"file://{quad_obj_path}"
    ET.SubElement(mesh, "scale").text = scale_str
    mat = ET.SubElement(vis, "material")
    ET.SubElement(mat, "ambient").text = "0.92 0.92 0.92 1"
    ET.SubElement(mat, "diffuse").text = "1.00 1.00 1.00 1"
    ET.SubElement(mat, "specular").text = "0.04 0.04 0.04 1"
    pbr = ET.SubElement(mat, "pbr")
    metal = ET.SubElement(pbr, "metal")
    ET.SubElement(metal, "albedo_map").text = f"file://{tex_path}"
    ET.SubElement(metal, "metalness").text = "0.0"
    ET.SubElement(metal, "roughness").text = f"{roughness:.2f}"


def apply_drone_skin_and_logos(
    model_el: ET.Element,
    drone: ModelSpec,
    skin_id: str = "default",
    show_logos: bool = True,
) -> None:
    """Apply selected skin preset and optional XB logo decals to a temporary drone SDF."""
    if skin_id not in _VALID_SKIN_IDS:
        skin_id = "default"

    base_link = next(
        (lk for lk in model_el.findall("link") if lk.attrib.get("name") == "base_link"),
        model_el.find("link"),
    )
    if base_link is None:
        return

    # 1. Skin texture & coordinated accent colors
    if skin_id != "default":
        cfg = _SKIN_MATERIALS[skin_id]
        tex_path = ensure_skin_texture(skin_id)
        tile_m = float(cfg["tile_m"])

        fuselage_vis = next(
            (v for v in base_link.findall("visual") if v.attrib.get("name") == "fuselage_visual"),
            None,
        )
        if fuselage_vis is None:
            for v in base_link.findall("visual"):
                u = (v.findtext("geometry/mesh/uri") or "").lower()
                if "fuselage" in u or "body" in u:
                    fuselage_vis = v
                    break

        if fuselage_vis is not None:
            uri_el = fuselage_vis.find("geometry/mesh/uri")
            if uri_el is not None and uri_el.text:
                stl_path = _resolve_model_uri(uri_el.text.strip(), drone)
                if stl_path is not None and stl_path.suffix.lower() == ".stl":
                    uv_obj = ensure_uv_obj_from_stl(stl_path, tile_m=tile_m)
                    uri_el.text = f"file://{uv_obj}"
            _replace_material_textured(fuselage_vis, cfg["fuselage"], tex_path)

        for v in base_link.findall("visual"):
            vname = v.attrib.get("name", "")
            if vname in cfg and vname != "fuselage":
                _replace_material_solid(v, cfg[vname])

    # 2. Logo XB decals on drone (right flank, left flank, top compute deck)
    if show_logos:
        logos = ensure_logo_textures()
        xb_tex = logos.get("xb")
        if xb_tex is not None:
            quads = ensure_decal_quads()
            _append_decal_visual(
                base_link,
                "logo_xb_flank_right_visual",
                "-0.02000 -0.04130 0.02800 0 0 0",
                quads["side_neg_y"],
                "0.07200 1.0 0.03400",
                xb_tex,
                roughness=0.65,
            )
            _append_decal_visual(
                base_link,
                "logo_xb_flank_left_visual",
                "-0.02000 0.04130 0.02800 0 0 0",
                quads["side_pos_y"],
                "0.07200 1.0 0.03400",
                xb_tex,
                roughness=0.65,
            )
            _append_decal_visual(
                base_link,
                "logo_xb_top_deck_visual",
                "-0.05420 0.00000 0.10330 0 0 0",
                quads["top_xwide"],
                "0.05400 0.02600 1.0",
                xb_tex,
                roughness=0.65,
            )


def apply_dock_logos(
    model_el: ET.Element,
    dock: ModelSpec,
    show_logos: bool = True,
) -> None:
    """Inject visual-only DUT & Khoa Cơ Khí logo decals inside the dock slot floor.

    Strictly positioned at X = +0.005 m and X = -0.105 m (behind the ArUco relief
    pocket / tags at X >= +0.070 m) with NO collision geometry and NO black border.
    """
    if not show_logos:
        return
    dock_link = next(
        (lk for lk in model_el.findall("link") if lk.attrib.get("name") == "dock_base"),
        model_el.find("link"),
    )
    if dock_link is None:
        return

    logos = ensure_logo_textures()
    quads = ensure_decal_quads()
    logo_size = min(0.072, max(0.048, dock.slot_width_m - 0.012))
    z_decal = dock.floor_z_m + 0.00025
    scale_str = f"{logo_size:.5f} {logo_size:.5f} 1.0"

    dut_tex = logos.get("dut")
    if dut_tex is not None:
        _append_decal_visual(
            dock_link,
            "logo_dut_slot_visual",
            f"0.00500 0.00000 {z_decal:.5f} 0 0 0",
            quads["top_dock"],
            scale_str,
            dut_tex,
            roughness=0.86,
        )
    mech_tex = logos.get("mech")
    if mech_tex is not None:
        _append_decal_visual(
            dock_link,
            "logo_mech_slot_visual",
            f"-0.10500 0.00000 {z_decal:.5f} 0 0 0",
            quads["top_dock"],
            scale_str,
            mech_tex,
            roughness=0.86,
        )

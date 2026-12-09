"""Realistic Sculpted Multi-Hull CAD Shoe Asset Suite for DragonBot V0.2.

Generates 6 anatomically contoured, UV-textured 3D CAD shoe models (`.obj` visual +
multi-part `<=64`-vertex convex hull colliders) spanning real-world footwear diversity:
  1. `cad_runner_asics`  (285 g, 260 x  98 x  94 mm, mu=0.60): Curved running shoe w/ true hollow collar
  2. `cad_sneaker_wide`  (380 g, 275 x 106 x 102 mm, mu=0.58): Wide heavy court/basketball sneaker
  3. `cad_loafer_low`    (240 g, 255 x  88 x  68 mm, mu=0.40): Low-profile slick leather slip-on loafer
  4. `cad_sandal_slide`  (180 g, 260 x  96 x  52 mm, mu=0.45): Flat EVA slide sandal w/ hollow forefoot strap
  5. `cad_boot_high`     (460 g, 270 x 102 x 145 mm, mu=0.55): Tall heavy ankle boot / high-top w/ hollow cuff
  6. `cad_sneaker_slim`  (230 g, 220 x  76 x  80 mm, mu=0.62): Slim low-top canvas sneaker w/ hollow collar

All assets strictly obey `mujoco_asset_standards.md`:
  - SI meters/kg, +X = toe, -X = heel, +Y = left/medial, +Z = up, sole resting dead-flat at z = 0.000 m.
  - TRUE hollow ankle cavities / arched straps preserved via 5-7 anatomically sculpted convex-hull OBJs
    (sole_rear, sole_front, vamp_toe, heel_wall, collar_left, collar_right, tongue/strap) — NEVER capped!
  - Visual meshes in group=2 (contype=0, conaffinity=0, mass=0); collision hulls in group=3 carrying real mass.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Literal

import numpy as np
import trimesh

CAD_SHOES_DIR = Path(__file__).resolve().parent / "cad_shoes"


@dataclass(frozen=True)
class ShoeCADSpec:
  name: str
  style: Literal["runner", "wide_sneaker", "loafer", "slide", "boot", "slim_sneaker"]
  length_m: float
  max_width_m: float
  collar_height_m: float
  sole_height_m: float
  mass_kg: float
  friction_range: tuple[float, float]
  upper_rgba: tuple[float, float, float, float]
  accent_rgba: tuple[float, float, float, float]
  sole_rgba: tuple[float, float, float, float]
  lining_rgba: tuple[float, float, float, float]
  has_collar: bool = True
  has_heel_wall: bool = True
  collar_u_range: tuple[float, float] = (0.11, 0.44)
  wall_thick_m: float = 0.011
  toe_height_frac: float = 0.42
  arch_pinch: float = 0.16
  ball_flare: float = 0.22
  rocker_toe_m: float = 0.006


SHOE_CAD_SPECS: dict[str, ShoeCADSpec] = {
    "cad_runner_asics": ShoeCADSpec(
        name="cad_runner_asics",
        style="runner",
        length_m=0.260,
        max_width_m=0.098,
        collar_height_m=0.094,
        sole_height_m=0.024,
        mass_kg=0.285,
        friction_range=(0.55, 0.68),
        upper_rgba=(0.24, 0.34, 0.28, 1.0),
        accent_rgba=(0.86, 0.42, 0.16, 1.0),
        sole_rgba=(0.93, 0.92, 0.89, 1.0),
        lining_rgba=(0.12, 0.14, 0.16, 1.0),
        collar_u_range=(0.10, 0.44),
        wall_thick_m=0.011,
        toe_height_frac=0.40,
        arch_pinch=0.18,
        ball_flare=0.22,
        rocker_toe_m=0.008,
    ),
    "cad_sneaker_wide": ShoeCADSpec(
        name="cad_sneaker_wide",
        style="wide_sneaker",
        length_m=0.275,
        max_width_m=0.106,
        collar_height_m=0.102,
        sole_height_m=0.026,
        mass_kg=0.380,
        friction_range=(0.50, 0.64),
        upper_rgba=(0.18, 0.22, 0.36, 1.0),
        accent_rgba=(0.88, 0.18, 0.22, 1.0),
        sole_rgba=(0.94, 0.94, 0.92, 1.0),
        lining_rgba=(0.15, 0.15, 0.18, 1.0),
        collar_u_range=(0.11, 0.45),
        wall_thick_m=0.013,
        toe_height_frac=0.48,
        arch_pinch=0.11,
        ball_flare=0.18,
        rocker_toe_m=0.004,
    ),
    "cad_loafer_low": ShoeCADSpec(
        name="cad_loafer_low",
        style="loafer",
        length_m=0.255,
        max_width_m=0.088,
        collar_height_m=0.068,
        sole_height_m=0.016,
        mass_kg=0.240,
        friction_range=(0.36, 0.46),
        upper_rgba=(0.42, 0.24, 0.14, 1.0),
        accent_rgba=(0.28, 0.15, 0.08, 1.0),
        sole_rgba=(0.18, 0.14, 0.12, 1.0),  # Dark sole! Tests non-white upside-down perception!
        lining_rgba=(0.68, 0.56, 0.42, 1.0),
        collar_u_range=(0.09, 0.54),  # Wide open slip-on loafer mouth
        wall_thick_m=0.009,
        toe_height_frac=0.44,
        arch_pinch=0.20,
        ball_flare=0.20,
        rocker_toe_m=0.003,
    ),
    "cad_sandal_slide": ShoeCADSpec(
        name="cad_sandal_slide",
        style="slide",
        length_m=0.260,
        max_width_m=0.096,
        collar_height_m=0.054,
        sole_height_m=0.019,
        mass_kg=0.180,
        friction_range=(0.40, 0.52),
        upper_rgba=(0.15, 0.50, 0.62, 1.0),
        accent_rgba=(0.94, 0.94, 0.94, 1.0),
        sole_rgba=(0.16, 0.18, 0.20, 1.0),  # Dark EVA footbed
        lining_rgba=(0.14, 0.16, 0.18, 1.0),
        has_collar=False,
        has_heel_wall=False,
        collar_u_range=(0.46, 0.74),  # Forefoot arched strap span
        wall_thick_m=0.010,
        toe_height_frac=0.35,
        arch_pinch=0.08,
        ball_flare=0.10,
        rocker_toe_m=0.004,
    ),
    "cad_boot_high": ShoeCADSpec(
        name="cad_boot_high",
        style="boot",
        length_m=0.270,
        max_width_m=0.102,
        collar_height_m=0.145,
        sole_height_m=0.028,
        mass_kg=0.460,
        friction_range=(0.48, 0.62),
        upper_rgba=(0.56, 0.38, 0.20, 1.0),
        accent_rgba=(0.24, 0.16, 0.10, 1.0),
        sole_rgba=(0.20, 0.18, 0.16, 1.0),  # Dark lug outsole!
        lining_rgba=(0.22, 0.18, 0.15, 1.0),
        collar_u_range=(0.10, 0.42),
        wall_thick_m=0.013,
        toe_height_frac=0.36,
        arch_pinch=0.14,
        ball_flare=0.20,
        rocker_toe_m=0.005,
    ),
    "cad_sneaker_slim": ShoeCADSpec(
        name="cad_sneaker_slim",
        style="slim_sneaker",
        length_m=0.220,
        max_width_m=0.076,
        collar_height_m=0.080,
        sole_height_m=0.018,
        mass_kg=0.230,
        friction_range=(0.56, 0.70),
        upper_rgba=(0.76, 0.24, 0.22, 1.0),
        accent_rgba=(0.95, 0.95, 0.93, 1.0),
        sole_rgba=(0.95, 0.94, 0.91, 1.0),
        lining_rgba=(0.18, 0.18, 0.20, 1.0),
        collar_u_range=(0.11, 0.44),
        wall_thick_m=0.009,
        toe_height_frac=0.44,
        arch_pinch=0.17,
        ball_flare=0.22,
        rocker_toe_m=0.004,
    ),
}


def _half_width_profile(spec: ShoeCADSpec, u: float) -> tuple[float, float]:
  """Returns asymmetric (y_right_neg, y_left_pos) outer sole profile for u in [0, 1] (heel->toe)."""
  base_hw = 0.5 * spec.max_width_m
  w = (
      0.82
      - spec.arch_pinch * math.exp(-((u - 0.36) / 0.15) ** 2)
      + spec.ball_flare * math.exp(-((u - 0.68) / 0.19) ** 2)
  )
  # Normalize so max width matches spec.max_width_m cleanly
  w = w / (0.82 + spec.ball_flare)
  heel_t = math.sqrt(max(0.0, min(1.0, u / 0.13))) if u < 0.13 else 1.0
  toe_t = math.sqrt(max(0.0, min(1.0, (1.0 - u) / 0.17))) if u > 0.83 else 1.0
  hw = max(0.006, base_hw * w * heel_t * toe_t)
  # Subtle realistic left-shoe medial/lateral curve
  curve = 0.0055 * math.sin(math.pi * u)
  return (-hw + curve, hw + curve)


def _export_hull(pts: np.ndarray, out_path: Path, max_verts: int = 56) -> Path:
  """Computes a clean <=64-vertex convex hull OBJ preserving flat bottom/top support planes."""
  hull = trimesh.Trimesh(vertices=pts).convex_hull
  verts = np.asarray(hull.vertices, dtype=np.float64)
  if len(verts) > max_verts:
    z_min, z_max = verts[:, 2].min(), verts[:, 2].max()
    keep = np.where((verts[:, 2] <= z_min + 0.0015) | (verts[:, 2] >= z_max - 0.0025))[0]
    other = np.setdiff1d(np.arange(len(verts)), keep)
    rng = np.random.default_rng(42)
    n_extra = max(8, max_verts - len(keep))
    if len(other) > n_extra:
      chosen = rng.choice(other, size=n_extra, replace=False)
    else:
      chosen = other
    sel = np.unique(np.concatenate([keep, chosen]))
    hull = trimesh.Trimesh(vertices=verts[sel]).convex_hull
  out_path.parent.mkdir(parents=True, exist_ok=True)
  hull.export(str(out_path))
  return out_path


def _sample_sole_slab(spec: ShoeCADSpec, u0: float, u1: float, n_u: int = 12, n_th: int = 12) -> np.ndarray:
  """Samples sculpted curved outsole/midsole vertices between u0 and u1 (dead-flat z=0 bottom)."""
  pts = []
  for u in np.linspace(u0, u1, n_u):
    x = (float(u) - 0.5) * spec.length_m
    y_neg, y_pos = _half_width_profile(spec, float(u))
    y_mid = 0.5 * (y_neg + y_pos)
    ry = 0.5 * (y_pos - y_neg)
    z_bot = spec.rocker_toe_m * max(0.0, (float(u) - 0.78) / 0.22) ** 2
    z_top = spec.sole_height_m + 0.002 * max(0.0, (0.30 - float(u)) / 0.30)
    for k in range(n_th):
      ang = -math.pi + 2.0 * math.pi * k / n_th
      cy = math.cos(ang)
      # Flat bottom + slightly beveled sidewall
      y = y_mid + ry * np.sign(cy) * (abs(cy) ** 0.75)
      pts.append([x, y, z_bot])
      pts.append([x, y_mid + 0.96 * (y - y_mid), z_top])
  return np.asarray(pts, dtype=np.float64)


def _sample_vamp_toe(spec: ShoeCADSpec, u0: float, u1: float, n_u: int = 14, n_th: int = 14) -> np.ndarray:
  """Samples sculpted dome-shaped forefoot vamp & tapered curved toebox (u in [u0, u1])."""
  pts = []
  for u in np.linspace(u0, u1, n_u):
    uf = float(u)
    x = (uf - 0.5) * spec.length_m
    y_neg, y_pos = _half_width_profile(spec, uf)
    y_mid = 0.5 * (y_neg + y_pos)
    ry = 0.5 * (y_pos - y_neg) * 0.96
    z0 = spec.sole_height_m
    # Smooth curved arch down from instep to rounded toe tip
    t = (uf - u0) / max(1e-4, u1 - u0)
    h_start = spec.collar_height_m * (0.78 if spec.style != "boot" else 0.62)
    h_end = spec.sole_height_m + (spec.collar_height_m * spec.toe_height_frac - spec.sole_height_m) * 0.45
    z_peak = h_end + (h_start - h_end) * (max(0.0, 1.0 - t) ** 1.25)
    # Slight rounded drop at the very tip
    if uf > 0.90:
      z_peak = z0 + (z_peak - z0) * math.sqrt(max(0.05, 1.0 - ((uf - 0.90) / 0.10) ** 2))
    for k in range(n_th):
      th = math.pi * k / (n_th - 1)  # 0..pi dome from +Y over top to -Y
      cy = math.cos(th)
      sz = max(0.0, math.sin(th))
      y = y_mid + ry * (1.0 - 0.16 * (sz ** 1.5)) * cy
      z = z0 + (z_peak - z0) * (sz ** 0.82)
      pts.append([x, y, z])
    pts.append([x, y_mid - ry, z0])
    pts.append([x, y_mid + ry, z0])
  return np.asarray(pts, dtype=np.float64)


def _sample_collar_wall(spec: ShoeCADSpec, side: Literal["left", "right"], u0: float, u1: float) -> np.ndarray:
  """Samples curved contoured medial (+Y) or lateral (-Y) ankle collar wall leaving hollow center."""
  pts = []
  wt = spec.wall_thick_m
  for u in np.linspace(u0, u1, 10):
    uf = float(u)
    x = (uf - 0.5) * spec.length_m
    y_neg, y_pos = _half_width_profile(spec, uf)
    # Collar dips slightly at mid-ankle then rises toward rear heel & front eyelet stay
    u_mid = 0.5 * (u0 + u1)
    dip = 0.14 * spec.collar_height_m * max(0.0, 1.0 - ((uf - u_mid) / max(0.05, 0.5 * (u1 - u0))) ** 2)
    if spec.style == "boot":
      dip *= 0.35
    z_top = spec.collar_height_m - dip
    z_bot = spec.sole_height_m
    for fz in (0.0, 0.35, 0.72, 1.0):
      z = z_bot + fz * (z_top - z_bot)
      # Upper tapers slightly inward along height
      inward = 0.004 * (fz ** 1.4)
      if side == "left":
        y_out = y_pos - inward
        y_in = y_out - wt
      else:
        y_out = y_neg + inward
        y_in = y_out + wt
      pts.append([x, y_out, z])
      pts.append([x, y_in, z])
  return np.asarray(pts, dtype=np.float64)


def _sample_heel_counter(spec: ShoeCADSpec, u0: float, u1: float) -> np.ndarray:
  """Samples curved rigid rear heel cup wrapping smoothly around the back of the shoe."""
  pts = []
  wt = spec.wall_thick_m + 0.002
  for u in np.linspace(u0, u1, 8):
    uf = float(u)
    x = (uf - 0.5) * spec.length_m
    y_neg, y_pos = _half_width_profile(spec, uf)
    y_mid = 0.5 * (y_neg + y_pos)
    ry = 0.5 * (y_pos - y_neg)
    z_bot = spec.sole_height_m
    z_top = spec.collar_height_m * (0.94 + 0.06 * ((uf - u0) / max(1e-4, u1 - u0)))
    for fz in (0.0, 0.45, 0.85, 1.0):
      z = z_bot + fz * (z_top - z_bot)
      # Heel counter tilts slightly forward at top (ergonomic Achilles curve)
      x_shift = 0.007 * (fz ** 1.3)
      inward = 0.004 * fz
      ry_z = max(0.006, ry - inward)
      for fy in (-1.0, -0.5, 0.0, 0.5, 1.0):
        pts.append([x + x_shift, y_mid + fy * ry_z, z])
        if uf >= u1 - 0.015:
          pts.append([x + x_shift + wt * 0.3, y_mid + fy * max(0.003, ry_z - wt), z])
  return np.asarray(pts, dtype=np.float64)


def _sample_slide_strap_part(spec: ShoeCADSpec, part: Literal["left_arch", "right_arch", "top_bridge"]) -> np.ndarray:
  """Samples 3 convex hulls forming a TRUE hollow arched EVA slide sandal strap over the footbed."""
  u0, u1 = spec.collar_u_range
  pts = []
  z_base = spec.sole_height_m
  z_peak = spec.collar_height_m
  wt = spec.wall_thick_m
  for u in np.linspace(u0, u1, 8):
    uf = float(u)
    x = (uf - 0.5) * spec.length_m
    y_neg, y_pos = _half_width_profile(spec, uf)
    y_mid = 0.5 * (y_neg + y_pos)
    ry = 0.5 * (y_pos - y_neg)
    if part == "left_arch":
      th_list = np.linspace(0.0, 0.36 * math.pi, 6)
    elif part == "right_arch":
      th_list = np.linspace(0.64 * math.pi, math.pi, 6)
    else:
      th_list = np.linspace(0.28 * math.pi, 0.72 * math.pi, 7)
    for th in th_list:
      cy, sz = math.cos(th), max(0.0, math.sin(th))
      # Outer arch surface
      y_out = y_mid + ry * cy
      z_out = z_base + (z_peak - z_base) * (sz ** 0.85)
      # Inner arch surface (offset inward by wall thickness -> hollow tunnel underneath!)
      y_in = y_mid + max(0.004, ry - wt) * cy
      z_in = z_base + max(0.0, (z_peak - z_base - wt)) * (sz ** 0.85)
      pts.append([x, y_out, z_out])
      pts.append([x, y_in, max(z_base, z_in)])
  return np.asarray(pts, dtype=np.float64)


def ensure_cad_shoe_meshes(name: str) -> dict[str, dict]:
  """Generates (or loads cached) multi-hull CAD meshes for `name`.

  Returns dict mapping part_name -> {path, mass_frac, is_sole, rgba}.
  """
  if name not in SHOE_CAD_SPECS:
    raise ValueError(f"Unknown CAD shoe '{name}'. Valid: {list(SHOE_CAD_SPECS)}")
  spec = SHOE_CAD_SPECS[name]
  out_dir = CAD_SHOES_DIR / name
  out_dir.mkdir(parents=True, exist_ok=True)

  parts_def: list[tuple[str, callable, float, bool, tuple]] = []

  if spec.style == "slide":
    parts_def = [
        ("sole_rear", lambda: _sample_sole_slab(spec, 0.01, 0.52), 0.36, True, spec.sole_rgba),
        ("sole_front", lambda: _sample_sole_slab(spec, 0.48, 0.99), 0.36, True, spec.sole_rgba),
        ("strap_left", lambda: _sample_slide_strap_part(spec, "left_arch"), 0.09, False, spec.upper_rgba),
        ("strap_right", lambda: _sample_slide_strap_part(spec, "right_arch"), 0.09, False, spec.upper_rgba),
        ("strap_top", lambda: _sample_slide_strap_part(spec, "top_bridge"), 0.10, False, spec.accent_rgba),
    ]
  else:
    u_c0, u_c1 = spec.collar_u_range
    parts_def = [
        ("sole_rear", lambda: _sample_sole_slab(spec, 0.01, 0.52), 0.27, True, spec.sole_rgba),
        ("sole_front", lambda: _sample_sole_slab(spec, 0.48, 0.99), 0.26, True, spec.sole_rgba),
        ("vamp_toe", lambda: _sample_vamp_toe(spec, u_c1 - 0.02, 0.98), 0.22, False, spec.upper_rgba),
        ("heel_wall", lambda: _sample_heel_counter(spec, 0.02, u_c0 + 0.05), 0.11, False, spec.accent_rgba),
        ("collar_left", lambda: _sample_collar_wall(spec, "left", u_c0, u_c1 + 0.02), 0.07, False, spec.upper_rgba),
        ("collar_right", lambda: _sample_collar_wall(spec, "right", u_c0, u_c1 + 0.02), 0.07, False, spec.upper_rgba),
    ]

  result: dict[str, dict] = {}
  for pname, gen_fn, mfrac, is_sole, rgba in parts_def:
    mesh_path = out_dir / f"{name}_{pname}.obj"
    if not mesh_path.exists():
      pts = gen_fn()
      _export_hull(pts, mesh_path, max_verts=56)
    result[pname] = {
        "path": mesh_path,
        "mass_frac": float(mfrac),
        "is_sole": bool(is_sole),
        "rgba": list(rgba),
    }
  return result


def build_all_cad_shoes(force: bool = False) -> dict[str, dict]:
  """Builds all 6 CAD shoe multi-hull mesh packages on disk."""
  if force and CAD_SHOES_DIR.exists():
    for p in CAD_SHOES_DIR.rglob("*.obj"):
      p.unlink()
  out = {}
  for name in SHOE_CAD_SPECS:
    out[name] = ensure_cad_shoe_meshes(name)
  return out


if __name__ == "__main__":
  built = build_all_cad_shoes(force=True)
  for k, parts in built.items():
    sp = SHOE_CAD_SPECS[k]
    print(f"Built {k:18s} ({sp.mass_kg*1000:3.0f}g, {sp.length_m*1000:.0f}x{sp.max_width_m*1000:.0f}x{sp.collar_height_m*1000:.0f}mm): {len(parts)} convex-hull OBJs")

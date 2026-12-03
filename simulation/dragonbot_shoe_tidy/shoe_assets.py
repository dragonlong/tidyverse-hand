"""Procedural 3D sneaker asset generator (mirrored left/right + UV textures + convex hulls).

Generates self-contained MuJoCo-ready OBJ visual meshes (with UVs), <=64-vertex
convex collision hull OBJs, and crisp sRGB sneaker textures under `assets/`.

Canonical shoe coordinate frame:
  +X : heel (-0.115 m) -> toe (+0.115 m)  (23.0 cm sneaker length)
  +Y : left/medial-lateral width (~0.072 m total, asymmetric left vs right)
  +Z : bottom of sole at z = 0.000 m -> collar top at z = 0.082 m
"""

from __future__ import annotations

import math
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
import trimesh

ASSETS_DIR = Path(__file__).resolve().parent / "assets"

# Compact real sneaker dimensions (ergonomic for Aero Hand grasp, ~EU 36 / 22 cm)
SHOE_LEN = 0.215       # x in [-0.1075, +0.1075]
SHOE_HALF_W = 0.035    # ~7.0 cm max width, ~5.6 cm midfoot waist
SHOE_SOLE_H = 0.018    # white rubber outsole/midsole height
SHOE_TOTAL_H = 0.078   # ankle collar height


def _shoe_half_width(u: float, side: str) -> tuple[float, float]:
  """Returns (y_right_neg, y_left_pos) outline for u in [0, 1] (heel -> toe)."""
  # Smooth anatomical sole profile: narrow heel, pinched midfoot waist, fuller forefoot, rounded toe
  w = (
      0.78
      - 0.14 * math.exp(-((u - 0.36) / 0.14) ** 2)   # midfoot arch pinch
      + 0.24 * math.exp(-((u - 0.68) / 0.18) ** 2)   # ball of foot
  )
  # Smoothly taper heel and toe tips to rounded ends
  heel_taper = math.sqrt(max(0.0, min(1.0, u / 0.14))) if u < 0.14 else 1.0
  toe_taper = math.sqrt(max(0.0, min(1.0, (1.0 - u) / 0.18))) if u > 0.82 else 1.0
  hw = SHOE_HALF_W * w * heel_taper * toe_taper

  # Subtle left/right medial-lateral arch curve
  curve = 0.0045 * math.sin(math.pi * u) * (1.0 if side == "left" else -1.0)
  return (-hw + curve, hw + curve)


def _shoe_upper_height(u: float) -> float:
  """Returns total z height at longitudinal fraction u in [0, 1] (heel -> toe)."""
  if u < 0.12:
    return SHOE_TOTAL_H * (0.86 + 0.14 * (u / 0.12))
  if u < 0.35:
    # Ankle collar peak around heel/quarter
    return SHOE_TOTAL_H * (1.0 - 0.08 * ((u - 0.12) / 0.23))
  if u < 0.65:
    # Sloped vamp / laces region
    t = (u - 0.35) / 0.30
    return SHOE_TOTAL_H * (0.92 - 0.44 * (0.5 - 0.5 * math.cos(math.pi * t)))
  # Low rounded toe box
  t = (u - 0.65) / 0.35
  return SHOE_SOLE_H + (SHOE_TOTAL_H * 0.48 - SHOE_SOLE_H) * math.sqrt(max(0.0, 1.0 - t * t))


def _build_shoe_visual_obj(side: str, out_obj: Path) -> trimesh.Trimesh:
  """Builds a closed manifold sculpted sneaker OBJ with clean UV coordinates."""
  n_u = 36
  n_v = 24
  us = np.linspace(0.015, 0.985, n_u)
  thetas = np.linspace(0.0, 2.0 * math.pi, n_v, endpoint=False)

  verts = []
  uvs = []
  # UV layout:
  #   U = longitudinal u (0=heel, 1=toe)
  #   V = normalized height/wrap (0..0.28 = white sole, 0.28..0.85 = upper canvas + stripes, 0.85..1.0 = laces/collar)
  for u in us:
    x = (u - 0.5) * SHOE_LEN
    y_neg, y_pos = _shoe_half_width(float(u), side)
    y_mid = 0.5 * (y_neg + y_pos)
    ry = max(0.004, 0.5 * (y_pos - y_neg))
    z_top = _shoe_upper_height(float(u))
    # Subtle toe spring (slight upward curve at the very front tip)
    z_bot = 0.004 * max(0.0, (u - 0.80) / 0.20) ** 2

    for th in thetas:
      # Parameterize cross-section from flat bottom sole up rounded sides to dome top
      cy = math.cos(th)
      sz = math.sin(th)
      if sz <= 0.0:
        # Flat rubber sole bottom + rounded lower bevel
        y = y_mid + ry * np.sign(cy) * (abs(cy) ** 0.72)
        z = z_bot + SHOE_SOLE_H * 0.22 * (1.0 + sz)
        v_coord = 0.08 * (1.0 + sz)
      else:
        # Sidewall rises vertically through midsole then tapers slightly into upper dome
        frac_z = sz ** 0.85
        taper = 1.0 - 0.18 * (frac_z ** 1.6)
        # Slight dip for ankle opening on top near u in [0.18, 0.42]
        collar_dip = 0.0
        if 0.16 < u < 0.44 and sz > 0.75:
          du = (u - 0.30) / 0.14
          collar_dip = 0.012 * max(0.0, 1.0 - du * du) * ((sz - 0.75) / 0.25)
        y = y_mid + ry * taper * np.sign(cy) * (abs(cy) ** 0.85)
        z = z_bot + SHOE_SOLE_H * 0.22 + (z_top - z_bot - SHOE_SOLE_H * 0.22) * frac_z - collar_dip
        # Map height directly to texture V so sole line is crisp horizontal band
        h_frac = (z - z_bot) / max(1e-4, SHOE_TOTAL_H)
        v_coord = min(0.98, 0.10 + 0.88 * h_frac)
        # Map top-center vamp area to laces region in UV (V > 0.80)
        if 0.40 < u < 0.76 and sz > 0.86:
          v_coord = 0.90
      verts.append([x, y, z])
      uvs.append([float(u), float(v_coord)])

  # Heel & toe end-cap centers
  heel_idx = len(verts)
  verts.append([-0.5 * SHOE_LEN, 0.5 * sum(_shoe_half_width(0.015, side)), 0.45 * _shoe_upper_height(0.015)])
  uvs.append([0.0, 0.45])
  toe_idx = len(verts)
  verts.append([0.5 * SHOE_LEN, 0.5 * sum(_shoe_half_width(0.985, side)), 0.45 * _shoe_upper_height(0.985)])
  uvs.append([1.0, 0.20])

  faces = []
  for i in range(n_u - 1):
    row0 = i * n_v
    row1 = (i + 1) * n_v
    for j in range(n_v):
      jn = (j + 1) % n_v
      a, b = row0 + j, row0 + jn
      c, d = row1 + jn, row1 + j
      faces.append([a, d, c])
      faces.append([a, c, b])

  # Cap heel (u=0) and toe (u=1)
  for j in range(n_v):
    jn = (j + 1) % n_v
    faces.append([heel_idx, j, jn])
    last = (n_u - 1) * n_v
    faces.append([toe_idx, last + jn, last + j])

  verts_arr = np.array(verts, dtype=np.float64)
  # Ensure lowest vertex rests cleanly at z = 0.000
  verts_arr[:, 2] -= verts_arr[:, 2].min()
  faces_arr = np.array(faces, dtype=np.int32)

  # Write OBJ with vertex texture coordinates (vt)
  with open(out_obj, "w", encoding="utf-8") as f:
    f.write(f"# Procedural sneaker ({side})\n")
    for vx, vy, vz in verts_arr:
      f.write(f"v {vx:.6f} {vy:.6f} {vz:.6f}\n")
    for tu, tv in uvs:
      f.write(f"vt {tu:.5f} {tv:.5f}\n")
    for a, b, c in faces_arr:
      f.write(f"f {a+1}/{a+1} {b+1}/{b+1} {c+1}/{c+1}\n")

  mesh = trimesh.Trimesh(vertices=verts_arr, faces=faces_arr, process=True)
  return mesh


def _export_shoe_colliders(vis_mesh: trimesh.Trimesh, prefix: str) -> list[Path]:
  """Slices sneaker into 2 clean <=64-vertex convex hulls (rear/midfoot + forefoot)."""
  verts = vis_mesh.vertices
  # Split cleanly at x = 0.005 m (rear/collar + midfoot vs forefoot/toe)
  splits = [
      ("rear", verts[verts[:, 0] <= 0.015]),
      ("front", verts[verts[:, 0] >= -0.005]),
  ]
  paths: list[Path] = []
  for part, pts in splits:
    hull = trimesh.Trimesh(vertices=pts).convex_hull
    # Decimate/ensure <= 60 vertices so MuJoCo maxhullvert=64 never truncates
    if len(hull.vertices) > 56:
      # Uniformly subsample hull vertices while keeping min/max Z support faces intact
      z_min = hull.vertices[:, 2].min()
      z_max = hull.vertices[:, 2].max()
      keep = np.where((hull.vertices[:, 2] <= z_min + 0.002) | (hull.vertices[:, 2] >= z_max - 0.004))[0]
      other = np.setdiff1d(np.arange(len(hull.vertices)), keep)
      rng = np.random.default_rng(7)
      n_extra = max(8, 52 - len(keep))
      if len(other) > n_extra:
        chosen = rng.choice(other, size=n_extra, replace=False)
      else:
        chosen = other
      sel = np.unique(np.concatenate([keep, chosen]))
      hull = trimesh.Trimesh(vertices=hull.vertices[sel]).convex_hull
    out = ASSETS_DIR / f"{prefix}_col_{part}.obj"
    hull.export(str(out))
    paths.append(out)
  return paths


def _generate_sneaker_texture(
    out_png: Path,
    upper_rgb: tuple[int, int, int],
    stripe_rgb: tuple[int, int, int],
    sole_rgb: tuple[int, int, int],
    accent_rgb: tuple[int, int, int],
    pattern: str = "stripes",
) -> None:
  """Generates a crisp 512x512 sRGB sneaker texture (U=heel->toe, V=bottom->top)."""
  w, h = 512, 512
  img = Image.new("RGB", (w, h), upper_rgb)
  draw = ImageDraw.Draw(img)

  # Subtle woven canvas noise on upper
  rng = np.random.default_rng(sum(upper_rgb) + sum(stripe_rgb))
  arr = np.array(img, dtype=np.int16)
  weave = ((np.indices((h, w)).sum(axis=0) % 2) * 8 - 4)[:, :, None]
  noise = rng.integers(-6, 7, size=(h, w, 1))
  arr = np.clip(arr + weave + noise, 0, 255).astype(np.uint8)
  img = Image.fromarray(arr)
  draw = ImageDraw.Draw(img)

  # Remember PIL y=0 is TOP (V=1.0 in MuJoCo), y=h-1 is BOTTOM (V=0.0 in MuJoCo)
  def v_to_y(v: float) -> int:
    return int(round((1.0 - v) * (h - 1)))

  # 1. White rubber sole + foxing band (V in [0.0, 0.30])
  draw.rectangle([0, v_to_y(0.30), w, h], fill=sole_rgb)
  # Crisp accent foxing pinstripe along midsole top (V in [0.27, 0.30])
  draw.rectangle([0, v_to_y(0.305), w, v_to_y(0.275)], fill=accent_rgb)
  # Tread grooves near very bottom (V < 0.08)
  for x in range(0, w, 24):
    draw.rectangle([x, v_to_y(0.06), x + 10, h], fill=(170, 170, 175))

  # 2. Distinctive sidewall pattern (makes matching pair unmistakable!)
  if pattern == "stripes":
    # Bold diagonal twin racing stripes + heel patch (classic sporty sneaker)
    for offset in (0, 44):
      poly = [
          (185 + offset, v_to_y(0.31)),
          (215 + offset, v_to_y(0.31)),
          (265 + offset, v_to_y(0.76)),
          (235 + offset, v_to_y(0.76)),
      ]
      draw.polygon(poly, fill=stripe_rgb)
    # Bright heel tab patch
    draw.rectangle([0, v_to_y(0.84), 68, v_to_y(0.31)], fill=accent_rgb)
    # Toe cap
    draw.rectangle([425, v_to_y(0.46), w, v_to_y(0.30)], fill=sole_rgb)
  elif pattern == "checker":
    # Distinct checkerboard skate-shoe pattern
    step = 28
    for y in range(v_to_y(0.82), v_to_y(0.31), step):
      for x in range(60, 430, step):
        if ((x // step) + (y // step)) % 2 == 0:
          draw.rectangle([x, y, x + step, y + step], fill=stripe_rgb)
  elif pattern == "band":
    # Horizontal sporty chevron band
    draw.rectangle([40, v_to_y(0.58), 460, v_to_y(0.46)], fill=stripe_rgb)
    draw.rectangle([40, v_to_y(0.62), 460, v_to_y(0.58)], fill=accent_rgb)

  # 3. White laces & ankle collar trim (V in [0.84, 1.0])
  draw.rectangle([180, 0, 390, v_to_y(0.84)], fill=(242, 242, 245))
  for lx in range(195, 380, 26):
    draw.rectangle([lx, 0, lx + 8, v_to_y(0.85)], fill=(195, 200, 210))
  # Collar rim
  draw.rectangle([0, 0, 180, v_to_y(0.90)], fill=sole_rgb)

  img.save(out_png)


def ensure_shoe_assets() -> dict[str, Path]:
  """Generates all sneaker meshes, colliders, and textures if not already present."""
  ASSETS_DIR.mkdir(parents=True, exist_ok=True)
  outputs: dict[str, Path] = {}

  for side in ("left", "right"):
    vis_path = ASSETS_DIR / f"sneaker_{side}_vis.obj"
    vis_mesh = _build_shoe_visual_obj(side, vis_path)
    cols = _export_shoe_colliders(vis_mesh, f"sneaker_{side}")
    outputs[f"{side}_vis"] = vis_path
    outputs[f"{side}_col_rear"] = cols[0]
    outputs[f"{side}_col_front"] = cols[1]

  # Matching pair texture: Royal Blue / White stripes / Coral-Orange accent
  tex_blue = ASSETS_DIR / "sneaker_blue_stripe.png"
  _generate_sneaker_texture(
      tex_blue,
      upper_rgb=(32, 74, 158),
      stripe_rgb=(245, 247, 252),
      sole_rgb=(242, 242, 245),
      accent_rgb=(235, 92, 48),
      pattern="stripes",
  )
  outputs["tex_blue"] = tex_blue

  # Distractor pair 1 (on shelf): Charcoal / Cream Checkerboard
  tex_checker = ASSETS_DIR / "sneaker_checker.png"
  _generate_sneaker_texture(
      tex_checker,
      upper_rgb=(42, 44, 48),
      stripe_rgb=(235, 228, 210),
      sole_rgb=(236, 234, 228),
      accent_rgb=(180, 45, 45),
      pattern="checker",
  )
  outputs["tex_checker"] = tex_checker

  # Distractor pair 2 (on shelf): Forest Olive / Gold band
  tex_olive = ASSETS_DIR / "sneaker_olive.png"
  _generate_sneaker_texture(
      tex_olive,
      upper_rgb=(62, 102, 68),
      stripe_rgb=(238, 212, 118),
      sole_rgb=(225, 214, 192),
      accent_rgb=(166, 118, 62),
      pattern="band",
  )
  outputs["tex_olive"] = tex_olive

  return outputs


if __name__ == "__main__":
  res = ensure_shoe_assets()
  for k, p in res.items():
    print(f"  {k:18s}: {p.name} ({p.stat().st_size // 1024} KB)")

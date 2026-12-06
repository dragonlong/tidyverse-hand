"""Procedural MjSpec builder for the true 2-car Garage Digital Twin (v4).

Accurately models the user's real garage from all 14 photos:
  - North Wall: House door, water heater + silver flue, narrow shelf, and BOTH
    77-inch Husky 5-tier racks assembled side-by-side (zero gap between them;
    fire sprinkler pipes behind Left Husky #2).
  - East Wall: Small 4-tier parts shelf, exact 199.5 cm x 60 cm Autonomous
    standing desk under black slatwall, black shoe shelf / coat rack, 3D printer
    tent, green bike & trash bins near South garage door.
  - West Half (x < -0.30 m): Roommate's dark-grey BMW sedan backed in + door-
    opening safety zone separated by the center concrete expansion joint.
  - East Half (x > -0.30 m): All movable gear (8-GPU server, white PC tower,
    Bambu A1 Mini enclosure, IKEA Soderhamn 1m x 1m corner sofa, wooden command
    desk + monitor + office chair, white table, grey side table, white 3-tier
    cart, slatted wooden stool, 4 HTC Vive Base Stations on tripods + Trackers)
    + real DragonBot (TidyBot2 + YAM v1 + Aero Hand).
"""

from __future__ import annotations

import math
from pathlib import Path
import struct
import zlib

import mujoco
import numpy as np

from garage_layout import (
    ARENA_CENTER_XY,
    ARENA_HALF_D,
    ARENA_HALF_W,
    BMW_L,
    BMW_LINE_X,
    BMW_W,
    BMW_X,
    BMW_Y,
    DESK_DEPTH,
    DESK_LEN,
    DESK_X,
    DESK_Y,
    HUSKY1_X,
    HUSKY2_X,
    HUSKY_DEPTH,
    HUSKY_HEIGHT,
    HUSKY_TIER_ZS,
    HUSKY_W,
    HUSKY_Y,
    LOVESEAT_D,
    LOVESEAT_H,
    LOVESEAT_W,
    SERVER_H,
    SERVER_L,
    SERVER_W,
    SOFA_D,
    SOFA_H,
    SOFA_W,
    VIVE_TRIPOD_H,
    WALL_EAST_X,
    WALL_HEIGHT,
    WALL_NORTH_Y,
    WALL_SOUTH_Y,
    WALL_WEST_X,
    WOOD_DESK_D,
    WOOD_DESK_W,
    arena_bounds_for_layout,
    compute_stage_layout,
    euler_deg_to_quat,
    vive_station_poses,
)

_HERE = Path(__file__).resolve().parent
DRAGONBOT_XML = _HERE.parent / "dragonbot" / "dragonbot.xml"
ASSETS_DIR = _HERE / "assets"


def _write_png_rgb(path: Path, rgb: np.ndarray) -> None:
  h, w, _ = rgb.shape
  raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

  def _chunk(tag: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(tag + data) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

  ihdr = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
  png = (
      b"\x89PNG\r\n\x1a\n"
      + _chunk(b"IHDR", ihdr)
      + _chunk(b"IDAT", zlib.compress(raw, level=6))
      + _chunk(b"IEND", b"")
  )
  path.write_bytes(png)


def _ensure_garage_textures() -> dict[str, Path]:
  ASSETS_DIR.mkdir(parents=True, exist_ok=True)
  epoxy_path = ASSETS_DIR / "epoxy_floor.png"
  towel_path = ASSETS_DIR / "striped_towel.png"
  slat_path = ASSETS_DIR / "slatwall.png"

  if not epoxy_path.exists():
    rng = np.random.default_rng(42)
    h, w = 256, 256
    base = np.full((h, w, 3), [196, 198, 200], dtype=np.uint8)
    noise = rng.integers(-6, 7, size=(h, w, 1))
    img = np.clip(base.astype(np.int16) + noise, 0, 255).astype(np.uint8)
    flake_colors = [(45, 50, 56), (236, 238, 240), (92, 118, 148), (132, 136, 140), (178, 130, 88)]
    for _ in range(900):
      fy, fx = int(rng.integers(0, h)), int(rng.integers(0, w))
      fh, fw = int(rng.integers(2, 5)), int(rng.integers(2, 6))
      img[fy : min(h, fy + fh), fx : min(w, fx + fw)] = flake_colors[int(rng.integers(0, len(flake_colors)))]
    _write_png_rgb(epoxy_path, img)

  if not towel_path.exists():
    h, w = 256, 256
    img = np.zeros((h, w, 3), dtype=np.uint8)
    bands = [
        (0, 44, (238, 188, 52)), (44, 62, (242, 238, 224)), (62, 102, (36, 38, 42)),
        (102, 120, (242, 238, 224)), (120, 168, (116, 188, 186)), (168, 186, (242, 238, 224)),
        (186, 212, (228, 108, 72)), (212, 256, (238, 188, 52)),
    ]
    for x0, x1, col in bands:
      img[:, x0:x1] = col
    for y in range(h):
      zig = abs((y % 16) - 8)
      for x in range(64, 100):
        if ((x + zig) % 8) < 4:
          img[y, x] = (232, 230, 220)
      for x in range(124, 164):
        if ((x + zig) % 10) < 3:
          img[y, x] = (176, 220, 216)
    _write_png_rgb(towel_path, img)

  if not slat_path.exists():
    h, w = 256, 256
    img = np.full((h, w, 3), [42, 39, 38], dtype=np.uint8)
    for y in range(0, h, 16):
      img[y : min(h, y + 2), :] = (20, 18, 18)
      img[min(h - 1, y + 2) : min(h, y + 4), :] = (56, 53, 52)
    _write_png_rgb(slat_path, img)

  return {"epoxy": epoxy_path, "towel": towel_path, "slat": slat_path}


def _add_vis_box(body: mujoco.MjsBody, name: str, pos: list[float], size: list[float], material: str, quat: list[float] | None = None) -> None:
  kw = dict(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=size, material=material, contype=0, conaffinity=0, group=2, density=0.0, mass=0.0)
  if quat is not None:
    kw["quat"] = quat
  body.add_geom(**kw)


def _add_vis_cyl(body: mujoco.MjsBody, name: str, pos: list[float], radius: float, half_len: float, material: str, quat: list[float] | None = None) -> None:
  kw = dict(name=name, type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=pos, size=[radius, half_len], material=material, contype=0, conaffinity=0, group=2, density=0.0, mass=0.0)
  if quat is not None:
    kw["quat"] = quat
  body.add_geom(**kw)


def _add_col_box(body: mujoco.MjsBody, name: str, pos: list[float], size: list[float], rgba: list[float] | None = None) -> None:
  body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=size, condim=4, friction=[0.9, 0.02, 0.005], rgba=rgba or [0.4, 0.6, 0.8, 0.35], group=3)


def _add_vive_tracker_puck(body: mujoco.MjsBody, prefix: str, pos: list[float]) -> None:
  x, y, z = pos
  _add_vis_cyl(body, f"{prefix}_core", [x, y, z], 0.036, 0.014, "vive_body")
  _add_vis_cyl(body, f"{prefix}_led", [x, y, z + 0.015], 0.014, 0.003, "led_cyan")
  for idx in range(3):
    ang = math.radians(idx * 120.0)
    _add_vis_cyl(body, f"{prefix}_lobe_{idx}", [x + 0.030 * math.cos(ang), y + 0.030 * math.sin(ang), z], 0.018, 0.012, "vive_body")


def _add_live_vive_tracker_body(body: mujoco.MjsBody, idx: int) -> None:
  """Realistic HTC Vive Tracker 3.0 puck + glowing status collar + RGB XYZ axes."""
  prefix = f"live_vt_{idx}"
  ring_mat = f"vive_ring_{idx % 4}"
  _add_vis_cyl(body, f"{prefix}_core", [0.0, 0.0, 0.0], 0.038, 0.015, "vive_body")
  _add_vis_cyl(body, f"{prefix}_collar", [0.0, 0.0, -0.002], 0.052, 0.005, ring_mat)
  _add_vis_cyl(body, f"{prefix}_led", [0.0, 0.0, 0.016], 0.014, 0.004, ring_mat)
  for lobe in range(3):
    ang = math.radians(lobe * 120.0)
    _add_vis_cyl(
        body,
        f"{prefix}_lobe_{lobe}",
        [0.032 * math.cos(ang), 0.032 * math.sin(ang), 0.0],
        0.018,
        0.013,
        "vive_body",
    )
  # Crisp local RGB coordinate axes (0.14 m each) for immediate 6-DOF orientation readout
  axis_len = 0.070  # half-length -> 14 cm axis arrow
  _add_vis_cyl(body, f"{prefix}_ax_x", [axis_len, 0.0, 0.0], 0.0045, axis_len, "axis_x", quat=euler_deg_to_quat(0.0, 90.0, 0.0))
  _add_vis_cyl(body, f"{prefix}_ax_y", [0.0, axis_len, 0.0], 0.0045, axis_len, "axis_y", quat=euler_deg_to_quat(-90.0, 0.0, 0.0))
  _add_vis_cyl(body, f"{prefix}_ax_z", [0.0, 0.0, axis_len], 0.0045, axis_len, "axis_z")


def _add_vive_station_tripod(
    body: mujoco.MjsBody,
    prefix: str,
    show_fov: bool,
    height_m: float = VIVE_TRIPOD_H,
    tripod_style: str = "black",
) -> None:
  """Builds a tripod (bronze camera or tall black lightstand) + HTC Vive Base Station 2.0."""
  h = float(height_m)
  leg_mat = "tripod_bronze" if tripod_style == "bronze" else "husky_black"
  # Splayed legs (wider stance on bronze camera tripod as in photos IMG_8154-8156!)
  leg_h = min(0.88, h * 0.56) if tripod_style == "bronze" else 0.52
  leg_r = 0.24 if tripod_style == "bronze" else 0.16
  tilt_deg = math.degrees(math.atan2(leg_r, leg_h))
  half_leg = math.hypot(leg_r, leg_h) * 0.5
  for idx in range(3):
    ang = math.radians(idx * 120.0 + 30.0)
    q = euler_deg_to_quat(0.0, -tilt_deg, math.degrees(ang))
    _add_vis_cyl(body, f"{prefix}_leg_{idx}", [leg_r * 0.5 * math.cos(ang), leg_r * 0.5 * math.sin(ang), leg_h * 0.5], 0.011, half_leg, leg_mat, quat=q)
  # Central telescoping mast from leg collar up to base station head
  mast_span = max(0.20, h - leg_h * 0.65)
  _add_vis_cyl(body, f"{prefix}_mast", [0.0, 0.0, leg_h * 0.65 + mast_span * 0.5], 0.013, mast_span * 0.5, leg_mat)
  # Pitch downward steeper when elevated at 2.15m, gentler (-14 deg) at 1.4m camera-tripod height
  pitch_deg = 28.0 if h >= 1.75 else 14.0
  head_q = euler_deg_to_quat(0.0, pitch_deg, 0.0)
  _add_vis_box(body, f"{prefix}_head", [0.02, 0.0, h], [0.042, 0.045, 0.045], "vive_body", quat=head_q)
  _add_vis_box(body, f"{prefix}_face", [0.056, 0.0, h - 0.014], [0.008, 0.042, 0.042], "monitor_black", quat=head_q)
  _add_vis_box(body, f"{prefix}_led", [0.058, 0.0, h + 0.015], [0.005, 0.008, 0.008], "led_green", quat=head_q)
  if show_fov:
    ray_len = 1.65
    for r_idx, yaw_off in enumerate((-22.0, 0.0, 22.0)):
      rad_y, rad_p = math.radians(yaw_off), math.radians(pitch_deg)
      dx, dy, dz = math.cos(rad_p) * math.cos(rad_y), math.cos(rad_p) * math.sin(rad_y), -math.sin(rad_p)
      mid = [0.05 + dx * ray_len * 0.5, dy * ray_len * 0.5, h + dz * ray_len * 0.5]
      _add_vis_box(
          body,
          f"{prefix}_fov_{r_idx}",
          mid,
          [ray_len * 0.5, 0.007 if r_idx == 1 else 0.005, 0.007 if r_idx == 1 else 0.005],
          "vive_ray" if r_idx == 1 else "vive_ray_edge",
          quat=euler_deg_to_quat(0.0, pitch_deg, yaw_off),
      )


def _add_north_husky_rack(
    parent: mujoco.MjsBody,
    prefix: str,
    cx: float,
    cy: float,
    server_tier: int | None,
) -> None:
  """Adds one assembled 77-in (1.96 m W along X x 0.61 m D along Y) Husky rack on North Wall."""
  hw, hd, hh = HUSKY_W * 0.5, HUSKY_DEPTH * 0.5, HUSKY_HEIGHT
  _add_col_box(parent, f"{prefix}_col", [cx, cy, hh * 0.5], [hw, hd, hh * 0.5])

  # 4 corner upright posts + end-frame rungs & Z-braces (ends at cx +/- hw)
  for e_idx, sx in enumerate((-1.0, 1.0)):
    ex = cx + sx * (hw - 0.025)
    for p_idx, sy in enumerate((-1.0, 1.0)):
      ey = cy + sy * (hd - 0.025)
      _add_vis_box(parent, f"{prefix}_post_{e_idx}_{p_idx}", [ex, ey, hh * 0.5], [0.024, 0.024, hh * 0.5], "husky_black")
    for r_idx, rz in enumerate((0.14, 1.00, 1.84)):
      _add_vis_box(parent, f"{prefix}_rung_{e_idx}_{r_idx}", [ex, cy, rz], [0.015, hd - 0.025, 0.018], "husky_black")
    for d_idx, (zm, sgn) in enumerate(((0.57, 1.0), (1.42, -1.0))):
      span_y = (hd - 0.025) * 2.0
      dlen = math.hypot(0.84, span_y) * 0.5
      ang = math.degrees(math.atan2(span_y, 0.84)) * sgn
      _add_vis_box(parent, f"{prefix}_diag_{e_idx}_{d_idx}", [ex, cy, zm], [0.012, 0.014, dlen], "husky_black", quat=euler_deg_to_quat(ang, 0.0, 0.0))

  # 5 horizontal steel beam tiers & wire decks running along X
  for t_idx, tz in HUSKY_TIER_ZS.items():
    for s_idx, sy in enumerate((-1.0, 1.0)):
      _add_vis_box(parent, f"{prefix}_t{t_idx}_beam_{s_idx}", [cx, cy + sy * (hd - 0.02), tz], [hw - 0.02, 0.02, 0.032], "husky_black")
    _add_vis_box(parent, f"{prefix}_t{t_idx}_deck", [cx, cy, tz + 0.008], [hw - 0.04, hd - 0.035, 0.008], "husky_wire")
    if server_tier is not None and t_idx == server_tier:
      _add_vis_box(parent, f"{prefix}_plywood_pad", [cx, cy, tz + 0.018], [hw - 0.05, hd - 0.04, 0.009], "birch_plywood")


def _add_bmw_sedan(parent: mujoco.MjsBody) -> None:
  """Adds exact BMW 330e (G20 PHEV: 4.71m L x 1.83m W, 2.07m w/ mirrors, 1.45m H) backed into West bay."""
  bx, by = BMW_X, BMW_Y
  bw, bl = BMW_W * 0.5, BMW_L * 0.5
  _add_col_box(parent, "bmw_col", [bx, by, 0.72], [bw + 0.06, bl, 0.72])
  # Lower body chassis (z = 0.24..0.84)
  _add_vis_box(parent, "bmw_lower_body", [bx, by, 0.54], [bw, bl - 0.06, 0.30], "bmw_paint")
  # Front hood (pointing South -Y toward garage door) & rear trunk (pointing North +Y)
  _add_vis_box(parent, "bmw_hood", [bx, by - 1.46, 0.74], [bw - 0.05, 0.78, 0.14], "bmw_paint")
  _add_vis_box(parent, "bmw_trunk", [bx, by + 1.66, 0.82], [bw - 0.06, 0.58, 0.16], "bmw_paint")
  # Cabin greenhouse & sunroof (height ~1.445 m)
  _add_vis_box(parent, "bmw_cabin", [bx, by + 0.15, 1.12], [bw - 0.16, 1.05, 0.28], "bmw_glass")
  _add_vis_box(parent, "bmw_roof", [bx, by + 0.18, 1.41], [bw - 0.20, 0.85, 0.03], "bmw_paint")
  _add_vis_box(parent, "bmw_sunroof", [bx, by - 0.10, 1.43], [0.42, 0.28, 0.01], "monitor_black")
  # BMW 330e front-left (driver-side, facing East +X when backed in) J1772 plug-in charge port!
  _add_vis_box(parent, "bmw_330e_charge_port", [bx + bw + 0.008, by - 1.25, 0.72], [0.008, 0.085, 0.075], "led_cyan")
  # Side mirrors (extending ~12 cm per side -> 2.07 m total width)
  for idx, sx in enumerate((-1.0, 1.0)):
    _add_vis_box(parent, f"bmw_mirror_{idx}", [bx + sx * (bw + 0.07), by - 0.78, 0.96], [0.08, 0.05, 0.055], "bmw_paint")
  # 4 wheels + silver alloy rims
  for idx, (sx, sy) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
    wx = bx + sx * (bw - 0.04)
    wy = by + sy * 1.42
    q_wh = euler_deg_to_quat(0.0, 90.0, 0.0)
    _add_vis_cyl(parent, f"bmw_tire_{idx}", [wx, wy, 0.33], 0.33, 0.11, "husky_black", quat=q_wh)
    _add_vis_cyl(parent, f"bmw_rim_{idx}", [wx + sx * 0.01, wy, 0.33], 0.22, 0.115, "server_silver", quat=q_wh)
  # Headlights (South) & Taillights (North)
  for idx, sx in enumerate((-0.62, 0.62)):
    _add_vis_box(parent, f"bmw_headlight_{idx}", [bx + sx, by - bl + 0.04, 0.68], [0.18, 0.03, 0.07], "table_white")
    _add_vis_box(parent, f"bmw_taillight_{idx}", [bx + sx, by + bl - 0.04, 0.82], [0.22, 0.03, 0.08], "valve_red")


def build_garage_spec(
    stage: int = 0,
    south_layout: int = 1,
    server_tier: int = 2,
    show_bmw: bool = True,
    show_zones: bool = True,
    show_vive_fov: bool = True,
    show_towel: bool = False,
) -> mujoco.MjSpec:
  """Builds the true 2-car Garage Digital Twin MjSpec (v4)."""
  textures = _ensure_garage_textures()
  layout = compute_stage_layout(
      stage=stage,
      south_layout=south_layout,
      server_tier=server_tier,
      show_towel=show_towel,
  )

  spec = mujoco.MjSpec()
  spec.modelname = "garage_digital_twin"
  spec.compiler.degree = False
  spec.compiler.autolimits = True

  spec.option.timestep = 0.002
  spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
  spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
  spec.option.impratio = 10.0

  spec.stat.center = [0.25, 0.15, 0.90]
  spec.stat.extent = 6.2
  spec.stat.meansize = 0.06

  spec.visual.headlight.diffuse = [0.64, 0.64, 0.64]
  spec.visual.headlight.ambient = [0.28, 0.28, 0.28]
  spec.visual.headlight.specular = [0.18, 0.18, 0.18]
  spec.visual.rgba.haze = [0.14, 0.16, 0.20, 1.0]
  spec.visual.global_.azimuth = 126.0
  spec.visual.global_.elevation = -28.0
  spec.visual.global_.offwidth = 1280
  spec.visual.global_.offheight = 800
  spec.visual.quality.shadowsize = 4096

  # ── Textures & Materials ────────────────────────────────────────────────
  sky = spec.add_texture(name="skybox", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX)
  sky.builtin = mujoco.mjtBuiltin.mjBUILTIN_GRADIENT
  sky.rgb1 = [0.32, 0.36, 0.42]
  sky.rgb2 = [0.08, 0.09, 0.11]
  sky.width = 256
  sky.height = 1536

  for tex_name, tex_path in [("epoxy_tex", textures["epoxy"]), ("towel_tex", textures["towel"]), ("slat_tex", textures["slat"])]:
    t = spec.add_texture(name=tex_name, type=mujoco.mjtTexture.mjTEXTURE_2D, file=str(tex_path))
    t.colorspace = mujoco.mjtColorSpace.mjCOLORSPACE_SRGB

  m_floor = spec.add_material(name="epoxy_floor", texuniform=True, texrepeat=[10, 10], roughness=0.35, reflectance=0.06)
  m_floor.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "epoxy_tex"
  m_towel = spec.add_material(name="striped_towel", texrepeat=[2, 1], roughness=0.92, metallic=0.0)
  m_towel.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "towel_tex"
  m_slat = spec.add_material(name="slatwall_mat", texuniform=True, texrepeat=[2, 2], roughness=0.65)
  m_slat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "slat_tex"

  mats = {
      "wall_grey": ([0.77, 0.80, 0.83, 1.0], 0.85, 0.0),
      "curb_grey": ([0.62, 0.64, 0.66, 1.0], 0.90, 0.0),
      "pipe_white": ([0.88, 0.89, 0.90, 1.0], 0.45, 0.25),
      "valve_red": ([0.78, 0.14, 0.14, 1.0], 0.50, 0.15),
      "husky_black": ([0.11, 0.12, 0.13, 1.0], 0.42, 0.65),
      "husky_wire": ([0.22, 0.23, 0.25, 1.0], 0.38, 0.75),
      "birch_plywood": ([0.82, 0.70, 0.52, 1.0], 0.72, 0.0),
      "desk_grey": ([0.48, 0.50, 0.52, 1.0], 0.55, 0.05),
      "desk_leg": ([0.84, 0.85, 0.86, 1.0], 0.35, 0.45),
      "server_silver": ([0.72, 0.74, 0.77, 1.0], 0.28, 0.82),
      "server_bezel": ([0.14, 0.16, 0.19, 1.0], 0.40, 0.45),
      "led_green": ([0.15, 0.92, 0.42, 1.0], 0.20, 0.0),
      "led_cyan": ([0.15, 0.78, 0.98, 1.0], 0.20, 0.0),
      "airflow_in": ([0.18, 0.62, 0.96, 0.50], 0.50, 0.0),
      "airflow_out": ([0.96, 0.42, 0.16, 0.50], 0.50, 0.0),
      "vive_body": ([0.13, 0.14, 0.16, 1.0], 0.25, 0.25),
      "vive_ray": ([0.20, 0.82, 0.98, 0.48], 0.40, 0.0),
      "vive_ray_edge": ([0.56, 0.36, 0.96, 0.26], 0.40, 0.0),
      "bmw_paint": ([0.24, 0.26, 0.29, 1.0], 0.18, 0.82),
      "bmw_glass": ([0.10, 0.13, 0.17, 0.85], 0.10, 0.25),
      "water_heater": ([0.92, 0.92, 0.90, 1.0], 0.38, 0.20),
      "turtle_green": ([0.22, 0.46, 0.18, 1.0], 0.85, 0.0),
      "bike_green": ([0.58, 0.86, 0.12, 1.0], 0.32, 0.50),
      "trash_blue": ([0.16, 0.44, 0.82, 1.0], 0.52, 0.0),
      "shoe_frame": ([0.12, 0.12, 0.14, 1.0], 0.48, 0.50),
      "shoe_shelf_mat": ([0.20, 0.20, 0.22, 1.0], 0.75, 0.0),
      "shoe_white": ([0.92, 0.92, 0.90, 1.0], 0.70, 0.0),
      "shoe_orange": ([0.90, 0.46, 0.18, 1.0], 0.70, 0.0),
      "shoe_navy": ([0.18, 0.26, 0.46, 1.0], 0.75, 0.0),
      "shoe_black": ([0.14, 0.15, 0.16, 1.0], 0.68, 0.0),
      "table_white": ([0.88, 0.88, 0.86, 1.0], 0.50, 0.10),
      "enclosure_blue": ([0.24, 0.30, 0.76, 1.0], 0.35, 0.55),
      "acrylic_clear": ([0.82, 0.88, 0.95, 0.22], 0.12, 0.05),
      "yellow_lid": ([0.95, 0.78, 0.10, 1.0], 0.42, 0.0),
      "globe_blue": ([0.22, 0.58, 0.88, 1.0], 0.35, 0.05),
      "bin_grey": ([0.52, 0.54, 0.56, 1.0], 0.55, 0.0),
      "tote_black": ([0.16, 0.17, 0.18, 1.0], 0.52, 0.0),
      "cardboard": ([0.72, 0.54, 0.34, 1.0], 0.88, 0.0),
      "sofa_grey": ([0.52, 0.50, 0.49, 1.0], 0.90, 0.0),
      "sofa_cushion": ([0.58, 0.56, 0.55, 1.0], 0.92, 0.0),
      "loveseat_charcoal": ([0.26, 0.27, 0.29, 1.0], 0.90, 0.0),
      "tripod_bronze": ([0.44, 0.34, 0.24, 1.0], 0.35, 0.65),
      "lamp_shade": ([0.88, 0.82, 0.72, 1.0], 0.85, 0.0),
      "stool_green": ([0.14, 0.42, 0.24, 1.0], 0.45, 0.45),
      "orange_fan": ([0.95, 0.38, 0.12, 1.0], 0.45, 0.0),
      "straw_hat": ([0.88, 0.80, 0.62, 1.0], 0.85, 0.0),
      "monitor_black": ([0.09, 0.10, 0.11, 1.0], 0.25, 0.20),
      "wood_desk": ([0.78, 0.63, 0.46, 1.0], 0.62, 0.0),
      "tent_fabric": ([0.22, 0.22, 0.24, 1.0], 0.85, 0.0),
      "zone_arena": ([0.16, 0.80, 0.42, 0.22], 0.85, 0.0),
      "zone_arena_border": ([0.16, 0.88, 0.46, 0.80], 0.50, 0.0),
      "zone_bmw": ([0.95, 0.62, 0.12, 0.16], 0.85, 0.0),
      "safety_tape": ([0.98, 0.84, 0.10, 0.92], 0.45, 0.0),
      "zone_vive": ([0.45, 0.30, 0.92, 0.10], 0.85, 0.0),
      "zone_dock": ([0.18, 0.72, 0.95, 0.32], 0.75, 0.0),
      "zone_trapped": ([0.92, 0.26, 0.22, 0.22], 0.80, 0.0),
      "axis_x": ([0.98, 0.20, 0.20, 1.0], 0.25, 0.0),
      "axis_y": ([0.18, 0.94, 0.34, 1.0], 0.25, 0.0),
      "axis_z": ([0.22, 0.56, 1.00, 1.0], 0.25, 0.0),
      "vive_ring_0": ([0.10, 0.98, 0.52, 0.95], 0.20, 0.0),
      "vive_ring_1": ([0.16, 0.84, 1.00, 0.95], 0.20, 0.0),
      "vive_ring_2": ([1.00, 0.72, 0.14, 0.95], 0.20, 0.0),
      "vive_ring_3": ([0.94, 0.30, 0.92, 0.95], 0.20, 0.0),
      "vive_trail_dot": ([0.18, 0.92, 0.98, 0.85], 0.25, 0.0),
      "vive_lh_live": ([0.62, 0.36, 1.00, 0.72], 0.20, 0.15),
  }
  for name, (rgba, rough, metal) in mats.items():
    spec.add_material(name=name, rgba=rgba, roughness=rough, metallic=metal)

  # ── Ceiling Garage Track Lights ─────────────────────────────────────────
  spec.worldbody.add_light(pos=[0.0, 0.0, 2.75], dir=[0.05, 0.15, -1.0], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, diffuse=[0.74, 0.74, 0.72])
  spec.worldbody.add_light(pos=[2.0, -2.0, 2.65], dir=[-0.35, 0.35, -1.0], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, diffuse=[0.42, 0.42, 0.44])

  # ── Epoxy Garage Floor ──────────────────────────────────────────────────
  spec.worldbody.add_geom(name="garage_floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0.0, 0.0, 0.05], material="epoxy_floor", condim=4, friction=[1.0, 0.02, 0.005])

  # ── Static Room Architecture (North Wall, East Wall, Husky #1 & #2, BMW) ─
  room = spec.worldbody.add_body(name="garage_room", pos=[0.0, 0.0, 0.0])
  rw = (WALL_EAST_X - WALL_WEST_X) * 0.5
  rmx = (WALL_EAST_X + WALL_WEST_X) * 0.5
  rd = (WALL_NORTH_Y - WALL_SOUTH_Y) * 0.5
  rmy = (WALL_NORTH_Y + WALL_SOUTH_Y) * 0.5

  # North Wall (y = +3.00 m) & East Wall (x = +2.60 m)
  _add_vis_box(room, "north_wall_vis", [rmx, WALL_NORTH_Y + 0.05, WALL_HEIGHT * 0.5], [rw + 0.1, 0.05, WALL_HEIGHT * 0.5], "wall_grey")
  _add_col_box(room, "north_wall_col", [rmx, WALL_NORTH_Y + 0.05, WALL_HEIGHT * 0.5], [rw + 0.1, 0.05, WALL_HEIGHT * 0.5])
  _add_vis_box(room, "east_wall_vis", [WALL_EAST_X + 0.05, rmy, WALL_HEIGHT * 0.5], [0.05, rd, WALL_HEIGHT * 0.5], "wall_grey")
  _add_col_box(room, "east_wall_col", [WALL_EAST_X + 0.05, rmy, WALL_HEIGHT * 0.5], [0.05, rd, WALL_HEIGHT * 0.5])
  # Subtle West boundary curb & South garage door threshold
  _add_vis_box(room, "west_curb", [WALL_WEST_X - 0.03, rmy, 0.06], [0.03, rd, 0.06], "curb_grey")
  _add_vis_box(room, "south_door_line", [rmx, WALL_SOUTH_Y, 0.004], [rw, 0.04, 0.004], "curb_grey")
  # Real concrete expansion joint running North-South right at BMW_LINE_X (-0.30m)
  _add_vis_box(room, "expansion_joint_ns", [BMW_LINE_X, rmy, 0.002], [0.012, rd, 0.002], "curb_grey")

  # North-West Landmarks (matching photo 1d870d75 left side!)
  # 1. House interior door
  _add_vis_box(room, "house_door", [-2.82, WALL_NORTH_Y - 0.02, 1.05], [0.22, 0.02, 1.05], "table_white")
  # 2. White American Standard Water Heater + silver exhaust flue
  _add_vis_cyl(room, "water_heater_tank", [-2.32, WALL_NORTH_Y - 0.34, 0.85], 0.27, 0.85, "water_heater")
  _add_vis_cyl(room, "water_heater_flue", [-2.32, WALL_NORTH_Y - 0.34, 2.20], 0.055, 0.52, "server_silver")
  # 3. Tall narrow black wire shelf beside water heater
  for idx, tz in enumerate((0.25, 0.65, 1.05, 1.45, 1.85)):
    _add_vis_box(room, f"narrow_shelf_t{idx}", [-1.72, WALL_NORTH_Y - 0.22, tz], [0.28, 0.20, 0.012], "husky_black")
  # 4. Fire sprinkler riser pipes & red sign behind Left Husky #2 (photo 1d870d75)
  for idx, px in enumerate((-0.02, 0.14)):
    _add_vis_cyl(room, f"sprinkler_pipe_{idx}", [px, WALL_NORTH_Y - 0.05, 1.38], 0.022, 1.35, "pipe_white")
  _add_vis_box(room, "sprinkler_sign", [-0.28, WALL_NORTH_Y - 0.02, 1.36], [0.12, 0.012, 0.06], "valve_red")

  # BOTH Assembled 77" Husky 5-Tier Racks Side-by-Side on North Wall (ALREADY BUILT!)
  _add_north_husky_rack(room, "husky2_left", HUSKY2_X, HUSKY_Y, server_tier=None)
  _add_north_husky_rack(room, "husky1_right", HUSKY1_X, HUSKY_Y, server_tier=server_tier if stage >= 1 else None)

  # Existing items ALREADY stored on Husky #2 (Left) & Husky #1 (Right) in photo 1d870d75!
  # Left Husky #2: yellow-lid black totes on Tier 1, metal tray Tier 2, green turtle plush on top!
  _add_vis_box(room, "h2_tote_1", [HUSKY2_X - 0.55, HUSKY_Y, 0.32], [0.28, 0.22, 0.16], "tote_black")
  _add_vis_box(room, "h2_tote_1_lid", [HUSKY2_X - 0.55, HUSKY_Y, 0.49], [0.29, 0.23, 0.018], "yellow_lid")
  _add_vis_box(room, "h2_metal_tray", [HUSKY2_X - 0.40, HUSKY_Y, 1.16], [0.22, 0.18, 0.08], "server_silver")
  _add_vis_box(room, "h2_turtle_plush", [HUSKY2_X - 0.45, HUSKY_Y - 0.05, 2.02], [0.22, 0.18, 0.12], "turtle_green")
  # Right Husky #1: globe, spools, brown tube, boxes, future PDU/switch on Tiers 3-5
  _add_vis_box(room, "h1_box_t1", [HUSKY1_X - 0.78, HUSKY_Y, 0.34], [0.18, 0.18, 0.18], "cardboard")
  room.add_geom(name="h1_globe", type=mujoco.mjtGeom.mjGEOM_SPHERE, pos=[HUSKY1_X + 0.18, HUSKY_Y, 1.24], size=[0.12], material="globe_blue", contype=0, conaffinity=0, group=2, density=0.0, mass=0.0)
  _add_vis_cyl(room, "h1_spool_1", [HUSKY1_X - 0.28, HUSKY_Y, 1.18], 0.075, 0.10, "table_white")
  _add_vis_cyl(room, "h1_spool_2", [HUSKY1_X - 0.10, HUSKY_Y, 1.18], 0.075, 0.10, "table_white")
  _add_vis_box(room, "h1_brown_tube", [HUSKY1_X + 0.25, HUSKY_Y, 1.54], [0.46, 0.04, 0.04], "cardboard")
  if stage >= 1:
    # Tier 3 switch/PDU + Tier 4 folded dust towel + storage boxes
    _add_vis_box(room, "h1_switch_pdu", [HUSKY1_X + 0.65, HUSKY_Y, 1.12], [0.20, 0.16, 0.045], "server_bezel")
    _add_vis_box(room, "h1_switch_led", [HUSKY1_X + 0.65, HUSKY_Y - 0.165, 1.12], [0.12, 0.004, 0.01], "led_cyan")
    _add_vis_box(room, "h1_towel_folded", [HUSKY1_X - 0.55, HUSKY_Y, 1.57], [0.20, 0.18, 0.07], "striped_towel")

  # ── East Wall Landmarks (North -> South along x = +2.60 m!) ─────────────
  # 1. Small Black 4-Tier Parts Shelf (ALREADY tucked neatly between Husky #1 & standing desk!)
  ps_x, ps_y = WALL_EAST_X - 0.20, 1.94
  _add_col_box(room, "parts_shelf_col", [ps_x, ps_y, 0.68], [0.18, 0.42, 0.68])
  for idx, (px, py) in enumerate(((-0.18, -0.42), (0.18, -0.42), (-0.18, 0.42), (0.18, 0.42))):
    _add_vis_box(room, f"ps_post_{idx}", [ps_x + px, ps_y + py, 0.68], [0.014, 0.014, 0.68], "husky_black")
  for idx, tz in enumerate((0.12, 0.48, 0.86, 1.28)):
    _add_vis_box(room, f"ps_tier_{idx}", [ps_x, ps_y, tz], [0.17, 0.41, 0.012], "husky_wire")
  for idx, by in enumerate((-0.24, 0.0, 0.24)):
    _add_vis_box(room, f"ps_bin_{idx}", [ps_x, ps_y + by, 0.98], [0.13, 0.09, 0.095], "bin_grey")
  _add_vis_box(room, "ps_straw_hat_1", [ps_x - 0.16, ps_y + 0.26, 1.42], [0.06, 0.18, 0.16], "straw_hat")
  _add_vis_box(room, "ps_straw_hat_2", [ps_x - 0.16, ps_y - 0.18, 1.42], [0.06, 0.18, 0.16], "straw_hat")

  # 2. Black Slatwall Panel + Fishing Rod above the 199.5cm x 60cm Standing Desk
  _add_vis_box(room, "slatwall_east", [WALL_EAST_X - 0.012, DESK_Y + 0.15, 1.56], [0.012, 1.28, 0.60], "slatwall_mat")
  _add_vis_box(room, "fishing_rod_east", [WALL_EAST_X - 0.035, DESK_Y + 0.15, 2.13], [0.008, 1.24, 0.008], "cardboard")

  # 3. Fixed Base Legs for the EXACT 199.5 cm x 60 cm Autonomous Standing Desk
  for idx, sy in enumerate((-1.0, 1.0)):
    ly = DESK_Y + sy * (DESK_LEN * 0.5 - 0.12)
    _add_vis_box(room, f"desk_foot_{idx}", [DESK_X, ly, 0.02], [DESK_DEPTH * 0.44, 0.04, 0.02], "desk_leg")
    _add_vis_box(room, f"desk_leg_lo_{idx}", [DESK_X, ly, 0.39], [0.045, 0.036, 0.37], "desk_leg")
    _add_col_box(room, f"desk_leg_col_{idx}", [DESK_X, ly, 0.39], [0.05, 0.04, 0.37])

  # 4. Black Shoe Shelf / Coat Rack Combo (ALREADY positioned along East Wall south of desk!)
  sh_x, sh_y = WALL_EAST_X - 0.18, -0.98
  _add_col_box(room, "shoe_shelf_col", [sh_x, sh_y, 0.42], [0.16, 0.43, 0.42])
  for idx, (px, py, ph) in enumerate(((-0.16, -0.43, 0.80), (-0.16, 0.43, 0.80), (0.16, -0.43, 1.72), (0.16, 0.43, 1.72))):
    _add_vis_box(room, f"sh_post_{idx}", [sh_x + px, sh_y + py, ph * 0.5], [0.012, 0.012, ph * 0.5], "shoe_frame")
  _add_vis_box(room, "sh_top_bar_1", [sh_x + 0.16, sh_y, 1.68], [0.012, 0.43, 0.012], "shoe_frame")
  _add_vis_box(room, "sh_top_bar_2", [sh_x + 0.16, sh_y, 1.50], [0.012, 0.43, 0.012], "shoe_frame")
  palette = ["shoe_white", "shoe_orange", "shoe_black", "shoe_navy"]
  for t_idx, tz in enumerate((0.12, 0.32, 0.52, 0.72)):
    _add_vis_box(room, f"sh_tier_{t_idx}", [sh_x, sh_y, tz], [0.15, 0.42, 0.008], "shoe_shelf_mat")
    if t_idx < 3:
      for s_idx, sy in enumerate((-0.28, -0.09, 0.10, 0.28)):
        ms = palette[(t_idx + s_idx) % len(palette)]
        _add_vis_box(room, f"sh_s{t_idx}_{s_idx}a", [sh_x, sh_y + sy - 0.032, tz + 0.045], [0.11, 0.026, 0.036], ms)
        _add_vis_box(room, f"sh_s{t_idx}_{s_idx}b", [sh_x, sh_y + sy + 0.032, tz + 0.045], [0.11, 0.026, 0.036], ms)

  # 5. Black 3D Printer Tent + Green Bike + Trash Bins near South Garage Door (photo 669cc947)
  _add_vis_box(room, "printer_tent_east", [WALL_EAST_X - 0.34, -1.82, 0.62], [0.32, 0.34, 0.62], "tent_fabric")
  _add_col_box(room, "printer_tent_col", [WALL_EAST_X - 0.34, -1.82, 0.62], [0.32, 0.34, 0.62])
  _add_vis_box(room, "trash_bin_blue", [WALL_EAST_X - 0.28, -2.42, 0.48], [0.24, 0.24, 0.48], "trash_blue")
  _add_col_box(room, "trash_bin_blue_col", [WALL_EAST_X - 0.28, -2.42, 0.48], [0.24, 0.24, 0.48])
  _add_vis_box(room, "trash_bin_black", [WALL_EAST_X - 0.28, -2.82, 0.48], [0.24, 0.24, 0.48], "husky_black")
  _add_col_box(room, "trash_bin_black_col", [WALL_EAST_X - 0.28, -2.82, 0.48], [0.24, 0.24, 0.48])
  # Green & Black mountain bikes beside trash bins near South Garage Door (photo IMG_8154)
  _add_vis_box(room, "bike_frame", [WALL_EAST_X - 0.66, -2.42, 0.62], [0.05, 0.42, 0.22], "bike_green", quat=euler_deg_to_quat(0.0, 0.0, 15.0))
  _add_col_box(room, "bike_col", [WALL_EAST_X - 0.66, -2.42, 0.50], [0.12, 0.42, 0.50])
  _add_vis_box(room, "bike_black_frame", [WALL_EAST_X - 0.48, -2.68, 0.64], [0.05, 0.46, 0.24], "husky_black", quat=euler_deg_to_quat(0.0, 0.0, 8.0))

  # Roommate's BMW 330e Sedan in West Bay
  if show_bmw:
    _add_bmw_sedan(room)

  # ── Floor Zone Overlays ─────────────────────────────────────────────────
  if show_zones:
    zones = spec.worldbody.add_body(name="floor_zones", pos=[0.0, 0.0, 0.0])
    # 1. Reserved BMW 330e Bay + Door-Swing & Charge-Port Buffer (strictly x in [-3.00, -0.30])
    bmw_zone_w = (BMW_LINE_X - WALL_WEST_X) * 0.5
    bmw_zone_cx = (BMW_LINE_X + WALL_WEST_X) * 0.5
    _add_vis_box(zones, "bmw_bay_pad", [bmw_zone_cx, -0.55, 0.0018], [bmw_zone_w, 2.40, 0.0018], "zone_bmw")
    # High-visibility yellow safety tape along center expansion joint (Stage 4+)
    tape_mat = "safety_tape" if stage >= 4 else "curb_grey"
    _add_vis_box(zones, "bmw_safety_tape", [BMW_LINE_X, -0.20, 0.003], [0.025, 2.75, 0.002], tape_mat)

    # 2. Dedicated Empty Center Robot Debugging & Calibration Arena (strictly East of BMW 330e!)
    acx, acy, ahw, ahd = arena_bounds_for_layout(south_layout)
    arena_mat = "zone_arena" if stage >= 4 else "zone_trapped"
    _add_vis_box(zones, "arena_pad", [acx, acy, 0.002], [ahw, ahd, 0.002], arena_mat)
    bt = 0.026
    _add_vis_box(zones, "arena_b_n", [acx, acy + ahd, 0.003], [ahw, bt, 0.002], "zone_arena_border")
    _add_vis_box(zones, "arena_b_s", [acx, acy - ahd, 0.003], [ahw, bt, 0.002], "zone_arena_border")
    _add_vis_box(zones, "arena_b_e", [acx + ahw, acy, 0.003], [bt, ahd, 0.002], "zone_arena_border")
    _add_vis_box(zones, "arena_b_w", [acx - ahw, acy, 0.003], [bt, ahd, 0.002], "zone_arena_border")

    # 3. Robot Parking / Charging Dock right beside 199.5cm x 60cm standing desk
    _add_vis_box(zones, "robot_dock_pad", [1.64, 0.42, 0.003], [0.30, 0.34, 0.002], "zone_dock")
    if show_vive_fov and stage >= 3:
      _add_vis_box(zones, "vive_vol_pad", [acx, acy, 0.0015], [ahw + 0.04, ahd + 0.10, 0.0015], "zone_vive")

  # ── Attach Real DragonBot + Planned 2x Base & Wrist HTC Vive Trackers ───
  robot_spec = mujoco.MjSpec.from_file(str(DRAGONBOT_XML))
  base_body = robot_spec.body("base_link")
  if base_body is not None:
    # Dual diagonal base trackers flush on TidyBot2 top-plate corners (front-left matches IMG_8159!)
    _add_vive_tracker_puck(base_body, "vive_tracker_base_a", [0.205, 0.200, 0.345])
    _add_vive_tracker_puck(base_body, "vive_tracker_base_b", [-0.205, -0.200, 0.345])
  wrist_body = robot_spec.body("link_5")
  if wrist_body is not None:
    _add_vive_tracker_puck(wrist_body, "vive_tracker_wrist", [0.0, 0.055, 0.0])
  spec.attach(robot_spec, frame=spec.worldbody.add_frame(name="dragonbot_root", pos=[0.0, 0.0, 0.0]), prefix="")

  # ── Helper to add mocap body ────────────────────────────────────────────
  def _add_mocap(name: str) -> mujoco.MjsBody:
    p = layout[name]
    b = spec.worldbody.add_body(name=name, pos=[p.x, p.y, p.z], quat=euler_deg_to_quat(p.roll, p.pitch, p.yaw))
    b.mocap = True
    return b

  # 1. Exact 199.5 cm x 60 cm Autonomous Standing Desk Top (East Wall)
  b_desk = _add_mocap("desk_top")
  _add_vis_box(b_desk, "desk_surface", [0.0, 0.0, 0.0], [DESK_DEPTH * 0.5, DESK_LEN * 0.5, 0.018], "desk_grey")
  for idx, sy in enumerate((-1.0, 1.0)):
    _add_vis_box(b_desk, f"desk_leg_hi_{idx}", [0.0, sy * (DESK_LEN * 0.5 - 0.12), -0.22], [0.038, 0.03, 0.22], "desk_leg")
  _add_vis_box(b_desk, "desk_keypad", [-DESK_DEPTH * 0.5 + 0.04, -0.28, -0.032], [0.025, 0.075, 0.014], "husky_black")
  _add_vis_box(b_desk, "desk_orange_fan", [0.06, -0.52, 0.13], [0.08, 0.11, 0.11], "orange_fan")
  _add_vis_box(b_desk, "desk_box", [0.04, 0.42, 0.08], [0.14, 0.18, 0.07], "cardboard")
  if stage >= 1:
    # Piper robot arm moved cleanly onto the 199.5cm workbench!
    _add_vis_box(b_desk, "desk_piper_arm", [0.0, -0.10, 0.09], [0.10, 0.18, 0.08], "husky_black")

  # 2. 8-GPU 4U Server Chassis (lengthwise on Husky #1)
  b_srv = _add_mocap("gpu_server")
  _add_vis_box(b_srv, "server_chassis", [0.0, 0.0, 0.0], [SERVER_L * 0.5, SERVER_W * 0.5, SERVER_H * 0.5], "server_silver")
  _add_vis_box(b_srv, "server_front", [-SERVER_L * 0.5 - 0.008, 0.0, 0.0], [0.008, SERVER_W * 0.48, SERVER_H * 0.46], "server_bezel")
  _add_vis_box(b_srv, "server_rear", [SERVER_L * 0.5 + 0.006, 0.0, 0.0], [0.006, SERVER_W * 0.46, SERVER_H * 0.44], "husky_black")
  for idx in range(8):
    ly = -0.15 + idx * (0.30 / 7.0)
    _add_vis_box(b_srv, f"srv_led_{idx}", [-SERVER_L * 0.5 - 0.017, ly, 0.04], [0.003, 0.010, 0.012], "led_green" if idx % 2 == 0 else "led_cyan")
  if show_zones and stage >= 1:
    _add_vis_box(b_srv, "srv_air_in", [-SERVER_L * 0.5 - 0.10, 0.0, 0.0], [0.07, 0.14, 0.015], "airflow_in")
    _add_vis_box(b_srv, "srv_air_out", [SERVER_L * 0.5 + 0.12, 0.0, 0.0], [0.09, 0.14, 0.015], "airflow_out")
  elif stage == 0:
    # Yellow/teal/black striped towel draped on right half of 8-GPU server on Husky #1 Tier 1 (IMG_8155!)
    _add_vis_box(b_srv, "srv_towel_drape", [0.16, -0.02, SERVER_H * 0.5 + 0.02], [0.22, 0.24, 0.025], "striped_towel")

  # 3. White PC Tower Case (photo b9ddfb33)
  b_pc = _add_mocap("white_pc")
  _add_vis_box(b_pc, "wpc_body", [0.0, 0.0, 0.0], [0.23, 0.12, 0.24], "table_white")
  for idx, fz in enumerate((-0.11, 0.0, 0.11)):
    _add_vis_cyl(b_pc, f"wpc_fan_{idx}", [-0.232, 0.0, fz], 0.048, 0.006, "husky_wire", quat=euler_deg_to_quat(0.0, 90.0, 0.0))

  # 4. Bambu A1 Mini 3D Printer in Blue Acrylic Enclosure (photo 1d870d75)
  b_enc = _add_mocap("printer_enclosure")
  ew, ed, eh = 0.25, 0.22, 0.42
  for idx, (ex, ey) in enumerate(((-ew, -ed), (ew, -ed), (-ew, ed), (ew, ed))):
    _add_vis_box(b_enc, f"enc_p_{idx}", [ex, ey, eh * 0.5], [0.015, 0.015, eh * 0.5], "enclosure_blue")
  _add_vis_box(b_enc, "enc_box", [0.0, 0.0, eh * 0.5], [ew - 0.01, ed - 0.01, eh * 0.46], "acrylic_clear")
  _add_vis_box(b_enc, "enc_a1_base", [-0.04, 0.0, 0.05], [0.13, 0.12, 0.04], "desk_leg")
  _add_vis_box(b_enc, "enc_a1_arm", [0.0, 0.0, 0.22], [0.12, 0.03, 0.03], "desk_leg")

  # 5. White Metal Table (holding lamps beside East printer tent, photo IMG_8156)
  b_wt = _add_mocap("white_table")
  tw, td, th = 0.42, 0.26, 0.76
  _add_col_box(b_wt, "wt_col", [0.0, 0.0, th * 0.5], [tw, td, th * 0.5])
  _add_vis_box(b_wt, "wt_top", [0.0, 0.0, th], [tw, td, 0.016], "table_white")
  for idx, (lx, ly) in enumerate(((-tw + 0.03, -td + 0.03), (tw - 0.03, -td + 0.03), (-tw + 0.03, td - 0.03), (tw - 0.03, td - 0.03))):
    _add_vis_box(b_wt, f"wt_leg_{idx}", [lx, ly, th * 0.5], [0.016, 0.016, th * 0.5], "table_white")
  # Table lamp & tall arched floor lamp beside the white table (photos IMG_8154 & IMG_8156)
  _add_vis_cyl(b_wt, "wt_lamp_base", [-0.14, 0.02, th + 0.03], 0.07, 0.02, "wood_desk")
  _add_vis_cyl(b_wt, "wt_lamp_shade", [-0.14, 0.02, th + 0.26], 0.09, 0.16, "lamp_shade")
  _add_vis_cyl(b_wt, "wt_floor_lamp", [-0.34, -0.05, 0.88], 0.014, 0.88, "server_silver")
  _add_vis_cyl(b_wt, "wt_floor_shade", [-0.34, -0.05, 1.56], 0.14, 0.12, "lamp_shade")

  # 6. Small Grey Side Table (with Piper arm on top in Stage 0, photo 5948f1c3)
  b_gt = _add_mocap("grey_side_table")
  _add_vis_box(b_gt, "gt_top", [0.0, 0.0, 0.68], [0.24, 0.38, 0.015], "desk_grey")
  _add_vis_cyl(b_gt, "gt_post", [0.0, 0.0, 0.34], 0.025, 0.34, "desk_grey")
  _add_vis_box(b_gt, "gt_base", [0.0, 0.0, 0.015], [0.20, 0.30, 0.015], "desk_grey")
  _add_vis_box(b_gt, "gt_piper", [0.0, 0.14, 0.76], [0.10, 0.16, 0.07], "husky_black")

  # 7. White 3-Tier Rolling Cart
  b_rc = _add_mocap("rolling_cart")
  for idx, tz in enumerate((0.14, 0.44, 0.72)):
    _add_vis_box(b_rc, f"rc_t{idx}", [0.0, 0.0, tz], [0.21, 0.16, 0.035], "table_white")
  for idx, sx in enumerate((-0.20, 0.20)):
    _add_vis_box(b_rc, f"rc_b{idx}", [sx, 0.0, 0.42], [0.012, 0.012, 0.38], "desk_leg")

  # 8. Exact IKEA Soderhamn 1m x 1m Corner Modular Sofa + Small Wooden Slatted Stool
  b_sofa = _add_mocap("sofa")
  sfw, sfd, sfh = SOFA_W * 0.5, SOFA_D * 0.5, SOFA_H
  _add_col_box(b_sofa, "sofa_col", [0.0, 0.0, sfh * 0.48], [sfw, sfd, sfh * 0.48])
  for idx, (lx, ly) in enumerate(((-sfw + 0.08, -sfd + 0.08), (sfw - 0.08, -sfd + 0.08), (-sfw + 0.08, sfd - 0.08), (sfw - 0.08, sfd - 0.08))):
    _add_vis_cyl(b_sofa, f"sofa_leg_{idx}", [lx, ly, 0.07], 0.014, 0.07, "server_silver")
  _add_vis_box(b_sofa, "sofa_base", [0.0, 0.0, 0.20], [sfw - 0.02, sfd - 0.02, 0.06], "sofa_grey")
  _add_vis_box(b_sofa, "sofa_seat", [0.04, 0.04, 0.33], [sfw - 0.06, sfd - 0.06, 0.085], "sofa_cushion")
  _add_vis_box(b_sofa, "sofa_back_x", [-sfw + 0.055, 0.0, 0.52], [0.05, sfd - 0.02, 0.31], "sofa_grey")
  _add_vis_box(b_sofa, "sofa_back_y", [0.0, -sfd + 0.055, 0.52], [sfw - 0.02, 0.05, 0.31], "sofa_grey")
  _add_vis_box(b_sofa, "sofa_pillow_big", [-0.10, -0.10, 0.58], [0.34, 0.12, 0.21], "sofa_cushion", quat=euler_deg_to_quat(14.0, 0.0, 45.0))

  # 8b. Compact 2-Seater Charcoal Loveseat Sofa (photo IMG_8154 bottom-right!)
  b_ls = _add_mocap("loveseat")
  lsw, lsd, lsh = LOVESEAT_W * 0.5, LOVESEAT_D * 0.5, LOVESEAT_H
  _add_col_box(b_ls, "ls_col", [0.0, 0.0, lsh * 0.48], [lsw, lsd, lsh * 0.48])
  for idx, (lx, ly) in enumerate(((-lsw + 0.06, -lsd + 0.06), (lsw - 0.06, -lsd + 0.06), (-lsw + 0.06, lsd - 0.06), (lsw - 0.06, lsd - 0.06))):
    _add_vis_cyl(b_ls, f"ls_leg_{idx}", [lx, ly, 0.11], 0.015, 0.11, "husky_black")
  _add_vis_box(b_ls, "ls_seat", [0.0, 0.03, 0.30], [lsw - 0.06, lsd - 0.06, 0.10], "loveseat_charcoal")
  _add_vis_box(b_ls, "ls_back", [0.0, -lsd + 0.10, 0.54], [lsw - 0.04, 0.10, 0.22], "loveseat_charcoal")
  _add_vis_box(b_ls, "ls_arm_l", [-lsw + 0.06, 0.0, 0.42], [0.06, lsd - 0.02, 0.18], "loveseat_charcoal")
  _add_vis_box(b_ls, "ls_arm_r", [lsw - 0.06, 0.0, 0.42], [0.06, lsd - 0.02, 0.18], "loveseat_charcoal")

  b_stool = _add_mocap("wood_stool")
  _add_col_box(b_stool, "stool_col", [0.0, 0.0, 0.24], [0.22, 0.18, 0.24])
  _add_vis_box(b_stool, "stool_top", [0.0, 0.0, 0.46], [0.22, 0.18, 0.015], "wood_desk")
  _add_vis_box(b_stool, "stool_mid", [0.0, 0.0, 0.26], [0.20, 0.16, 0.012], "wood_desk")
  for idx, (sx, sy) in enumerate(((-0.21, -0.17), (0.21, -0.17), (-0.21, 0.17), (0.21, 0.17))):
    _add_vis_box(b_stool, f"stool_leg_{idx}", [sx, sy, 0.23], [0.012, 0.012, 0.23], "stool_green")

  # 9. Wooden Command Desk (1.36m x 0.66m) + Black Monitor + Laptop + Office Chair (photo 1d870d75)
  b_wd = _add_mocap("wood_desk")
  wdw, wdd = WOOD_DESK_W * 0.5, WOOD_DESK_D * 0.5
  _add_col_box(b_wd, "wd_col", [0.0, 0.0, 0.38], [wdw, wdd, 0.38])
  _add_vis_box(b_wd, "wd_top", [0.0, 0.0, 0.75], [wdw, wdd, 0.018], "wood_desk")
  for idx, sx in enumerate((-1.0, 1.0)):
    _add_vis_box(b_wd, f"wd_leg_{idx}", [sx * (wdw - 0.09), 0.0, 0.37], [0.032, 0.04, 0.37], "table_white")
    _add_vis_box(b_wd, f"wd_foot_{idx}", [sx * (wdw - 0.09), 0.0, 0.02], [0.035, wdd * 0.85, 0.02], "table_white")
  # Angled black monitor (South end) + laptop (center) + keyboard & SpaceMouse (North end, photo IMG_8156!)
  _add_vis_box(b_wd, "wd_monitor", [-0.46, 0.04, 1.06], [0.28, 0.024, 0.19], "monitor_black", quat=euler_deg_to_quat(0.0, 0.0, 28.0))
  _add_vis_box(b_wd, "wd_mon_stand", [-0.50, 0.08, 0.86], [0.06, 0.04, 0.10], "husky_black")
  _add_vis_box(b_wd, "wd_laptop_base", [-0.04, 0.06, 0.775], [0.16, 0.11, 0.008], "server_bezel")
  _add_vis_box(b_wd, "wd_laptop_scr", [-0.04, 0.16, 0.87], [0.16, 0.008, 0.10], "monitor_black", quat=euler_deg_to_quat(15.0, 0.0, 0.0))
  _add_vis_box(b_wd, "wd_keyboard", [0.36, -0.04, 0.776], [0.18, 0.065, 0.008], "server_bezel")
  _add_vis_cyl(b_wd, "wd_spacemouse", [0.54, 0.14, 0.79], 0.036, 0.022, "husky_black")

  b_ch = _add_mocap("office_chair")
  _add_col_box(b_ch, "ch_col", [0.0, 0.0, 0.42], [0.25, 0.25, 0.42])
  _add_vis_cyl(b_ch, "ch_base", [0.0, 0.0, 0.08], 0.28, 0.03, "server_silver")
  _add_vis_cyl(b_ch, "ch_stem", [0.0, 0.0, 0.26], 0.028, 0.18, "husky_black")
  _add_vis_box(b_ch, "ch_seat", [0.0, 0.0, 0.46], [0.24, 0.23, 0.035], "desk_grey")
  _add_vis_box(b_ch, "ch_back", [0.0, -0.22, 0.76], [0.23, 0.035, 0.28], "desk_grey")

  # 10. Yellow/Teal Striped Dust Towel over DragonBot
  b_towel = _add_mocap("robot_towel")
  _add_vis_box(b_towel, "towel_lo", [0.0, 0.0, 0.30], [0.29, 0.28, 0.24], "striped_towel")
  _add_vis_box(b_towel, "towel_mid", [0.0, 0.0, 0.56], [0.24, 0.22, 0.14], "striped_towel")
  _add_vis_box(b_towel, "towel_top", [0.0, 0.0, 0.72], [0.16, 0.14, 0.06], "striped_towel")

  # 11. ALL 4 HTC Vive Base Stations on Tripods (exact real heights & bronze/black styles!)
  for vname, _, _, _, vh, vstyle in vive_station_poses(south_layout, stage=stage):
    _add_vive_station_tripod(_add_mocap(vname), vname, show_fov=show_vive_fov, height_m=vh, tripod_style=vstyle)
  _add_vive_tracker_puck(_add_mocap("vive_tracker_shelf"), "vt_shelf", [0.0, 0.0, 0.0])
  b_wand = _add_mocap("vive_tracker_wand")
  _add_vis_cyl(b_wand, "vt_wand_h", [0.0, 0.0, 0.0], 0.012, 0.09, "husky_black", quat=euler_deg_to_quat(0.0, 90.0, 0.0))
  _add_vive_tracker_puck(b_wand, "vt_wand", [0.09, 0.0, 0.012])

  # 12. Live Real-Time HTC Vive 3D Trackers, Solved Base Stations & 3D Motion Trail
  for idx in range(4):
    b_live = spec.worldbody.add_body(name=f"live_vive_tracker_{idx}", pos=[0.0, 0.0, -5.0])
    b_live.mocap = True
    _add_live_vive_tracker_body(b_live, idx)

  for idx in range(4):
    b_lh = spec.worldbody.add_body(name=f"live_vive_lh_{idx}", pos=[0.0, 0.0, -5.0])
    b_lh.mocap = True
    _add_vis_box(b_lh, f"live_lh_box_{idx}", [0.0, 0.0, 0.0], [0.045, 0.048, 0.048], "vive_lh_live")
    _add_vis_cyl(b_lh, f"live_lh_ray_{idx}", [0.0, 0.0, -0.35], 0.006, 0.35, "vive_ray")

  for idx in range(12):
    b_dot = spec.worldbody.add_body(name=f"live_vive_trail_{idx}", pos=[0.0, 0.0, -5.0])
    b_dot.mocap = True
    b_dot.add_geom(
        name=f"live_trail_g_{idx}",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=[0.011],
        material="vive_trail_dot",
        contype=0,
        conaffinity=0,
        group=2,
        density=0.0,
        mass=0.0,
    )

  # Dual-tracker rigid-body baseline midpoint + heading arrow (visible when 2 trackers lock)
  b_fused = spec.worldbody.add_body(name="live_vive_fused_pose", pos=[0.0, 0.0, -5.0])
  b_fused.mocap = True
  _add_vis_cyl(b_fused, "live_fused_ring", [0.0, 0.0, 0.0], 0.065, 0.008, "vive_ring_2")
  _add_vis_cyl(b_fused, "live_fused_fwd", [0.14, 0.0, 0.01], 0.008, 0.14, "vive_ring_2", quat=euler_deg_to_quat(0.0, 90.0, 0.0))
  _add_vis_box(b_fused, "live_fused_tip", [0.28, 0.0, 0.01], [0.025, 0.025, 0.012], "vive_ring_2", quat=euler_deg_to_quat(0.0, 0.0, 45.0))

  # ── Preset Cameras Matching Your Actual Photos + Architectural Views ────
  # 0. Over-desk view of Sideways-West orange desk, DragonBot & Vive trackers (matches IMG_8156!)
  spec.worldbody.add_camera(
      name="wood_desk_vive_cam",
      pos=[-0.72, -1.78, 1.52],
      xyaxes=[0.0, -1.0, 0.0, 0.44, 0.0, 0.90],
      fovy=58.0,
  )
  # 1. Wide panorama looking East across all 4 Vive tripods, DragonBot & orange desk (matches IMG_8154!)
  spec.worldbody.add_camera(
      name="panorama_east_cam",
      pos=[-1.25, -0.45, 1.48],
      xyaxes=[0.0, -1.0, 0.0, 0.16, 0.0, 0.987],
      fovy=66.0,
  )
  # 1. Isometric overview of full 2-car garage (from SW/South looking NE)
  spec.worldbody.add_camera(
      name="isometric_overview",
      pos=[-1.60, -4.60, 3.60],
      xyaxes=[0.90, -0.44, 0.0, 0.22, 0.45, 0.87],
      fovy=52.0,
  )
  # 2. Exact front garage photo angle (matches photo 1d870d75 looking North past BMW!)
  spec.worldbody.add_camera(
      name="bmw_front_cam",
      pos=[-0.15, -3.20, 1.48],
      xyaxes=[1.0, 0.0, 0.0, 0.0, 0.12, 0.993],
      fovy=58.0,
  )
  # 3. East slatwall & 199.5cm x 60cm standing desk photo angle (matches photo 332d6b2f!)
  spec.worldbody.add_camera(
      name="east_slatwall_cam",
      pos=[-0.60, 0.40, 1.42],
      xyaxes=[0.0, -1.0, 0.0, -0.10, 0.0, 0.995],
      fovy=56.0,
  )
  # 4. Architectural top-down 2-car garage floorplan
  spec.worldbody.add_camera(
      name="top_down_plan",
      pos=[-0.15, 0.0, 7.65],
      xyaxes=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
      fovy=50.0,
  )

  return spec

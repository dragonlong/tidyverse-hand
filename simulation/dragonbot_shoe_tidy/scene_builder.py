"""Procedural MjSpec scene for Dragonbot mobile shoe-tidying manipulation.

Scene layout:
  - Dragonbot (TidyBot2 base + YAM v1 arm + Aero Hand Right) starts at origin.
  - A flipped (upside-down) left blue-stripe sneaker lies on the floor at
    DEFAULT_FLOOR_SHOE_XY with room yaw.
  - A 2-tier wooden shoe shelf stands across the room holding:
      * Lower tier (z = 0.14 m): olive/gold pair + checkerboard pair
      * Upper tier (z = 0.40 m): matching right blue-stripe sneaker at
        RIGHT_SHOE_SLOT_XY, with an open target slot immediately next to it
        at LEFT_SHOE_TARGET_XY, plus a checkerboard pair on the far side.
"""

from __future__ import annotations

import math
from pathlib import Path
import mujoco
import numpy as np

from shoe_assets import ASSETS_DIR, SHOE_TOTAL_H, ensure_shoe_assets

_HERE = Path(__file__).resolve().parent
DRAGONBOT_XML = _HERE.parent / "dragonbot" / "dragonbot.xml"

# Shoe shelf geometry (open front facing -X toward the room)
SHELF_X = 1.42
SHELF_Y = 0.44
SHELF_HALF_X = 0.16     # front edge at x = 1.26 m, back at x = 1.58 m
SHELF_HALF_Y = 0.44     # spans y in [0.00, 0.88]
SHELF_THICKNESS = 0.022
LOWER_TIER_Z = 0.14
UPPER_TIER_Z = 0.40     # ergonomic shelf height for YAM + Aero Hand

# Target matching pair on upper tier (toes facing +X into shelf)
# Wearer's right shoe on -Y side, wearer's left shoe slot on +Y side (+11.5 cm)
RIGHT_SHOE_SLOT_XY = (1.39, 0.18)
LEFT_SHOE_TARGET_XY = (1.39, 0.305)

# Default flipped left shoe start pose on the floor (away from shelf!)
DEFAULT_FLOOR_SHOE_XY = (0.68, -0.42)
DEFAULT_FLOOR_SHOE_YAW_DEG = -18.0

SHOE_MASS = 0.090  # 90 g lightweight canvas sneaker


def _euler_zyx_to_quat(roll: float, pitch: float, yaw: float) -> list[float]:
  """Converts intrinsic ZYX (yaw, pitch, roll) radians to MuJoCo [w, x, y, z]."""
  cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
  cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
  cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
  return [
      cr * cp * cy + sr * sp * sy,
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
  ]


def _add_shoe_body(
    spec: mujoco.MjSpec,
    name: str,
    side: str,
    mat_name: str,
    pos: list[float],
    quat: list[float],
    movable: bool = False,
) -> None:
  """Adds a left or right textured sneaker body (visual + 2-part convex hull)."""
  body = spec.worldbody.add_body(name=name, pos=pos, quat=quat)
  if movable:
    body.add_freejoint(name=f"{name}_freejoint")

  body.add_geom(
      name=f"{name}_vis",
      type=mujoco.mjtGeom.mjGEOM_MESH,
      meshname=f"sneaker_{side}_vis",
      material=mat_name,
      contype=0,
      conaffinity=0,
      group=2,
      density=0.0,
      mass=0.0,
  )
  col_rgba = [0.22, 0.55, 0.92, 0.45] if movable else [0.35, 0.65, 0.45, 0.40]
  for part, mass_frac in (("rear", 0.52), ("front", 0.48)):
    body.add_geom(
        name=f"{name}_col_{part}",
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname=f"sneaker_{side}_col_{part}",
        mass=SHOE_MASS * mass_frac,
        condim=4,
        friction=[1.25, 0.03, 0.005],
        solref=[0.005, 1.0],
        solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
        rgba=col_rgba,
        group=3,
    )


def build_shoe_tidy_spec(
    floor_shoe_xy: tuple[float, float] = DEFAULT_FLOOR_SHOE_XY,
    floor_shoe_yaw_deg: float = DEFAULT_FLOOR_SHOE_YAW_DEG,
) -> mujoco.MjSpec:
  """Builds the Dragonbot mobile shoe-arrangement MjSpec."""
  assets = ensure_shoe_assets()

  spec = mujoco.MjSpec()
  spec.modelname = "dragonbot_shoe_tidy"
  spec.compiler.degree = False
  spec.compiler.autolimits = True

  spec.option.timestep = 0.002
  spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
  spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
  spec.option.impratio = 10.0

  spec.stat.center = [0.70, 0.05, 0.35]
  spec.stat.extent = 2.2
  spec.stat.meansize = 0.05

  spec.visual.headlight.diffuse = [0.68, 0.68, 0.68]
  spec.visual.headlight.ambient = [0.24, 0.24, 0.24]
  spec.visual.headlight.specular = [0.15, 0.15, 0.15]
  spec.visual.rgba.haze = [0.15, 0.20, 0.28, 1.0]
  spec.visual.global_.azimuth = 140.0
  spec.visual.global_.elevation = -24.0
  spec.visual.quality.shadowsize = 4096

  # Skybox & garage/entryway tile floor
  sky = spec.add_texture(name="skybox", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX)
  sky.builtin = mujoco.mjtBuiltin.mjBUILTIN_GRADIENT
  sky.rgb1 = [0.42, 0.56, 0.72]
  sky.rgb2 = [0.06, 0.08, 0.11]
  sky.width = 512
  sky.height = 3072

  grid = spec.add_texture(name="groundplane", type=mujoco.mjtTexture.mjTEXTURE_2D)
  grid.builtin = mujoco.mjtBuiltin.mjBUILTIN_CHECKER
  grid.mark = mujoco.mjtMark.mjMARK_EDGE
  grid.rgb1 = [0.34, 0.36, 0.39]
  grid.rgb2 = [0.28, 0.30, 0.33]
  grid.markrgb = [0.52, 0.54, 0.58]
  grid.width = 300
  grid.height = 300

  mat_floor = spec.add_material(name="groundplane", texuniform=True, texrepeat=[4, 4], reflectance=0.08)
  mat_floor.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "groundplane"

  spec.add_material(name="shelf_wood", rgba=[0.74, 0.56, 0.38, 1.0], roughness=0.68)
  spec.add_material(name="shelf_frame", rgba=[0.18, 0.20, 0.23, 1.0], metallic=0.5, roughness=0.45)
  spec.add_material(name="target_mat", rgba=[0.18, 0.76, 0.42, 0.45], roughness=0.8)

  # Register sneaker meshes & textures
  for side in ("left", "right"):
    spec.add_mesh(name=f"sneaker_{side}_vis", file=str(assets[f"{side}_vis"]))
    spec.add_mesh(name=f"sneaker_{side}_col_rear", file=str(assets[f"{side}_col_rear"]), maxhullvert=64)
    spec.add_mesh(name=f"sneaker_{side}_col_front", file=str(assets[f"{side}_col_front"]), maxhullvert=64)

  for key, mat_name in [
      ("tex_blue", "sneaker_blue_stripe"),
      ("tex_checker", "sneaker_checker"),
      ("tex_olive", "sneaker_olive"),
  ]:
    tex = spec.add_texture(
        name=mat_name,
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        file=str(assets[key]),
    )
    tex.colorspace = mujoco.mjtColorSpace.mjCOLORSPACE_SRGB
    mat = spec.add_material(name=mat_name, roughness=0.72, metallic=0.0)
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = mat_name

  # Lights & floor
  spec.worldbody.add_light(
      pos=[0.5, -0.8, 2.8],
      dir=[0.1, 0.2, -1.0],
      type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
      diffuse=[0.75, 0.75, 0.75],
  )
  spec.worldbody.add_light(
      pos=[1.8, 1.4, 2.4],
      dir=[-0.4, -0.4, -1.0],
      type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
      diffuse=[0.35, 0.35, 0.35],
  )
  spec.worldbody.add_geom(
      name="floor",
      type=mujoco.mjtGeom.mjGEOM_PLANE,
      size=[0.0, 0.0, 0.05],
      material="groundplane",
      condim=4,
      friction=[1.0, 0.02, 0.005],
  )

  # Attach Dragonbot (TidyBot2 + YAM v1 + Aero Hand)
  robot_spec = mujoco.MjSpec.from_file(str(DRAGONBOT_XML))
  robot_frame = spec.worldbody.add_frame(name="dragonbot_root", pos=[0.0, 0.0, 0.0])
  spec.attach(robot_spec, frame=robot_frame, prefix="")

  # ── 2-Tier Shoe Shelf (open top & front for clean arm placement) ────────
  shelf = spec.worldbody.add_body(name="shoe_shelf", pos=[SHELF_X, SHELF_Y, 0.0])

  for tier_name, tier_z in [("lower", LOWER_TIER_Z), ("upper", UPPER_TIER_Z)]:
    z_mid = tier_z - SHELF_THICKNESS / 2.0
    shelf.add_geom(
        name=f"shelf_{tier_name}_vis",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, 0.0, z_mid],
        size=[SHELF_HALF_X, SHELF_HALF_Y, SHELF_THICKNESS / 2.0],
        material="shelf_wood",
        contype=0,
        conaffinity=0,
        group=2,
        density=0.0,
        mass=0.0,
    )
    shelf.add_geom(
        name=f"shelf_{tier_name}_col",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, 0.0, z_mid],
        size=[SHELF_HALF_X, SHELF_HALF_Y, SHELF_THICKNESS / 2.0],
        condim=4,
        friction=[0.95, 0.02, 0.005],
        solref=[0.005, 1.0],
        solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
        rgba=[0.6, 0.45, 0.3, 0.40],
        group=3,
    )

  # Four vertical metal corner posts + back lip rail on upper tier
  post_h = UPPER_TIER_Z
  for idx, (sx, sy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
    px = sx * (SHELF_HALF_X - 0.015)
    py = sy * (SHELF_HALF_Y - 0.015)
    shelf.add_geom(
        name=f"shelf_post_{idx}_vis",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[px, py, post_h / 2.0],
        size=[0.014, 0.014, post_h / 2.0],
        material="shelf_frame",
        contype=0,
        conaffinity=0,
        group=2,
        density=0.0,
        mass=0.0,
    )
    shelf.add_geom(
        name=f"shelf_post_{idx}_col",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[px, py, post_h / 2.0],
        size=[0.014, 0.014, post_h / 2.0],
        rgba=[0.3, 0.3, 0.35, 0.40],
        group=3,
    )

  # Subtle back stop rail behind upper tier
  shelf.add_geom(
      name="shelf_back_rail_vis",
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[SHELF_HALF_X - 0.012, 0.0, UPPER_TIER_Z + 0.028],
      size=[0.008, SHELF_HALF_Y - 0.015, 0.028],
      material="shelf_frame",
      contype=0,
      conaffinity=0,
      group=2,
      density=0.0,
      mass=0.0,
  )
  shelf.add_geom(
      name="shelf_back_rail_col",
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[SHELF_HALF_X - 0.012, 0.0, UPPER_TIER_Z + 0.028],
      size=[0.008, SHELF_HALF_Y - 0.015, 0.028],
      rgba=[0.3, 0.3, 0.35, 0.40],
      group=3,
  )

  # Subtle green slot mat on upper tier next to the matching right shoe
  spec.worldbody.add_geom(
      name="left_shoe_slot_mat",
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[LEFT_SHOE_TARGET_XY[0], LEFT_SHOE_TARGET_XY[1], UPPER_TIER_Z + 0.0008],
      size=[0.115, 0.044, 0.0008],
      material="target_mat",
      contype=0,
      conaffinity=0,
      group=2,
      density=0.0,
      mass=0.0,
  )
  spec.worldbody.add_site(
      name="shoe_target_site",
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[LEFT_SHOE_TARGET_XY[0], LEFT_SHOE_TARGET_XY[1], UPPER_TIER_Z + 0.02],
      size=[0.11, 0.04, 0.02],
      rgba=[0.15, 0.85, 0.40, 0.30],
      group=4,
  )

  # ── Shoes on the shelf ──────────────────────────────────────────────────
  # 1. Matching RIGHT blue-stripe sneaker on upper tier (toes pointing +X)
  _add_shoe_body(
      spec,
      name="right_shoe_blue",
      side="right",
      mat_name="sneaker_blue_stripe",
      pos=[RIGHT_SHOE_SLOT_XY[0], RIGHT_SHOE_SLOT_XY[1], UPPER_TIER_Z],
      quat=[1.0, 0.0, 0.0, 0.0],
      movable=False,
  )
  # 2. Distractor pair on upper tier far +Y side (Olive/Gold pair — clearly different texture)
  _add_shoe_body(
      spec,
      name="right_shoe_olive_upper",
      side="right",
      mat_name="sneaker_olive",
      pos=[1.39, 0.62, UPPER_TIER_Z],
      quat=[1.0, 0.0, 0.0, 0.0],
      movable=False,
  )
  _add_shoe_body(
      spec,
      name="left_shoe_olive_upper",
      side="left",
      mat_name="sneaker_olive",
      pos=[1.39, 0.73, UPPER_TIER_Z],
      quat=[1.0, 0.0, 0.0, 0.0],
      movable=False,
  )
  # 3. Distractor pairs on lower tier (Checkerboard + Olive)
  _add_shoe_body(
      spec,
      name="right_shoe_checker_lower",
      side="right",
      mat_name="sneaker_checker",
      pos=[1.39, 0.16, LOWER_TIER_Z],
      quat=[1.0, 0.0, 0.0, 0.0],
      movable=False,
  )
  _add_shoe_body(
      spec,
      name="left_shoe_checker_lower",
      side="left",
      mat_name="sneaker_checker",
      pos=[1.39, 0.27, LOWER_TIER_Z],
      quat=[1.0, 0.0, 0.0, 0.0],
      movable=False,
  )
  _add_shoe_body(
      spec,
      name="right_shoe_olive_lower",
      side="right",
      mat_name="sneaker_olive",
      pos=[1.39, 0.56, LOWER_TIER_Z],
      quat=[1.0, 0.0, 0.0, 0.0],
      movable=False,
  )
  _add_shoe_body(
      spec,
      name="left_shoe_olive_lower",
      side="left",
      mat_name="sneaker_olive",
      pos=[1.39, 0.67, LOWER_TIER_Z],
      quat=[1.0, 0.0, 0.0, 0.0],
      movable=False,
  )

  # ── Flipped LEFT blue-stripe sneaker on the ground (movable!) ───────────
  # Roll = pi (180 deg) puts sole facing UP (+Z) and collar resting on floor (z = SHOE_TOTAL_H)
  flipped_quat = _euler_zyx_to_quat(
      roll=math.pi,
      pitch=0.0,
      yaw=math.radians(floor_shoe_yaw_deg),
  )
  _add_shoe_body(
      spec,
      name="left_shoe_blue",
      side="left",
      mat_name="sneaker_blue_stripe",
      pos=[floor_shoe_xy[0], floor_shoe_xy[1], SHOE_TOTAL_H + 0.002],
      quat=flipped_quat,
      movable=True,
  )

  # Overview camera capturing robot, floor shoe, and shoe shelf
  spec.worldbody.add_camera(
      name="overview_cam",
      pos=[0.15, -1.65, 1.30],
      xyaxes=[0.90, 0.44, 0.0, -0.21, 0.43, 0.88],
      fovy=46.0,
  )

  return spec

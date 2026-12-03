"""Procedural MjSpec scene builder for Dragonbot tabletop pick-and-place."""

from __future__ import annotations

from pathlib import Path
import mujoco

_HERE = Path(__file__).resolve().parent
DRAGONBOT_XML = _HERE.parent / "dragonbot" / "dragonbot.xml"

# Scene geometry constants (SI meters)
TABLE_X = 0.82
TABLE_Y = 0.0
TABLE_HALF_X = 0.28   # front edge at x = 0.54 m
TABLE_HALF_Y = 0.46   # spans y in [-0.46, +0.46]
TABLE_TOP_Z = 0.48    # comfortable manipulation height above YAM base (0.335 m)
TABLE_THICKNESS = 0.03

OBJ_RADIUS = 0.026    # 52 mm diameter cylinder (ergonomic for Aero Hand power grasp)
OBJ_HALF_H = 0.045    # 90 mm tall
OBJ_MASS = 0.060      # 60 g

DEFAULT_PICK_XY = (0.64, -0.18)
DEFAULT_PLACE_XY = (0.64, 0.20)


def build_pick_place_spec(
    pick_xy: tuple[float, float] = DEFAULT_PICK_XY,
    place_xy: tuple[float, float] = DEFAULT_PLACE_XY,
) -> mujoco.MjSpec:
  """Builds the Dragonbot tabletop pick-and-place MjSpec."""
  spec = mujoco.MjSpec()
  spec.modelname = "dragonbot_pick_place"
  spec.compiler.degree = False
  spec.compiler.autolimits = True

  spec.option.timestep = 0.002
  spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
  spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
  spec.option.impratio = 10.0

  spec.stat.center = [0.35, 0.0, 0.48]
  spec.stat.extent = 1.5
  spec.stat.meansize = 0.05

  spec.visual.headlight.diffuse = [0.65, 0.65, 0.65]
  spec.visual.headlight.ambient = [0.22, 0.22, 0.22]
  spec.visual.headlight.specular = [0.15, 0.15, 0.15]
  spec.visual.rgba.haze = [0.15, 0.22, 0.30, 1.0]
  spec.visual.global_.azimuth = 140.0
  spec.visual.global_.elevation = -22.0
  spec.visual.quality.shadowsize = 4096

  # Skybox & ground plane assets
  sky = spec.add_texture(name="skybox", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX)
  sky.builtin = mujoco.mjtBuiltin.mjBUILTIN_GRADIENT
  sky.rgb1 = [0.35, 0.52, 0.72]
  sky.rgb2 = [0.05, 0.07, 0.10]
  sky.width = 512
  sky.height = 3072

  grid = spec.add_texture(name="groundplane", type=mujoco.mjtTexture.mjTEXTURE_2D)
  grid.builtin = mujoco.mjtBuiltin.mjBUILTIN_CHECKER
  grid.mark = mujoco.mjtMark.mjMARK_EDGE
  grid.rgb1 = [0.24, 0.30, 0.36]
  grid.rgb2 = [0.18, 0.23, 0.28]
  grid.markrgb = [0.55, 0.60, 0.65]
  grid.width = 300
  grid.height = 300

  mat_floor = spec.add_material(name="groundplane", texuniform=True, texrepeat=[5, 5], reflectance=0.12)
  mat_floor.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "groundplane"

  spec.add_material(name="table_wood", rgba=[0.78, 0.66, 0.50, 1.0], roughness=0.7)
  spec.add_material(name="table_leg", rgba=[0.22, 0.24, 0.26, 1.0], metallic=0.4, roughness=0.5)
  spec.add_material(name="pick_pad", rgba=[0.25, 0.50, 0.85, 0.85], roughness=0.8)
  spec.add_material(name="place_pad", rgba=[0.20, 0.75, 0.38, 0.85], roughness=0.8)
  spec.add_material(name="target_coral", rgba=[0.90, 0.32, 0.24, 1.0], roughness=0.5)

  # Lighting & floor
  spec.worldbody.add_light(
      pos=[0.3, -0.5, 2.6],
      dir=[0.0, 0.15, -1.0],
      type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
      diffuse=[0.7, 0.7, 0.7],
  )
  spec.worldbody.add_light(
      pos=[1.5, 1.2, 2.2],
      dir=[-0.4, -0.4, -1.0],
      type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
      diffuse=[0.35, 0.35, 0.35],
  )
  spec.worldbody.add_geom(
      name="floor",
      type=mujoco.mjtGeom.mjGEOM_PLANE,
      size=[0.0, 0.0, 0.05],
      material="groundplane",
  )

  # Attach Dragonbot (TidyBot2 + YAM v1 + Aero Hand)
  robot_spec = mujoco.MjSpec.from_file(str(DRAGONBOT_XML))
  robot_frame = spec.worldbody.add_frame(name="dragonbot_root", pos=[0.0, 0.0, 0.0])
  spec.attach(robot_spec, frame=robot_frame, prefix="")

  # Manipulation table
  table = spec.worldbody.add_body(name="table", pos=[TABLE_X, TABLE_Y, 0.0])
  top_z = TABLE_TOP_Z - TABLE_THICKNESS / 2.0
  table.add_geom(
      name="table_top_vis",
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, top_z],
      size=[TABLE_HALF_X, TABLE_HALF_Y, TABLE_THICKNESS / 2.0],
      material="table_wood",
      contype=0,
      conaffinity=0,
      group=2,
      density=0.0,
      mass=0.0,
  )
  table.add_geom(
      name="table_top_col",
      type=mujoco.mjtGeom.mjGEOM_BOX,
      pos=[0.0, 0.0, top_z],
      size=[TABLE_HALF_X, TABLE_HALF_Y, TABLE_THICKNESS / 2.0],
      condim=4,
      friction=[0.9, 0.02, 0.005],
      solref=[0.005, 1.0],
      solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
      rgba=[0.55, 0.45, 0.32, 0.40],
      group=3,
  )
  leg_h = TABLE_TOP_Z - TABLE_THICKNESS
  for idx, (sx, sy) in enumerate([(-1, -1), (-1, 1), (1, -1), (1, 1)]):
    lx = sx * (TABLE_HALF_X - 0.04)
    ly = sy * (TABLE_HALF_Y - 0.04)
    table.add_geom(
        name=f"table_leg_{idx}_vis",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[lx, ly, leg_h / 2.0],
        size=[0.022, 0.022, leg_h / 2.0],
        material="table_leg",
        contype=0,
        conaffinity=0,
        group=2,
        density=0.0,
        mass=0.0,
    )
    table.add_geom(
        name=f"table_leg_{idx}_col",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[lx, ly, leg_h / 2.0],
        size=[0.022, 0.022, leg_h / 2.0],
        rgba=[0.3, 0.3, 0.35, 0.40],
        group=3,
    )

  # Visual pick & place zone pads (non-colliding thin discs on table top)
  spec.worldbody.add_geom(
      name="pick_pad",
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[pick_xy[0], pick_xy[1], TABLE_TOP_Z + 0.0006],
      size=[0.055, 0.0006],
      material="pick_pad",
      contype=0,
      conaffinity=0,
      group=2,
      density=0.0,
      mass=0.0,
  )
  spec.worldbody.add_geom(
      name="place_pad",
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[place_xy[0], place_xy[1], TABLE_TOP_Z + 0.0006],
      size=[0.065, 0.0006],
      material="place_pad",
      contype=0,
      conaffinity=0,
      group=2,
      density=0.0,
      mass=0.0,
  )
  spec.worldbody.add_site(
      name="place_target_site",
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      pos=[place_xy[0], place_xy[1], TABLE_TOP_Z + 0.002],
      size=[0.065, 0.002],
      rgba=[0.15, 0.85, 0.35, 0.35],
      group=4,
  )

  # Graspable vertical cylinder (can/bottle proxy)
  obj_z = TABLE_TOP_Z + OBJ_HALF_H
  obj = spec.worldbody.add_body(name="target_object", pos=[pick_xy[0], pick_xy[1], obj_z])
  obj.add_freejoint(name="target_object_freejoint")
  obj.add_geom(
      name="target_object_vis",
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      size=[OBJ_RADIUS, OBJ_HALF_H],
      material="target_coral",
      contype=0,
      conaffinity=0,
      group=2,
      density=0.0,
      mass=0.0,
  )
  obj.add_geom(
      name="target_object_col",
      type=mujoco.mjtGeom.mjGEOM_CYLINDER,
      size=[OBJ_RADIUS, OBJ_HALF_H],
      mass=OBJ_MASS,
      condim=4,
      friction=[1.2, 0.03, 0.005],
      solref=[0.005, 1.0],
      solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
      rgba=[0.90, 0.32, 0.24, 0.50],
      group=3,
  )

  # Nice overview camera
  spec.worldbody.add_camera(
      name="overview_cam",
      pos=[0.05, -1.15, 1.05],
      xyaxes=[0.94, 0.34, 0.0, -0.15, 0.42, 0.89],
      fovy=45.0,
  )

  return spec

"""Procedural MuJoCo scene for the Dragonbot Interactive Digital Twin & Calibration Studio."""

from __future__ import annotations

from pathlib import Path
import mujoco

_REPO_ROOT = Path(__file__).resolve().parents[2]
_DRAGONBOT_XML = _REPO_ROOT / "simulation" / "dragonbot" / "dragonbot.xml"


def build_digital_twin_spec() -> mujoco.MjSpec:
  """Builds the Dragonbot Digital Twin scene with a 3D EE IK target triad marker."""
  spec = mujoco.MjSpec()
  spec.modelname = "dragonbot_digital_twin"
  spec.compiler.degree = False
  spec.compiler.autolimits = True

  spec.option.timestep = 0.002
  spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
  spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
  spec.option.impratio = 10.0

  spec.visual.headlight.diffuse = [0.65, 0.65, 0.65]
  spec.visual.headlight.ambient = [0.25, 0.25, 0.25]
  spec.visual.headlight.specular = [0.10, 0.10, 0.10]
  spec.visual.global_.azimuth = 140.0
  spec.visual.global_.elevation = -22.0
  spec.visual.global_.offwidth = 1280
  spec.visual.global_.offheight = 720
  spec.stat.center = [0.25, 0.0, 0.55]
  spec.stat.extent = 1.4

  sky = spec.add_texture()
  sky.type = mujoco.mjtTexture.mjTEXTURE_SKYBOX
  sky.builtin = mujoco.mjtBuiltin.mjBUILTIN_GRADIENT
  sky.rgb1 = [0.26, 0.34, 0.44]
  sky.rgb2 = [0.06, 0.08, 0.11]
  sky.width = 512
  sky.height = 512

  floor_tex = spec.add_texture()
  floor_tex.name = "twin_grid"
  floor_tex.type = mujoco.mjtTexture.mjTEXTURE_2D
  floor_tex.builtin = mujoco.mjtBuiltin.mjBUILTIN_CHECKER
  floor_tex.rgb1 = [0.24, 0.27, 0.31]
  floor_tex.rgb2 = [0.19, 0.22, 0.26]
  floor_tex.mark = mujoco.mjtMark.mjMARK_EDGE
  floor_tex.markrgb = [0.35, 0.40, 0.46]
  floor_tex.width = 512
  floor_tex.height = 512

  floor_mat = spec.add_material()
  floor_mat.name = "twin_floor_mat"
  floor_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "twin_grid"
  floor_mat.texuniform = True
  floor_mat.texrepeat = [2.0, 2.0]
  floor_mat.reflectance = 0.08

  l1 = spec.worldbody.add_light()
  l1.pos = [0.5, -1.0, 2.8]
  l1.dir = [-0.2, 0.3, -1.0]
  l1.diffuse = [0.70, 0.70, 0.70]

  l2 = spec.worldbody.add_light()
  l2.pos = [-1.0, 1.5, 2.4]
  l2.dir = [0.3, -0.4, -1.0]
  l2.diffuse = [0.35, 0.35, 0.38]

  floor = spec.worldbody.add_geom()
  floor.name = "floor"
  floor.type = mujoco.mjtGeom.mjGEOM_PLANE
  floor.size = [0.0, 0.0, 0.05]
  floor.material = "twin_floor_mat"
  floor.friction = [0.9, 0.02, 0.005]

  # Attach calibrated Dragonbot (TidyBot2 base + YAM v1 arm + Aero Hand palm-down)
  # Note: right_hand_wrist.xml already provides 'hand_grasp_site' on hand_palm.
  robot_spec = mujoco.MjSpec.from_file(str(_DRAGONBOT_XML))
  spec.attach(robot_spec, prefix="", suffix="", site=spec.worldbody.add_site(name="robot_origin"))

  # Visual mocap triad showing Cartesian EE target in 3D space
  tgt = spec.worldbody.add_body()
  tgt.name = "ee_target_marker"
  tgt.mocap = True
  tgt.pos = [0.28, 0.0, 0.55]

  sphere = tgt.add_geom()
  sphere.name = "ee_target_sphere"
  sphere.type = mujoco.mjtGeom.mjGEOM_SPHERE
  sphere.size = [0.014, 0.0, 0.0]
  sphere.contype = 0
  sphere.conaffinity = 0
  sphere.rgba = [0.15, 0.95, 0.45, 0.65]
  sphere.group = 2

  for axis_name, fromto, rgba in [
      ("ee_ax_x", [0.0, 0.0, 0.0, 0.06, 0.0, 0.0], [0.95, 0.25, 0.25, 0.85]),
      ("ee_ax_y", [0.0, 0.0, 0.0, 0.0, 0.06, 0.0], [0.25, 0.95, 0.35, 0.85]),
      ("ee_ax_z", [0.0, 0.0, 0.0, 0.0, 0.0, 0.06], [0.25, 0.55, 1.00, 0.85]),
  ]:
    ax = tgt.add_geom()
    ax.name = axis_name
    ax.type = mujoco.mjtGeom.mjGEOM_CAPSULE
    ax.fromto = fromto
    ax.size = [0.003, 0.0, 0.0]
    ax.contype = 0
    ax.conaffinity = 0
    ax.rgba = rgba
    ax.group = 2

  return spec

"""Procedural MuJoCo scene for the Dragonbot Interactive Digital Twin & Calibration Studio."""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import sys
import mujoco
import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(_REPO_ROOT))

from simulation.dragonbot_grasp_bench.assets import add_benchmark_object_to_spec

_DRAGONBOT_XML = _REPO_ROOT / "simulation" / "dragonbot" / "dragonbot_v03.xml"
_BOARD_A_TEX = _REPO_ROOT / "simulation" / "assets" / "board_A_charuco.png"
_BIST_LOGS_DIR = _REPO_ROOT / "logs" / "calib_bist"

# Default practice shoe pose right under V0.3 high-manipulability collar approach
DEFAULT_SHOE_XY = (0.56, -0.02)
DEFAULT_SHOE_YAW_DEG = 15.0
SHELF_PAD_POS = (0.45, 0.35, 0.36)

# Latest verified live Board A center in base_link (2026-12-07 head_cam unobstructed BIST)
_DEFAULT_BOARD_A_POS = [0.953, -0.088, 0.016]


def _latest_board_a_pos() -> list[float]:
  """Reads the latest measured Board A base_link position from logs/calib_bist/ if available."""
  try:
    if _BIST_LOGS_DIR.exists():
      for p in sorted(_BIST_LOGS_DIR.glob("bist_*.json"), key=lambda x: x.stat().st_mtime, reverse=True):
        raw = json.loads(p.read_text(encoding="utf-8"))
        for target_id in ("T1.1a", "T1.1b"):
          for r in raw.get("results", []):
            if r.get("check_id") == target_id and r.get("status") == "PASS":
              m = re.search(r"\[([+-]?\d+\.\d+),\s*([+-]?\d+\.\d+),\s*([+-]?\d+\.\d+)\]", r.get("detail", ""))
              if m:
                x, y, z = float(m.group(1)), float(m.group(2)), float(m.group(3))
                if 0.35 <= x <= 1.60 and -0.60 <= y <= 0.60 and 0.0 <= z <= 0.12:
                  return [x, y, max(0.010, min(z, 0.045))]
  except Exception:
    pass
  return list(_DEFAULT_BOARD_A_POS)


def _add_camera_frustum_geoms(
    body: mujoco.MjsBody,
    cam_name: str,
    cam_pos: np.ndarray,
    cam_quat: np.ndarray,
    fovy_deg: float,
    aspect: float,
    depth_m: float,
    rgba: list[float],
    fov_pad: float = 1.12,
) -> None:
  """Adds 8 translucent capsule wireframe edges showing a camera's 3D FOV frustum.

  Both near and far corners are scaled by fov_pad > 1.0 + capsule radius margin so
  the wireframe sits strictly outside the camera's own image plane (0 self-occlusion).
  """
  rot = np.zeros(9, dtype=np.float64)
  mujoco.mju_quat2Mat(rot, np.asarray(cam_quat, dtype=np.float64))
  r_mat = rot.reshape(3, 3)

  near_m = 0.045
  tan_v = math.tan(math.radians(fovy_deg) * 0.5) * fov_pad
  tan_h = tan_v * aspect
  rad_ray = 0.0022
  rad_frame = 0.0028
  # Extra outward pad so the capsule cylinder surface never clips into the FOV corners
  pad_near = 0.006

  near_cam = [
      np.array([-(near_m * tan_h + pad_near),  (near_m * tan_v + pad_near), -near_m]),
      np.array([ (near_m * tan_h + pad_near),  (near_m * tan_v + pad_near), -near_m]),
      np.array([ (near_m * tan_h + pad_near), -(near_m * tan_v + pad_near), -near_m]),
      np.array([-(near_m * tan_h + pad_near), -(near_m * tan_v + pad_near), -near_m]),
  ]
  far_cam = [
      np.array([-(depth_m * tan_h + pad_near),  (depth_m * tan_v + pad_near), -depth_m]),
      np.array([ (depth_m * tan_h + pad_near),  (depth_m * tan_v + pad_near), -depth_m]),
      np.array([ (depth_m * tan_h + pad_near), -(depth_m * tan_v + pad_near), -depth_m]),
      np.array([-(depth_m * tan_h + pad_near), -(depth_m * tan_v + pad_near), -depth_m]),
  ]
  near_body = [cam_pos + r_mat @ c for c in near_cam]
  far_body = [cam_pos + r_mat @ c for c in far_cam]

  edges = [
      (f"{cam_name}_ray_{i}", near_body[i], far_body[i], rad_ray) for i in range(4)
  ] + [
      (f"{cam_name}_frame_{i}", far_body[i], far_body[(i + 1) % 4], rad_frame) for i in range(4)
  ]
  for gname, p0, p1, rad in edges:
    g = body.add_geom()
    g.name = gname
    g.type = mujoco.mjtGeom.mjGEOM_CAPSULE
    g.fromto = [float(p0[0]), float(p0[1]), float(p0[2]), float(p1[0]), float(p1[1]), float(p1[2])]
    g.size = [rad, 0.0, 0.0]
    g.contype = 0
    g.conaffinity = 0
    g.density = 0.0
    g.mass = 0.0
    g.rgba = rgba
    g.group = 2


def build_digital_twin_spec(show_camera_frustums: bool = True) -> mujoco.MjSpec:
  """Builds the Dragonbot Digital Twin scene with calibrated cameras and 3D EE IK triad."""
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
  spec.visual.global_.azimuth = 134.0
  spec.visual.global_.elevation = -20.0
  spec.visual.global_.offwidth = 1280
  spec.visual.global_.offheight = 720
  spec.stat.center = [0.16, 0.04, 0.68]
  spec.stat.extent = 1.65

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

  # Attach calibrated DragonBot V0.3 (TidyBot2 base + YAM v1 arm + calibrated Aero Hand
  # + DragonCrane v2.1 2-DOF Pan-Tilt Head + compact +26 deg split-clamp wrist D435).
  # Note: right_hand_wrist.xml already provides 'hand_grasp_site' on hand_palm.
  robot_spec = mujoco.MjSpec.from_file(str(_DRAGONBOT_XML))
  if show_camera_frustums:
    frustum_cfg = {
        "head_cam":  (1.15, [0.15, 0.85, 0.98, 0.48]),
        "base_cam":  (0.65, [0.25, 0.92, 0.45, 0.42]),
        "wrist_cam": (0.38, [1.00, 0.65, 0.15, 0.52]),
    }
    for body in robot_spec.bodies:
      for cam in body.cameras:
        if cam.name in frustum_cfg:
          depth_m, rgba = frustum_cfg[cam.name]
          res = list(cam.resolution)
          aspect = (float(res[0]) / float(res[1])) if (len(res) == 2 and res[1] > 0) else (640.0 / 480.0)
          _add_camera_frustum_geoms(
              body,
              cam.name,
              np.asarray(cam.pos, dtype=np.float64),
              np.asarray(cam.quat, dtype=np.float64),
              float(cam.fovy),
              aspect,
              depth_m,
              rgba,
          )

  spec.attach(robot_spec, prefix="", suffix="", site=spec.worldbody.add_site(name="robot_origin"))

  # Floor manipulation sweet-spot overlay: x in [0.54, 0.70] m, y in [-0.14, +0.14] m
  ss_mat = spec.add_material(name="v03_sweet_spot_mat", rgba=[0.15, 0.85, 0.45, 0.20])
  ss = spec.worldbody.add_geom()
  ss.name = "floor_sweet_spot"
  ss.type = mujoco.mjtGeom.mjGEOM_BOX
  ss.pos = [0.62, 0.0, 0.0012]
  ss.size = [0.08, 0.14, 0.001]
  ss.material = "v03_sweet_spot_mat"
  ss.contype = 0
  ss.conaffinity = 0
  ss.group = 2
  _ss_corners = [(0.54, -0.14), (0.70, -0.14), (0.70, 0.14), (0.54, 0.14)]
  for i in range(4):
    a, b = _ss_corners[i], _ss_corners[(i + 1) % 4]
    eg = spec.worldbody.add_geom()
    eg.name = f"sweet_spot_edge_{i}"
    eg.type = mujoco.mjtGeom.mjGEOM_CAPSULE
    eg.fromto = [a[0], a[1], 0.0025, b[0], b[1], 0.0025]
    eg.size = [0.0028, 0.0, 0.0]
    eg.rgba = [0.15, 0.95, 0.50, 0.80]
    eg.contype = 0
    eg.conaffinity = 0
    eg.group = 2

  # Fix Digital-Twin MCP return stiction: right_hand_wrist.xml has mcp_spring
  # stiffness=6.9 N/m (~0.00001 N*m) vs frictionloss=0.02 N*m, pinning MCP at 90 deg
  # after release. Give the 4 finger MCP joints gentle return stiffness & low stiction
  # so the hand reopens cleanly to 0 deg without modifying the shared XML asset.
  for jname in (
      "hand_right_index_mcp_flex",
      "hand_right_middle_mcp_flex",
      "hand_right_ring_mcp_flex",
      "hand_right_pinky_mcp_flex",
  ):
    j = spec.joint(jname)
    if j is not None:
      j.stiffness = [0.40, 0.0, 0.0]
      j.springref = 0.0
      j.damping = [0.05, 0.0, 0.0]
      j.frictionloss = 0.002

  # Calibrated Board A floor prop (7x5 30mm ChArUco on 16mm birch slab at live measured pose)
  bx, by, bz = _latest_board_a_pos()
  wood_mat = spec.add_material(name="board_a_wood_mat", rgba=[0.78, 0.63, 0.42, 1.0], roughness=0.72)
  if _BOARD_A_TEX.exists():
    btex = spec.add_texture(
        name="board_a_charuco_tex",
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        file=str(_BOARD_A_TEX),
    )
    btex.colorspace = mujoco.mjtColorSpace.mjCOLORSPACE_SRGB
    bmat = spec.add_material(name="board_a_paper_mat", roughness=0.85, reflectance=0.02)
    bmat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "board_a_charuco_tex"
  else:
    spec.add_material(name="board_a_paper_mat", rgba=[0.95, 0.95, 0.95, 1.0], roughness=0.85)

  board_body = spec.worldbody.add_body(
      name="calib_board_A",
      pos=[bx, by, 0.0],
      quat=[0.70710678, 0.0, 0.0, -0.70710678],  # 210mm (7-sq) along Y_base, 150mm (5-sq) along X_base
  )
  slab_h = max(0.008, bz)
  slab = board_body.add_geom()
  slab.name = "board_a_slab_vis"
  slab.type = mujoco.mjtGeom.mjGEOM_BOX
  slab.pos = [0.0, 0.0, slab_h * 0.5]
  slab.size = [0.22, 0.16, slab_h * 0.5]
  slab.material = "board_a_wood_mat"
  slab.contype = 0
  slab.conaffinity = 0
  slab.group = 2

  paper = board_body.add_geom()
  paper.name = "board_a_paper_vis"
  paper.type = mujoco.mjtGeom.mjGEOM_BOX
  paper.pos = [0.0, 0.0, slab_h + 0.0006]
  paper.size = [0.115, 0.085, 0.0005]  # exact 230 x 170 mm sheet (210x150 ChArUco + 10mm border)
  paper.material = "board_a_paper_mat"
  paper.contype = 0
  paper.conaffinity = 0
  paper.group = 2

  # Studio inspection cameras (switchable via Studio Camera selector or '[' / ']')
  spec.worldbody.add_camera(
      name="hero_3q_cam",
      pos=[1.82, -1.62, 1.52],
      xyaxes=[0.67, 0.74, 0.0, -0.24, 0.22, 0.945],
      fovy=48.0,
  )
  spec.worldbody.add_camera(
      name="side_profile_cam",
      pos=[0.18, -1.95, 0.78],
      xyaxes=[1.0, 0.0, 0.0, 0.0, 0.05, 0.999],
      fovy=48.0,
  )

  # Realistic 285g hollow-collar running shoe on the calibrated floor sweet spot
  add_benchmark_object_to_spec(
      scene_spec=spec,
      obj_name="cad_runner_asics",
      state="upright",
      xy=DEFAULT_SHOE_XY,
      yaw_rad=math.radians(DEFAULT_SHOE_YAW_DEG),
      body_name="target_shoe",
      name_prefix="shoe_",
  )

  # Compact side shelf drop-and-place pedestal (x=0.44, y=+0.34, top z=0.36 m)
  shelf_body = spec.worldbody.add_body(name="drop_shelf", pos=[SHELF_PAD_POS[0], SHELF_PAD_POS[1], 0.0])
  shelf_top_h = float(SHELF_PAD_POS[2])
  shelf_top = shelf_body.add_geom()
  shelf_top.name = "drop_shelf_top"
  shelf_top.type = mujoco.mjtGeom.mjGEOM_BOX
  shelf_top.pos = [0.0, 0.0, shelf_top_h - 0.012]
  shelf_top.size = [0.16, 0.14, 0.012]
  shelf_top.rgba = [0.34, 0.42, 0.50, 1.0]
  shelf_top.friction = [0.85, 0.02, 0.005]
  shelf_top.contype = 1
  shelf_top.conaffinity = 1
  shelf_top.group = 2

  shelf_leg = shelf_body.add_geom()
  shelf_leg.name = "drop_shelf_leg"
  shelf_leg.type = mujoco.mjtGeom.mjGEOM_CYLINDER
  shelf_leg.pos = [0.0, 0.0, (shelf_top_h - 0.024) * 0.5]
  shelf_leg.size = [0.024, (shelf_top_h - 0.024) * 0.5, 0.0]
  shelf_leg.rgba = [0.22, 0.25, 0.30, 1.0]
  shelf_leg.contype = 1
  shelf_leg.conaffinity = 1
  shelf_leg.group = 2

  shelf_ring = shelf_body.add_geom()
  shelf_ring.name = "drop_shelf_zone"
  shelf_ring.type = mujoco.mjtGeom.mjGEOM_BOX
  shelf_ring.pos = [0.0, 0.0, shelf_top_h + 0.0008]
  shelf_ring.size = [0.13, 0.11, 0.0006]
  shelf_ring.rgba = [0.20, 0.78, 0.95, 0.35]
  shelf_ring.contype = 0
  shelf_ring.conaffinity = 0
  shelf_ring.group = 2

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

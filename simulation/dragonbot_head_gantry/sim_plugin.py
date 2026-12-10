"""Simulation-side MuJoCo Studio plugin for DragonCrane v2.1 (Zero-Cut Rear H-Frame + 2-DOF SO-101 Pan-Tilt).

Loads the calibrated DragonBot V0.2 (simulation/dragonbot/dragonbot.xml) together with the ACTUAL
ready-to-print STL CAD meshes from hardware/cad/dragon_crane_v2/, full 2-DOF STS3215 rigid-body
dynamics, elastic mast flex mode, RealSense D455 + bottom-right USB-C cable visualization, and
live toggleable 64-deg vertical FOV rays.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import time

import mujoco
import numpy as np
from mujoco.studio import messages
from mujoco.studio import plugin

_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _DIR.parents[1]
for _p in (str(_DIR), str(_REPO_ROOT)):
  if _p not in sys.path:
    sys.path.insert(0, _p)

import messages as user_messages

DRAGONBOT_XML = _REPO_ROOT / "simulation" / "dragonbot" / "dragonbot.xml"
STL_DIR = _REPO_ROOT / "hardware" / "cad" / "dragon_crane_v2"

_WATCH_FILES = [
    str(DRAGONBOT_XML),
    str(STL_DIR / "01_rear_deck_buttress.stl"),
    str(STL_DIR / "02a_knee_socket_upper_boom.stl"),
    str(STL_DIR / "02b_knee_socket_lower_xbar.stl"),
    str(STL_DIR / "03_t_boom_reinforcer.stl"),
    str(STL_DIR / "04_pan_base_so101.stl"),
    str(STL_DIR / "05_pan_tilt_turret_so101.stl"),
    str(STL_DIR / "06_d455_tilt_yoke_so101.stl"),
    str(STL_DIR / "08a_wrist_d435_clamp_body.stl"),
    str(STL_DIR / "08b_wrist_d435_clamp_cap.stl"),
]

_ARM_PRESETS = {
    "home":       np.array([0.00, 0.00, 0.00, 0.00, 0.00, 0.00], dtype=np.float64),
    "unfold":     np.array([0.00, 0.80, 0.85, 0.00, 0.00, 0.00], dtype=np.float64),
    "floor_shoe": np.array([0.13, 2.97, 1.87, 0.02, 0.01, 0.04], dtype=np.float64),
    "shelf_mid":  np.array([-0.03, 1.47, 0.78, 0.65, -0.12, 1.56], dtype=np.float64),
}


def _mat_to_quat(R: np.ndarray) -> list[float]:
  q = np.zeros(4)
  mujoco.mju_mat2Quat(q, np.asarray(R, dtype=np.float64).ravel())
  return q.tolist()


def _rx(deg: float) -> np.ndarray:
  a = math.radians(deg)
  c, s = math.cos(a), math.sin(a)
  return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _ry(deg: float) -> np.ndarray:
  a = math.radians(deg)
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _rz(deg: float) -> np.ndarray:
  a = math.radians(deg)
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _box_between(p0, p1, half_w=0.010):
  p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
  mid = 0.5 * (p0 + p1)
  v = p1 - p0
  L = float(np.linalg.norm(v))
  z_axis = v / L
  up = np.array([0.0, 1.0, 0.0]) if abs(z_axis[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
  x_axis = np.cross(up, z_axis); x_axis /= np.linalg.norm(x_axis)
  y_axis = np.cross(z_axis, x_axis)
  R = np.column_stack([x_axis, y_axis, z_axis])
  return mid.tolist(), [half_w, half_w, L * 0.5], _mat_to_quat(R)


def _smoothstep(t: float, t0: float, t1: float) -> float:
  s = float(np.clip((t - t0) / max(t1 - t0, 1e-6), 0.0, 1.0))
  return s * s * (3.0 - 2.0 * s)


class SimPlugin(plugin.SimPlugin):
  """Builds calibrated DragonBot + exact STL DragonCrane v2.1 2-DOF Pan-Tilt assembly."""

  pan_cmd_deg: float = 0.0
  tilt_cmd_deg: float = 50.0
  auto_demo: bool = False
  arm_pose: str = "unfold"
  show_fov_cone: bool = False
  assembly_mode: bool = True

  _pan_slew_deg: float = 0.0
  _tilt_slew_deg: float = 50.0
  _arm_slew_q: np.ndarray = _ARM_PRESETS["unfold"].copy()
  _demo_phase: str = "Floor Assembly (Static Reference)"
  _demo_t: float = 0.0

  _model: mujoco.MjModel | None = None
  _qadr_pan: int = -1
  _qadr_tilt: int = -1
  _qadr_flex: int = -1
  _id_pan_act: int = -1
  _id_tilt_act: int = -1
  _head_body_ids: set[int] = set()
  _fov_geom_ids: list[int] = []
  _flex_eq_mm: float = 0.0
  _settled_eq: bool = False
  _last_ui_ts: float = 0.0

  def _build_floor_assembly_spec(self) -> mujoco.MjSpec:
    """Builds the clean Floor Assembly reference view: DragonCrane v2.1 laid flat on the ground
    on its two 1220 mm longest black 2020 extrusions (back face touching Z=0.000 m), with the
    boom, 45-deg knee brace, 2x STS3215 servos, and RealSense D455 pointing UP (+Z) for easy assembly."""
    spec = mujoco.MjSpec()
    spec.modelname = "dragoncrane_floor_assembly"
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.stat.center = [0.04, 0.0, 0.22]
    spec.stat.extent = 0.92
    spec.visual.global_.azimuth = 132.0
    spec.visual.global_.elevation = -26.0

    # Add actual ready-to-print STL meshes (mm -> m scale = 0.001)
    for mname, fname in {
        "stl_buttress": "01_rear_deck_buttress.stl",
        "stl_02a":      "02a_knee_socket_upper_boom.stl",
        "stl_02b":      "02b_knee_socket_lower_xbar.stl",
        "stl_03":       "03_t_boom_reinforcer.stl",
        "stl_04":       "04_pan_base_so101.stl",
        "stl_05":       "05_pan_tilt_turret_so101.stl",
        "stl_06":       "06_d455_tilt_yoke_so101.stl",
    }.items():
      mesh = spec.add_mesh()
      mesh.name = mname
      mesh.file = str(STL_DIR / fname)
      mesh.scale = [0.001, 0.001, 0.001]

    def add_mat(name, rgba, metallic=0.0, roughness=0.45):
      m = spec.add_material(); m.name = name; m.rgba = rgba; m.metallic = metallic; m.roughness = roughness

    add_mat("alu_black",   [0.09, 0.10, 0.12, 1.0], metallic=0.65, roughness=0.35)
    add_mat("print_org",   [0.95, 0.48, 0.12, 1.0], metallic=0.05, roughness=0.45)
    add_mat("print_cyan",  [0.16, 0.68, 0.90, 1.0], metallic=0.05, roughness=0.45)
    add_mat("servo_navy",  [0.13, 0.16, 0.22, 1.0], metallic=0.20, roughness=0.40)
    add_mat("horn_silver", [0.84, 0.86, 0.89, 1.0], metallic=0.80, roughness=0.25)
    add_mat("bracket_alu", [0.80, 0.82, 0.86, 1.0], metallic=0.75, roughness=0.28)
    add_mat("cam_housing", [0.74, 0.77, 0.80, 1.0], metallic=0.55, roughness=0.30)
    add_mat("cam_glass",   [0.03, 0.04, 0.06, 1.0], metallic=0.15, roughness=0.10)
    add_mat("usb_cable",   [0.07, 0.07, 0.08, 1.0], metallic=0.05, roughness=0.60)
    add_mat("m4_screw",    [0.08, 0.08, 0.09, 1.0], metallic=0.70, roughness=0.30)

    wb = spec.worldbody
    fl = wb.add_geom(); fl.name = "workshop_floor"; fl.type = mujoco.mjtGeom.mjGEOM_PLANE
    fl.size = [4.0, 4.0, 0.05]; fl.rgba = [0.78, 0.80, 0.83, 1.0]; fl.contype = 0; fl.conaffinity = 0
    l1 = wb.add_light(); l1.pos = [1.2, -1.2, 2.8]; l1.dir = [-0.3, 0.3, -1.0]; l1.diffuse = [0.85, 0.85, 0.85]
    l2 = wb.add_light(); l2.pos = [-1.2, 1.2, 2.4]; l2.dir = [0.3, -0.3, -1.0]; l2.diffuse = [0.55, 0.55, 0.58]

    # Floor reference ruler strip (100 mm ticks along the 1220 mm rails!)
    for idx_t in range(13):
      xt = -0.610 + 0.100 * idx_t
      gt = wb.add_geom(); gt.name = f"tick_{idx_t}"; gt.type = mujoco.mjtGeom.mjGEOM_BOX
      gt.pos = [xt, -0.285, 0.0005]; gt.size = [0.002, 0.018, 0.0005]
      gt.rgba = [0.25, 0.30, 0.38, 0.7]; gt.contype = 0; gt.conaffinity = 0

    # Place crane_root laid DEAD FLAT on floor:
    # R_flat = Rz(180) @ Ry(-90): maps upright base_link [x, y, z] -> world [z - 0.695, -y, x + 0.295]
    # Check: upright posts X=-0.285 (back face -0.295) -> world Z = +0.010 m (back face touches floor Z = 0.000 m!)
    # Check: upright posts Z in [0.085..1.305] (1220 mm) -> world X in [-0.610..+0.610] m!
    # Check: upright boom/head +X -> world +Z (pointing straight UP for easy floor assembly!)
    R_flat = _rz(180.0) @ _ry(-90.0)
    crane_root = wb.add_body()
    crane_root.name = "dragon_crane_frame"
    crane_root.pos = [-0.695, 0.0, 0.295]
    crane_root.quat = _mat_to_quat(R_flat)

    # Exact 6 uncut black 2020 aluminum rails (in original base_link coordinates inside crane_root!)
    rails = [
        ("crane_post_L",   [-0.285,  0.152, 0.085], [-0.285,  0.152, 1.305]),
        ("crane_post_R",   [-0.285, -0.152, 0.085], [-0.285, -0.152, 1.305]),
        ("crane_xbar_top", [-0.285, -0.250, 1.315], [-0.285,  0.250, 1.315]),
        ("crane_xbar_mid", [-0.265, -0.250, 0.960], [-0.265,  0.250, 0.960]),
        ("crane_boom_ctr", [-0.295,  0.000, 1.340], [ 0.205,  0.000, 1.340]),
        ("crane_knee_45",  [-0.265,  0.000, 0.972], [ 0.088,  0.000, 1.325]),
    ]
    for rname, p0, p1 in rails:
      pos, hsz, quat = _box_between(p0, p1, half_w=0.010)
      gv = crane_root.add_geom(); gv.name = rname + "_vis"; gv.type = mujoco.mjtGeom.mjGEOM_BOX
      gv.pos = pos; gv.size = hsz; gv.quat = quat; gv.group = 2; gv.contype = 0; gv.conaffinity = 0
      gv.material = "alu_black"; gv.density = 0; gv.mass = 0

    # Visual 90-deg silver metal 2020 corner brackets (shows exact bracket locations during assembly!)
    bracket_locs = [
        # Top crossbar <-> 2x 1220mm posts (inside corners)
        ("brk_top_L", [-0.285,  0.132, 1.295]), ("brk_top_R", [-0.285, -0.132, 1.295]),
        ("brk_top_Lo",[-0.285,  0.172, 1.295]), ("brk_top_Ro",[-0.285, -0.172, 1.295]),
        # Mid crossbar <-> 2x 1220mm posts (front face, above & below mid crossbar)
        ("brk_mid_Lt",[-0.265,  0.152, 0.980]), ("brk_mid_Lb",[-0.265,  0.152, 0.940]),
        ("brk_mid_Rt",[-0.265, -0.152, 0.980]), ("brk_mid_Rb",[-0.265, -0.152, 0.940]),
        # Bottom chassis mount zones (reference where posts bolt to TidyBot2 rear frame)
        ("brk_bot_L1",[-0.265,  0.152, 0.140]), ("brk_bot_L2",[-0.265,  0.152, 0.340]),
        ("brk_bot_R1",[-0.265, -0.152, 0.140]), ("brk_bot_R2",[-0.265, -0.152, 0.340]),
    ]
    for bnm, bpos in bracket_locs:
      gb = crane_root.add_geom(); gb.name = bnm; gb.type = mujoco.mjtGeom.mjGEOM_BOX
      gb.pos = bpos; gb.size = [0.009, 0.009, 0.009]; gb.group = 2; gb.contype = 0; gb.conaffinity = 0
      gb.material = "bracket_alu"; gb.density = 0; gb.mass = 0

    def add_stl_vis(body, name, mesh_name, pos_local, R_mat, mat_name):
      g = body.add_geom(); g.name = name; g.type = mujoco.mjtGeom.mjGEOM_MESH; g.meshname = mesh_name
      g.pos = list(pos_local); g.quat = _mat_to_quat(R_mat)
      g.group = 2; g.contype = 0; g.conaffinity = 0; g.material = mat_name; g.density = 0; g.mass = 0

    for tag, sy in [("L", 0.152), ("R", -0.152)]:
      add_stl_vis(crane_root, f"stl_butt_{tag}", "stl_buttress",
                  [-0.275 + 0.05475, sy - 0.0155, 0.379 + 0.070], _rx(-90.0), "print_org")
    add_stl_vis(crane_root, "stl_02b_vis", "stl_02b", [-0.265 + 0.006, 0.0, 0.970 - 0.0045], np.eye(3), "print_org")
    R_02a = _ry(180.0) @ _rx(-90.0)
    p_02a = np.array([0.102, 0.0, 1.330]) - (R_02a @ np.array([-0.004, 0.02724, 0.01525]))
    add_stl_vis(crane_root, "stl_02a_vis", "stl_02a", p_02a, R_02a, "print_org")
    add_stl_vis(crane_root, "stl_03_vis", "stl_03", [-0.285 + 0.02838, 0.0, 1.325 - 0.018], np.eye(3), "print_org")
    add_stl_vis(crane_root, "stl_04_vis", "stl_04", [0.205 + 0.00755, 0.0, 1.340 - 0.01525], np.eye(3), "print_org")

    gp_srv = crane_root.add_geom(); gp_srv.name = "sts3215_pan_vis"; gp_srv.type = mujoco.mjtGeom.mjGEOM_BOX
    gp_srv.pos = [0.2308, 0.0, 1.347]; gp_srv.size = [0.0226, 0.01235, 0.0175]
    gp_srv.group = 2; gp_srv.contype = 0; gp_srv.conaffinity = 0; gp_srv.material = "servo_navy"; gp_srv.density = 0; gp_srv.mass = 0
    gp_h = crane_root.add_geom(); gp_h.name = "pan_horn_vis"; gp_h.type = mujoco.mjtGeom.mjGEOM_CYLINDER
    gp_h.pos = [0.2421, 0.0, 1.3665]; gp_h.size = [0.010, 0.002, 0]
    gp_h.group = 2; gp_h.contype = 0; gp_h.conaffinity = 0; gp_h.material = "horn_silver"; gp_h.density = 0; gp_h.mass = 0

    # DOF #1: Head Pan Link
    pan_body = crane_root.add_body(); pan_body.name = "head_pan_link"
    pan_body.pos = [0.2421, 0.0, 1.3685]; pan_body.mass = 0.105; pan_body.ipos = [-0.005, 0.0, 0.032]; pan_body.inertia = [4.5e-5, 4.5e-5, 3.5e-5]
    j_pan = pan_body.add_joint(); j_pan.name = "joint_head_pan"; j_pan.type = mujoco.mjtJoint.mjJNT_HINGE
    j_pan.axis = [0, 0, 1]; j_pan.range = [-1.5708, 1.5708]; j_pan.armature = 0.002; j_pan.damping = [0.06, 0, 0]; j_pan.frictionloss = 0.04
    add_stl_vis(pan_body, "stl_05_vis", "stl_05", [-0.01130, -0.0160, 0.029525], _rx(-90.0), "print_cyan")
    gt_srv = pan_body.add_geom(); gt_srv.name = "sts3215_tilt_vis"; gt_srv.type = mujoco.mjtGeom.mjGEOM_BOX
    gt_srv.pos = [-0.0113, 0.0, 0.042]; gt_srv.size = [0.0226, 0.0175, 0.01235]
    gt_srv.group = 2; gt_srv.contype = 0; gt_srv.conaffinity = 0; gt_srv.material = "servo_navy"; gt_srv.density = 0; gt_srv.mass = 0
    for sy, hnm in [(-0.019, "tilt_horn_R"), (+0.019, "tilt_idle_L")]:
      gh = pan_body.add_geom(); gh.name = hnm; gh.type = mujoco.mjtGeom.mjGEOM_CYLINDER
      gh.pos = [0.0, sy, 0.042]; gh.size = [0.010, 0.002, 0]; gh.quat = _mat_to_quat(_rx(90.0))
      gh.group = 2; gh.contype = 0; gh.conaffinity = 0; gh.material = "horn_silver"; gh.density = 0; gh.mass = 0

    # DOF #2: Head Tilt Link + RealSense D455 + 2x M4 rear screws + USB-C cable
    tilt_body = pan_body.add_body(); tilt_body.name = "head_tilt_link"
    tilt_body.pos = [0.0, 0.0, 0.042]; tilt_body.mass = 0.172; tilt_body.ipos = [0.040, 0.0, 0.0]; tilt_body.inertia = [2.4e-4, 8e-5, 2.7e-4]
    j_tilt = tilt_body.add_joint(); j_tilt.name = "joint_head_tilt"; j_tilt.type = mujoco.mjtJoint.mjJNT_HINGE
    j_tilt.axis = [0, 1, 0]; j_tilt.range = [-0.262, 1.187]; j_tilt.armature = 0.002; j_tilt.damping = [0.06, 0, 0]; j_tilt.frictionloss = 0.06
    add_stl_vis(tilt_body, "stl_06_vis", "stl_06", [0.0375, 0.0, 0.0], _ry(-90.0), "print_cyan")
    for sy, snm in [(-0.0475, "m4_screw_R"), (+0.0475, "m4_screw_L")]:
      gs = tilt_body.add_geom(); gs.name = snm; gs.type = mujoco.mjtGeom.mjGEOM_CYLINDER
      gs.pos = [0.030, sy, 0.0]; gs.size = [0.0035, 0.003, 0]; gs.quat = _mat_to_quat(_ry(90.0))
      gs.group = 2; gs.contype = 0; gs.conaffinity = 0; gs.material = "m4_screw"; gs.density = 0; gs.mass = 0
    gd_v = tilt_body.add_geom(); gd_v.name = "d455_body_vis"; gd_v.type = mujoco.mjtGeom.mjGEOM_BOX
    gd_v.pos = [0.0505, 0.0, 0.0]; gd_v.size = [0.013, 0.062, 0.0145]
    gd_v.group = 2; gd_v.contype = 0; gd_v.conaffinity = 0; gd_v.material = "cam_housing"; gd_v.density = 0; gd_v.mass = 0
    gd_g = tilt_body.add_geom(); gd_g.name = "d455_glass_vis"; gd_g.type = mujoco.mjtGeom.mjGEOM_BOX
    gd_g.pos = [0.0635, 0.0, 0.0]; gd_g.size = [0.0015, 0.058, 0.0115]
    gd_g.group = 2; gd_g.contype = 0; gd_g.conaffinity = 0; gd_g.material = "cam_glass"; gd_g.density = 0; gd_g.mass = 0
    g_usb = tilt_body.add_geom(); g_usb.name = "d455_usbc_plug_vis"; g_usb.type = mujoco.mjtGeom.mjGEOM_CYLINDER
    g_usb.pos = [0.048, -0.040, -0.028]; g_usb.size = [0.0055, 0.014, 0]
    g_usb.group = 2; g_usb.contype = 0; g_usb.conaffinity = 0; g_usb.material = "usb_cable"; g_usb.density = 0; g_usb.mass = 0
    g_cab = tilt_body.add_geom(); g_cab.name = "d455_usbc_cable_vis"; g_cab.type = mujoco.mjtGeom.mjGEOM_CAPSULE
    g_cab.fromto = [0.048, -0.040, -0.042, 0.036, -0.040, -0.105]; g_cab.size = [0.0032, 0, 0]
    g_cab.group = 2; g_cab.contype = 0; g_cab.conaffinity = 0; g_cab.material = "usb_cable"; g_cab.density = 0; g_cab.mass = 0

    lens_local = np.array([0.066, 0.0, 0.0])
    hv, hh = math.radians(32.02), math.radians(39.75)
    for rnm, dvec, rlen, rcol, rw in [
        ("fov_ray_ctr", [1.0, 0.0, 0.0], 1.1, [1.00, 0.82, 0.15, 0.85], 0.0035),
        ("fov_ray_tl",  [1.0, +math.tan(hh), +math.tan(hv)], 1.0, [0.20, 0.90, 0.40, 0.70], 0.0025),
        ("fov_ray_tr",  [1.0, -math.tan(hh), +math.tan(hv)], 1.0, [0.20, 0.90, 0.40, 0.70], 0.0025),
        ("fov_ray_bl",  [1.0, +math.tan(hh), -math.tan(hv)], 1.0, [0.20, 0.90, 0.40, 0.70], 0.0025),
        ("fov_ray_br",  [1.0, -math.tan(hh), -math.tan(hv)], 1.0, [0.20, 0.90, 0.40, 0.70], 0.0025),
    ]:
      dv = np.asarray(dvec, float); dv /= np.linalg.norm(dv)
      pos, hsz, quat = _box_between(lens_local, lens_local + rlen * dv, half_w=rw)
      gr = tilt_body.add_geom(); gr.name = rnm; gr.type = mujoco.mjtGeom.mjGEOM_BOX
      gr.pos = pos; gr.size = hsz; gr.quat = quat; gr.group = 2; gr.contype = 0; gr.conaffinity = 0; gr.rgba = rcol; gr.density = 0; gr.mass = 0

    R_cam_local = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    cam = tilt_body.add_camera(); cam.name = "head_cam"; cam.pos = lens_local.tolist(); cam.quat = _mat_to_quat(R_cam_local); cam.fovy = 64.0344

    for aname, jname, rng in [("act_head_pan", "joint_head_pan", [-1.5708, 1.5708]), ("act_head_tilt", "joint_head_tilt", [-0.262, 1.187])]:
      act = spec.add_actuator(); act.name = aname; act.target = jname
      act.trntype = mujoco.mjtTrn.mjTRN_JOINT; act.dyntype = mujoco.mjtDyn.mjDYN_NONE
      act.gaintype = mujoco.mjtGain.mjGAIN_FIXED; act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
      act.gainprm[0] = 6.0; act.biasprm[1] = -6.0; act.biasprm[2] = -0.35
      act.forcerange = [-1.91, 1.91]; act.ctrlrange = rng

    # Named floor-assembly inspection cameras (first camera = default assembly overview!)
    def add_cam(name, pos, tgt, fovy=44.0, up_vec=(0.0, 0.0, 1.0)):
      p, t = np.asarray(pos, float), np.asarray(tgt, float)
      fwd = t - p; fwd /= np.linalg.norm(fwd)
      right = np.cross(fwd, up_vec); right /= np.linalg.norm(right)
      up = np.cross(right, fwd)
      c = wb.add_camera(); c.name = name; c.pos = p.tolist()
      c.quat = _mat_to_quat(np.column_stack([right, up, -fwd])); c.fovy = fovy

    add_cam("floor_assembly",    [-0.78, -1.25, 0.92], [0.08, 0.0, 0.22], fovy=44.0)
    add_cam("floor_top_plan",    [0.02, -0.01, 1.75],  [0.02, 0.0, 0.05], fovy=48.0, up_vec=(0.0, 1.0, 0.0))
    add_cam("floor_head_zoom",   [0.98, -0.36, 0.72],  [0.68, 0.0, 0.56], fovy=36.0)
    add_cam("floor_joints_zoom", [0.42, -0.78, 0.45],  [0.45, 0.0, 0.22], fovy=42.0)

    return spec

  def _build_spec(self) -> mujoco.MjSpec:
    if self.assembly_mode:
      return self._build_floor_assembly_spec()
    spec = mujoco.MjSpec.from_file(str(DRAGONBOT_XML))
    spec.option.timestep = 0.002

    # Add actual ready-to-print STL meshes (mm -> m scale = 0.001)
    stl_meshes = {
        "stl_buttress": "01_rear_deck_buttress.stl",
        "stl_02a":      "02a_knee_socket_upper_boom.stl",
        "stl_02b":      "02b_knee_socket_lower_xbar.stl",
        "stl_03":       "03_t_boom_reinforcer.stl",
        "stl_04":       "04_pan_base_so101.stl",
        "stl_05":       "05_pan_tilt_turret_so101.stl",
        "stl_06":       "06_d455_tilt_yoke_so101.stl",
        "stl_08a":      "08a_wrist_d435_clamp_body.stl",
        "stl_08b":      "08b_wrist_d435_clamp_cap.stl",
    }
    for mname, fname in stl_meshes.items():
      mesh = spec.add_mesh()
      mesh.name = mname
      mesh.file = str(STL_DIR / fname)
      mesh.scale = [0.001, 0.001, 0.001]

    # Materials
    def add_mat(name, rgba, metallic=0.0, roughness=0.45):
      m = spec.add_material()
      m.name = name
      m.rgba = rgba
      m.metallic = metallic
      m.roughness = roughness

    add_mat("alu_black",   [0.09, 0.10, 0.12, 1.0], metallic=0.65, roughness=0.35)
    add_mat("print_org",   [0.95, 0.48, 0.12, 1.0], metallic=0.05, roughness=0.45)
    add_mat("print_cyan",  [0.16, 0.68, 0.90, 1.0], metallic=0.05, roughness=0.45)
    add_mat("servo_navy",  [0.13, 0.16, 0.22, 1.0], metallic=0.20, roughness=0.40)
    add_mat("horn_silver", [0.84, 0.86, 0.89, 1.0], metallic=0.80, roughness=0.25)
    add_mat("usb_cable",   [0.07, 0.07, 0.08, 1.0], metallic=0.05, roughness=0.60)
    add_mat("m4_screw",    [0.08, 0.08, 0.09, 1.0], metallic=0.70, roughness=0.30)

    # Studio environment: epoxy floor + lighting + floor sweet spot + bottle/shoe + side bins + 3-tier shelf
    wb = spec.worldbody
    fl = wb.add_geom()
    fl.name = "garage_floor"; fl.type = mujoco.mjtGeom.mjGEOM_PLANE
    fl.size = [6.0, 6.0, 0.05]; fl.rgba = [0.76, 0.78, 0.80, 1.0]
    l1 = wb.add_light(); l1.pos = [1.2, -1.2, 3.2]; l1.dir = [-0.25, 0.25, -1.0]; l1.diffuse = [0.85, 0.85, 0.85]
    l2 = wb.add_light(); l2.pos = [-1.0, 1.4, 2.6]; l2.dir = [0.3, -0.3, -1.0]; l2.diffuse = [0.45, 0.45, 0.48]

    for nm, pos, sz, col in [
        ("mat_sweet", [0.62, 0.0, 0.0018],  [0.08, 0.14, 0.0018], [0.15, 0.82, 0.35, 0.55]),
        ("mat_ext",   [0.605, 0.0, 0.0010], [0.135, 0.20, 0.0010], [0.95, 0.78, 0.15, 0.32]),
        ("mat_near",  [0.41, 0.0, 0.0007],  [0.06, 0.20, 0.0007], [0.20, 0.68, 0.95, 0.28]),
    ]:
      g = wb.add_geom(); g.name = nm; g.type = mujoco.mjtGeom.mjGEOM_BOX
      g.pos = pos; g.size = sz; g.contype = 0; g.conaffinity = 0; g.rgba = col

    # Target objects in sweet spot
    gb = wb.add_geom(); gb.name = "bottle"; gb.type = mujoco.mjtGeom.mjGEOM_CYLINDER
    gb.pos = [0.64, -0.09, 0.10]; gb.size = [0.0325, 0.10, 0]; gb.contype = 0; gb.conaffinity = 0; gb.rgba = [0.12, 0.55, 0.95, 0.95]
    gc = wb.add_geom(); gc.name = "bottle_cap"; gc.type = mujoco.mjtGeom.mjGEOM_CYLINDER
    gc.pos = [0.64, -0.09, 0.208]; gc.size = [0.015, 0.010, 0]; gc.contype = 0; gc.conaffinity = 0; gc.rgba = [0.95, 0.95, 0.95, 1.0]
    gs = wb.add_geom(); gs.name = "shoe"; gs.type = mujoco.mjtGeom.mjGEOM_BOX
    gs.pos = [0.61, 0.02, 0.042]; gs.size = [0.048, 0.125, 0.042]; gs.contype = 0; gs.conaffinity = 0; gs.rgba = [0.42, 0.50, 0.32, 1.0]
    gso = wb.add_geom(); gso.name = "shoe_sole"; gso.type = mujoco.mjtGeom.mjGEOM_BOX
    gso.pos = [0.61, 0.02, 0.012]; gso.size = [0.050, 0.128, 0.012]; gso.contype = 0; gso.conaffinity = 0; gso.rgba = [0.93, 0.93, 0.91, 1.0]

    # Left & Right side bins to verify ±90 deg Pan view
    for nm, pos, col in [
        ("left_bin",  [0.75, +0.75, 0.12], [0.92, 0.45, 0.12, 1.0]),
        ("right_bin", [0.75, -0.75, 0.12], [0.18, 0.78, 0.78, 1.0]),
    ]:
      g = wb.add_geom(); g.name = nm; g.type = mujoco.mjtGeom.mjGEOM_BOX
      g.pos = pos; g.size = [0.12, 0.12, 0.12]; g.contype = 0; g.conaffinity = 0; g.rgba = col

    # 3-Tier Shelf at x = 1.05 m (0.42 / 0.68 / 0.95 m)
    for idx, (sz, col) in enumerate([(0.42, [0.90, 0.58, 0.18, 1]), (0.68, [0.88, 0.25, 0.25, 1]), (0.95, [0.65, 0.30, 0.88, 1])]):
      sh = wb.add_geom(); sh.name = f"shelf_{idx}"; sh.type = mujoco.mjtGeom.mjGEOM_BOX
      sh.pos = [1.05, 0.0, sz - 0.012]; sh.size = [0.16, 0.45, 0.012]; sh.contype = 0; sh.conaffinity = 0; sh.rgba = [0.35, 0.36, 0.40, 0.85]
      bx = wb.add_geom(); bx.name = f"sh_obj_{idx}"; bx.type = mujoco.mjtGeom.mjGEOM_BOX
      bx.pos = [0.95, -0.14 + 0.14 * idx, sz + 0.045]; bx.size = [0.038, 0.038, 0.045]; bx.contype = 0; bx.conaffinity = 0; bx.rgba = col
    for sy in [-0.44, 0.44]:
      up = wb.add_geom(); up.name = f"sh_p_{sy:.2f}"; up.type = mujoco.mjtGeom.mjGEOM_BOX
      up.pos = [1.05, sy, 0.55]; up.size = [0.015, 0.015, 0.55]; up.contype = 0; up.conaffinity = 0; up.rgba = [0.22, 0.23, 0.26, 1.0]

    # Remove old single rear mast & fixed head_cam from base_link
    base_body = spec.body("base_link")
    for g in list(base_body.geoms):
      if g.name in {"head_mast_col", "head_d455_col", "head_mast_vis", "head_mast_foot_vis",
                    "head_mast_bracket_vis", "head_d455_vis", "head_d455_glass_vis"}:
        spec.delete(g)
    for c in list(base_body.cameras):
      if c.name == "head_cam":
        spec.delete(c)

    # Highlight Vive Tracker 3.0 pucks so clearance is immediately visible
    for vname, vpos, vcol in [("vive_puck_a", [0.251, 0.233, 0.405], [0.10, 0.90, 0.95, 0.95]),
                              ("vive_puck_b", [-0.251, -0.233, 0.405], [0.98, 0.45, 0.12, 0.95])]:
      gv = base_body.add_geom(); gv.name = vname; gv.type = mujoco.mjtGeom.mjGEOM_CYLINDER
      gv.pos = vpos; gv.size = [0.038, 0.016, 0.0]; gv.group = 2; gv.contype = 0; gv.conaffinity = 0; gv.rgba = vcol; gv.density = 0; gv.mass = 0

    # ==========================================================================
    # REDESIGNED 2-PIECE SPLIT-CLAMP + SLIDE-IN WRIST D435 MOUNT ON link_6
    # ==========================================================================
    l6 = spec.body("link_6")
    for g in list(l6.geoms):
      if g.name in {"wrist_d435_vis", "wrist_d435_glass_vis", "wrist_d435_mount_vis", "wrist_d435_mount_pad_vis", "wrist_d435_col"}:
        spec.delete(g)
      elif g.name == "wrist_adapter_vis":
        # Match actual black 3D-printed Ø66mm YAM->Aero-Hand adapter (IMG_8234-8236)
        g.pos = [0.0, 0.0, 0.0205]
        g.size = [0.033, 0.0205, 0.0]
        g.material = "alu_black"

    # 08a lower clamp body + slide-in D435 sleeve (cyan) & 08b upper clamp cap + T-nut pockets (orange)
    g_w8a = l6.add_geom()
    g_w8a.name = "stl_08a_wrist_vis"; g_w8a.type = mujoco.mjtGeom.mjGEOM_MESH
    g_w8a.meshname = "stl_08a"
    g_w8a.pos = [0.002424, 0.036409, -0.000676]
    g_w8a.group = 2; g_w8a.contype = 0; g_w8a.conaffinity = 0
    g_w8a.material = "print_cyan"; g_w8a.density = 0; g_w8a.mass = 0

    g_w8b = l6.add_geom()
    g_w8b.name = "stl_08b_wrist_vis"; g_w8b.type = mujoco.mjtGeom.mjGEOM_MESH
    g_w8b.meshname = "stl_08b"
    g_w8b.pos = [0.0, -0.020000, 0.0170]
    g_w8b.group = 2; g_w8b.contype = 0; g_w8b.conaffinity = 0
    g_w8b.material = "print_org"; g_w8b.density = 0; g_w8b.mass = 0

    # 2x M5x10 button-head screws + 2020 M5 T-nuts tying 08a <-> 08b around black ~Ø66mm adapter
    for sx_b, btag in [(-0.0463, "L"), (0.0463, "R")]:
      gb_m5 = l6.add_geom(); gb_m5.name = f"wrist_clamp_m5_{btag}"
      gb_m5.type = mujoco.mjtGeom.mjGEOM_CYLINDER
      gb_m5.pos = [sx_b, 0.0005, 0.028]; gb_m5.size = [0.0026, 0.0055, 0.0]
      gb_m5.quat = _mat_to_quat(_rx(90.0))
      gb_m5.group = 2; gb_m5.contype = 0; gb_m5.conaffinity = 0
      gb_m5.material = "horn_silver"; gb_m5.density = 0; gb_m5.mass = 0
      gt_nut = l6.add_geom(); gt_nut.name = f"wrist_clamp_tnut_{btag}"
      gt_nut.type = mujoco.mjtGeom.mjGEOM_BOX
      gt_nut.pos = [sx_b, -0.0058, 0.028]; gt_nut.size = [0.004, 0.0026, 0.0065]
      gt_nut.group = 2; gt_nut.contype = 0; gt_nut.conaffinity = 0
      gt_nut.material = "horn_silver"; gt_nut.density = 0; gt_nut.mass = 0

    # RealSense D435 seated inside slide-in sleeve (+26 deg Pinky-Bias LEVEL: [+8, +55.5, +26] mm, 0° roll, -2° pitch, +11° inward yaw!)
    R_l6_d435 = _ry(-11.0) @ _rx(-2.0)
    R_wcam = np.column_stack([R_l6_d435[:, 0], -R_l6_d435[:, 1], -R_l6_d435[:, 2]])
    q_wcam = _mat_to_quat(R_wcam)
    d435_ctr = np.array([0.008, 0.0555, 0.026])
    d435_lens = d435_ctr + R_l6_d435 @ np.array([0.0175, 0.0, 0.0135])
    for c in l6.cameras:
      if c.name == "wrist_cam":
        c.pos = d435_lens.tolist()
        c.quat = q_wcam
        c.fovy = 42.9786
    g_wd = l6.add_geom(); g_wd.name = "wrist_d435_vis"; g_wd.type = mujoco.mjtGeom.mjGEOM_BOX
    g_wd.pos = d435_ctr.tolist(); g_wd.size = [0.045, 0.0125, 0.0125]; g_wd.quat = q_wcam
    g_wd.group = 2; g_wd.contype = 0; g_wd.conaffinity = 0; g_wd.material = "cam_housing"; g_wd.density = 0; g_wd.mass = 0
    g_wg = l6.add_geom(); g_wg.name = "wrist_d435_glass_vis"; g_wg.type = mujoco.mjtGeom.mjGEOM_BOX
    g_wg.pos = (d435_ctr + 0.0126 * R_l6_d435[:, 2]).tolist(); g_wg.size = [0.042, 0.0095, 0.0015]; g_wg.quat = q_wcam
    g_wg.group = 2; g_wg.contype = 0; g_wg.conaffinity = 0; g_wg.material = "cam_glass"; g_wg.density = 0; g_wg.mass = 0
    g_wc = l6.add_geom(); g_wc.name = "wrist_d435_col"; g_wc.type = mujoco.mjtGeom.mjGEOM_BOX
    g_wc.pos = d435_ctr.tolist(); g_wc.size = [0.048, 0.0155, 0.0155]; g_wc.quat = q_wcam
    g_wc.group = 3; g_wc.contype = 1; g_wc.conaffinity = 1; g_wc.rgba = [0.25, 0.70, 0.95, 0.30]; g_wc.density = 0; g_wc.mass = 0
    # Add wrist_closeup camera attached to link_6 so you can inspect the split clamp & slide-in D435 up close!
    c_wcl = l6.add_camera()
    c_wcl.name = "wrist_closeup"
    p_wc, t_wc = np.array([-0.15, 0.14, 0.15]), np.array([-0.01, 0.025, 0.03])
    f_wc = t_wc - p_wc; f_wc /= np.linalg.norm(f_wc)
    r_wc = np.cross(f_wc, [0.0, -1.0, 0.0]); r_wc /= np.linalg.norm(r_wc)
    u_wc = np.cross(r_wc, f_wc)
    c_wcl.pos = p_wc.tolist(); c_wcl.quat = _mat_to_quat(np.column_stack([r_wc, u_wc, -f_wc])); c_wcl.fovy = 42.0

    # ==========================================================================
    # DRAGON-CRANE v2.1 ZERO-CUT REAR H-FRAME (with realistic 15.7 Hz elastic pitch mode)
    # ==========================================================================
    off = np.array([-0.285, 0.0, 0.520])
    crane_body = base_body.add_body()
    crane_body.name = "dragon_crane_frame"
    crane_body.pos = off.tolist()
    crane_body.mass = 2.00
    crane_body.ipos = [0.08, 0.0, 0.42]
    crane_body.inertia = [0.35, 0.35, 0.12]

    jf = crane_body.add_joint()
    jf.name = "mast_flex_pitch"
    jf.type = mujoco.mjtJoint.mjJNT_HINGE
    jf.axis = [0, 1, 0]
    jf.stiffness = [3882.0, 0.0, 0.0]
    jf.damping = [4.5, 0.0, 0.0]
    jf.range = [-0.05, 0.05]

    # Exact 6 uncut black 2020 aluminum rails (2x 1220mm + 4x 500mm)
    rails = [
        ("crane_post_L",   [-0.285,  0.152, 0.085], [-0.285,  0.152, 1.305]),
        ("crane_post_R",   [-0.285, -0.152, 0.085], [-0.285, -0.152, 1.305]),
        ("crane_xbar_top", [-0.285, -0.250, 1.315], [-0.285,  0.250, 1.315]),
        ("crane_xbar_mid", [-0.265, -0.250, 0.960], [-0.265,  0.250, 0.960]),
        ("crane_boom_ctr", [-0.295,  0.000, 1.340], [ 0.205,  0.000, 1.340]),
        ("crane_knee_45",  [-0.265,  0.000, 0.972], [ 0.088,  0.000, 1.325]),
    ]
    for rname, p0, p1 in rails:
      pos, hsz, quat = _box_between(np.array(p0) - off, np.array(p1) - off, half_w=0.010)
      gv = crane_body.add_geom(); gv.name = rname + "_vis"; gv.type = mujoco.mjtGeom.mjGEOM_BOX
      gv.pos = pos; gv.size = hsz; gv.quat = quat; gv.group = 2; gv.contype = 0; gv.conaffinity = 0
      gv.material = "alu_black"; gv.density = 0; gv.mass = 0
      gc = crane_body.add_geom(); gc.name = rname + "_col"; gc.type = mujoco.mjtGeom.mjGEOM_BOX
      gc.pos = pos; gc.size = hsz; gc.quat = quat; gc.group = 3; gc.contype = 1; gc.conaffinity = 1
      gc.rgba = [0.2, 0.8, 0.95, 0.28]; gc.density = 0; gc.mass = 0

    def add_stl_vis(body, name, mesh_name, pos_base_or_local, R_mat, mat_name, is_crane=True):
      g = body.add_geom()
      g.name = name
      g.type = mujoco.mjtGeom.mjGEOM_MESH
      g.meshname = mesh_name
      g.pos = (np.asarray(pos_base_or_local) - off).tolist() if is_crane else list(pos_base_or_local)
      g.quat = _mat_to_quat(R_mat)
      g.group = 2; g.contype = 0; g.conaffinity = 0
      g.material = mat_name; g.density = 0; g.mass = 0

    # Mount ACTUAL 3D-printed STLs onto crane_body with exact 0.0 mm alignment!
    # 01_rear_deck_buttress (L & R): native (0,0,0) at (x=-0.275, y=+-0.152, z=0.379)
    for tag, sy in [("L", 0.152), ("R", -0.152)]:
      add_stl_vis(crane_body, f"stl_butt_{tag}", "stl_buttress",
                  [-0.275 + 0.05475, sy - 0.0155, 0.379 + 0.070], _rx(-90.0), "print_org")

    # 02b_knee_socket_lower_xbar: native upright, Z_min=-4.5mm sits at z=0.970-0.0045
    add_stl_vis(crane_body, "stl_02b_vis", "stl_02b",
                [-0.265 + 0.006, 0.0, 0.970 - 0.0045], np.eye(3), "print_org")

    # 02a_knee_socket_upper_boom: flipped upside-down bolted under boom_ctr at (x=+0.102, z=1.330)
    R_02a = _ry(180.0) @ _rx(-90.0)
    p_stl_origin_02a = R_02a @ np.array([-0.004, 0.02724, 0.01525])
    add_stl_vis(crane_body, "stl_02a_vis", "stl_02a",
                np.array([0.102, 0.0, 1.330]) - p_stl_origin_02a, R_02a, "print_org")

    # 03_t_boom_reinforcer: native upright, native (0,0,0) at (-0.285, 0, 1.325); STL origin = (-28.38, 0, +18.0) mm
    add_stl_vis(crane_body, "stl_03_vis", "stl_03",
                [-0.285 + 0.02838, 0.0, 1.325 - 0.018], np.eye(3), "print_org")

    # 04_pan_base_so101: native upright, native (0,0,0) at (+0.205, 0, 1.340); STL origin = (-7.55, 0, +15.25) mm
    add_stl_vis(crane_body, "stl_04_vis", "stl_04",
                [0.205 + 0.00755, 0.0, 1.340 - 0.01525], np.eye(3), "print_org")

    # STS3215 #1 (Pan Servo) sitting upright inside 04_pan_base_so101 + silver 25T top horn!
    # Pocket X in [+0.208 .. +0.2536] (center +0.2308), Pan Z-axis shaft at +0.2421, top of pocket z = 1.36075
    gp_srv = crane_body.add_geom(); gp_srv.name = "sts3215_pan_vis"; gp_srv.type = mujoco.mjtGeom.mjGEOM_BOX
    gp_srv.pos = (np.array([0.2308, 0.0, 1.347]) - off).tolist(); gp_srv.size = [0.0226, 0.01235, 0.0175]
    gp_srv.group = 2; gp_srv.contype = 0; gp_srv.conaffinity = 0; gp_srv.material = "servo_navy"; gp_srv.density = 0; gp_srv.mass = 0
    gp_h = crane_body.add_geom(); gp_h.name = "pan_horn_vis"; gp_h.type = mujoco.mjtGeom.mjGEOM_CYLINDER
    gp_h.pos = (np.array([0.2421, 0.0, 1.3665]) - off).tolist(); gp_h.size = [0.010, 0.002, 0]
    gp_h.group = 2; gp_h.contype = 0; gp_h.conaffinity = 0; gp_h.material = "horn_silver"; gp_h.density = 0; gp_h.mass = 0

    # ==========================================================================
    # DOF #1: HEAD PAN LINK (ACTUAL 05_pan_tilt_turret_so101.stl + STS3215 #2!)
    # ==========================================================================
    pan_origin = np.array([0.2421, 0.0, 1.3685])
    pan_body = crane_body.add_body()
    pan_body.name = "head_pan_link"
    pan_body.pos = (pan_origin - off).tolist()
    pan_body.mass = 0.105
    pan_body.ipos = [-0.005, 0.0, 0.032]
    pan_body.inertia = [0.000045, 0.000045, 0.000035]

    j_pan = pan_body.add_joint()
    j_pan.name = "joint_head_pan"
    j_pan.type = mujoco.mjtJoint.mjJNT_HINGE
    j_pan.axis = [0, 0, 1]
    j_pan.range = [-1.5708, 1.5708]
    j_pan.armature = 0.002
    j_pan.damping = [0.06, 0.0, 0.0]
    j_pan.frictionloss = 0.04

    # Mount ACTUAL 05_pan_tilt_turret_so101.stl: native (0,0,0) = Pan horn bottom center!
    # Native->STL was Rx(+90), shift (+11.30, +29.525, +16.0) mm -> STL->Native = Rx(-90), offset (-11.30, -16.0, +29.525) mm!
    add_stl_vis(pan_body, "stl_05_vis", "stl_05", [-0.01130, -0.0160, 0.029525], _rx(-90.0), "print_cyan", is_crane=False)

    # Collision box for Pan turret
    gt_c = pan_body.add_geom(); gt_c.name = "pan_turret_col"; gt_c.type = mujoco.mjtGeom.mjGEOM_BOX
    gt_c.pos = [-0.011, 0.0, 0.030]; gt_c.size = [0.028, 0.017, 0.029]
    gt_c.group = 3; gt_c.contype = 1; gt_c.conaffinity = 1; gt_c.rgba = [0.16, 0.65, 0.88, 0.30]; gt_c.density = 0; gt_c.mass = 0

    # STS3215 #2 (Tilt Servo) inside 05_pan_tilt_turret_so101 (X in [-0.0341..+0.0115], center -0.0113, Z=0.042)
    gt_srv = pan_body.add_geom(); gt_srv.name = "sts3215_tilt_vis"; gt_srv.type = mujoco.mjtGeom.mjGEOM_BOX
    gt_srv.pos = [-0.0113, 0.0, 0.042]; gt_srv.size = [0.0226, 0.0175, 0.01235]
    gt_srv.group = 2; gt_srv.contype = 0; gt_srv.conaffinity = 0; gt_srv.material = "servo_navy"; gt_srv.density = 0; gt_srv.mass = 0
    # Active 25T metal horn (-Y right) + coaxial idle wheel (+Y left)!
    for sy, hnm in [(-0.019, "tilt_horn_R"), (+0.019, "tilt_idle_L")]:
      gh = pan_body.add_geom(); gh.name = hnm; gh.type = mujoco.mjtGeom.mjGEOM_CYLINDER
      gh.pos = [0.0, sy, 0.042]; gh.size = [0.010, 0.002, 0]; gh.quat = _mat_to_quat(_rx(90.0))
      gh.group = 2; gh.contype = 0; gh.conaffinity = 0; gh.material = "horn_silver"; gh.density = 0; gh.mass = 0

    # ==========================================================================
    # DOF #2: HEAD TILT LINK (ACTUAL 06_d455_tilt_yoke_so101.stl + D455 + 2x M4 + USB-C!)
    # ==========================================================================
    tilt_body = pan_body.add_body()
    tilt_body.name = "head_tilt_link"
    tilt_body.pos = [0.0, 0.0, 0.042]    # Exact Tilt Y-axis coaxial over Pan Z-axis (z = 1.4105 m in base_link!)
    tilt_body.mass = 0.172               # D455 (100g) + new flat rear-M4 yoke (42g) + USB-C cable head (30g)
    tilt_body.ipos = [0.040, 0.0, 0.0]
    tilt_body.inertia = [0.00024, 0.00008, 0.00027]

    j_tilt = tilt_body.add_joint()
    j_tilt.name = "joint_head_tilt"
    j_tilt.type = mujoco.mjtJoint.mjJNT_HINGE
    j_tilt.axis = [0, 1, 0]              # + = TILT DOWN, - = TILT UP
    j_tilt.range = [-0.262, 1.187]       # -15 deg UP .. +68 deg DOWN (0 collisions across full +-90 Pan!)
    j_tilt.armature = 0.002
    j_tilt.damping = [0.06, 0.0, 0.0]
    j_tilt.frictionloss = 0.06

    # Mount ACTUAL 06_d455_tilt_yoke_so101.stl: STL->Native = Ry(-90), offset (+0.0375, 0, 0) (EXACT 0.0 mm!)
    add_stl_vis(tilt_body, "stl_06_vis", "stl_06", [0.0375, 0.0, 0.0], _ry(-90.0), "print_cyan", is_crane=False)

    # Exact 2x Black M4 Socket-Head Screws at y = +-47.5 mm (95.0 mm pitch) behind the flat rear plate!
    for sy, snm in [(-0.0475, "m4_screw_R"), (+0.0475, "m4_screw_L")]:
      gs = tilt_body.add_geom(); gs.name = snm; gs.type = mujoco.mjtGeom.mjGEOM_CYLINDER
      gs.pos = [0.030, sy, 0.0]; gs.size = [0.0035, 0.003, 0]; gs.quat = _mat_to_quat(_ry(90.0))
      gs.group = 2; gs.contype = 0; gs.conaffinity = 0; gs.material = "m4_screw"; gs.density = 0; gs.mass = 0

    # Intel RealSense D455 bolted flush against the flat X=+0.0375 rear plate! (124 x 29 x 26 mm)
    gd_v = tilt_body.add_geom(); gd_v.name = "d455_body_vis"; gd_v.type = mujoco.mjtGeom.mjGEOM_BOX
    gd_v.pos = [0.0505, 0.0, 0.0]; gd_v.size = [0.013, 0.062, 0.0145]
    gd_v.group = 2; gd_v.contype = 0; gd_v.conaffinity = 0; gd_v.material = "cam_housing"; gd_v.density = 0; gd_v.mass = 0
    gd_g = tilt_body.add_geom(); gd_g.name = "d455_glass_vis"; gd_g.type = mujoco.mjtGeom.mjGEOM_BOX
    gd_g.pos = [0.0635, 0.0, 0.0]; gd_g.size = [0.0015, 0.058, 0.0115]
    gd_g.group = 2; gd_g.contype = 0; gd_g.conaffinity = 0; gd_g.material = "cam_glass"; gd_g.density = 0; gd_g.mass = 0
    gd_c = tilt_body.add_geom(); gd_c.name = "d455_head_col"; gd_c.type = mujoco.mjtGeom.mjGEOM_BOX
    gd_c.pos = [0.049, 0.0, 0.0]; gd_c.size = [0.016, 0.064, 0.016]
    gd_c.group = 3; gd_c.contype = 1; gd_c.conaffinity = 1; gd_c.rgba = [0.2, 0.8, 0.95, 0.30]; gd_c.density = 0; gd_c.mass = 0

    # Realistic USB-C Plug & Stub Cable exiting STRAIGHT DOWN on the RIGHT side (-Y = -0.040 m, matching IMG_8216_2!)
    g_usb = tilt_body.add_geom(); g_usb.name = "d455_usbc_plug_vis"; g_usb.type = mujoco.mjtGeom.mjGEOM_CYLINDER
    g_usb.pos = [0.048, -0.040, -0.028]; g_usb.size = [0.0055, 0.014, 0]
    g_usb.group = 2; g_usb.contype = 0; g_usb.conaffinity = 0; g_usb.material = "usb_cable"; g_usb.density = 0; g_usb.mass = 0
    g_cab = tilt_body.add_geom(); g_cab.name = "d455_usbc_cable_vis"; g_cab.type = mujoco.mjtGeom.mjGEOM_CAPSULE
    g_cab.fromto = [0.048, -0.040, -0.042, 0.036, -0.040, -0.105]; g_cab.size = [0.0032, 0, 0]
    g_cab.group = 2; g_cab.contype = 0; g_cab.conaffinity = 0; g_cab.material = "usb_cable"; g_cab.density = 0; g_cab.mass = 0

    # Live 64.03-deg Vertical x 79.5-deg Horizontal FOV Cone Rays attached to tilt_body!
    lens_local = np.array([0.066, 0.0, 0.0])
    hv = math.radians(32.02)
    hh = math.radians(39.75)
    ray_specs = [
        ("fov_ray_ctr",  [1.0, 0.0, 0.0],                                   1.55, [1.00, 0.82, 0.15, 0.85], 0.0035),
        ("fov_ray_tl",   [1.0, +math.tan(hh), +math.tan(hv)],               1.45, [0.20, 0.90, 0.40, 0.70], 0.0025),
        ("fov_ray_tr",   [1.0, -math.tan(hh), +math.tan(hv)],               1.45, [0.20, 0.90, 0.40, 0.70], 0.0025),
        ("fov_ray_bl",   [1.0, +math.tan(hh), -math.tan(hv)],               1.45, [0.20, 0.90, 0.40, 0.70], 0.0025),
        ("fov_ray_br",   [1.0, -math.tan(hh), -math.tan(hv)],               1.45, [0.20, 0.90, 0.40, 0.70], 0.0025),
    ]
    for rnm, dvec, rlen, rcol, rw in ray_specs:
      dv = np.asarray(dvec, float); dv /= np.linalg.norm(dv)
      pos, hsz, quat = _box_between(lens_local, lens_local + rlen * dv, half_w=rw)
      gr = tilt_body.add_geom(); gr.name = rnm; gr.type = mujoco.mjtGeom.mjGEOM_BOX
      gr.pos = pos; gr.size = hsz; gr.quat = quat
      gr.group = 2; gr.contype = 0; gr.conaffinity = 0; gr.rgba = rcol; gr.density = 0; gr.mass = 0

    # Calibrated RealSense D455 head_cam attached to head_tilt_link!
    R_cam_local = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    cam = tilt_body.add_camera()
    cam.name = "head_cam"
    cam.pos = lens_local.tolist()
    cam.quat = _mat_to_quat(R_cam_local)
    cam.fovy = 64.0344

    # STS3215 Position Actuators (7.4V stall = 1.91 N*m)
    for aname, jname, rng in [
        ("act_head_pan",  "joint_head_pan",  [-1.5708, 1.5708]),
        ("act_head_tilt", "joint_head_tilt", [-0.262,  1.187]),
    ]:
      act = spec.add_actuator()
      act.name = aname; act.target = jname
      act.trntype = mujoco.mjtTrn.mjTRN_JOINT
      act.dyntype = mujoco.mjtDyn.mjDYN_NONE
      act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
      act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
      act.gainprm[0] = 6.0; act.biasprm[1] = -6.0; act.biasprm[2] = -0.35
      act.forcerange = [-1.91, 1.91]; act.ctrlrange = rng

    # Named Studio inspection cameras
    def add_cam(name, pos, tgt, fovy=45.0):
      p, t = np.asarray(pos, float), np.asarray(tgt, float)
      fwd = t - p; fwd /= np.linalg.norm(fwd)
      right = np.cross(fwd, [0, 0, 1.0]); right /= np.linalg.norm(right)
      up = np.cross(right, fwd)
      c = wb.add_camera(); c.name = name; c.pos = p.tolist()
      c.quat = _mat_to_quat(np.column_stack([right, up, -fwd])); c.fovy = fovy

    add_cam("neck_closeup",  [0.58, -0.32, 1.54], [0.24, 0.0, 1.40], fovy=36.0)
    add_cam("neck_rear_m4",  [-0.08, -0.26, 1.50], [0.26, 0.0, 1.41], fovy=38.0)
    add_cam("side_profile",  [0.32, -2.35, 0.80], [0.32, 0.0, 0.74], fovy=45.0)
    add_cam("rear_mount",    [-1.45, -1.15, 1.30], [-0.15, 0.0, 0.65], fovy=46.0)

    # Contact exclusions for adjacent gantry & 2-DOF neck joints
    for b1, b2 in [("base_link", "dragon_crane_frame"),
                   ("dragon_crane_frame", "head_pan_link"),
                   ("head_pan_link", "head_tilt_link")]:
      ex = spec.add_exclude()
      ex.bodyname1 = b1; ex.bodyname2 = b2

    return spec

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    spec = self._build_spec()
    self.handle.set_model(spec, watch=_WATCH_FILES)
    return True

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    self.handle.reload()

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    m = event.model
    self._model = m
    j_pan  = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "joint_head_pan")
    j_tilt = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "joint_head_tilt")
    j_flex = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "mast_flex_pitch")
    self._qadr_pan  = int(m.jnt_qposadr[j_pan])
    self._qadr_tilt = int(m.jnt_qposadr[j_tilt])
    self._qadr_flex = int(m.jnt_qposadr[j_flex]) if j_flex >= 0 else -1
    self._id_pan_act  = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_head_pan")
    self._id_tilt_act = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_head_tilt")
    self._head_body_ids = {
        mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b)
        for b in ("head_pan_link", "head_tilt_link")
    }
    self._fov_geom_ids = [
        mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
        for n in ("fov_ray_ctr", "fov_ray_tl", "fov_ray_tr", "fov_ray_bl", "fov_ray_br")
    ]
    self._settled_eq = False
    self._apply_fov_visibility()

  def _apply_fov_visibility(self) -> None:
    if self._model is None:
      return
    for gid in self._fov_geom_ids:
      if gid >= 0:
        alpha = (0.85 if gid == self._fov_geom_ids[0] else 0.65) if self.show_fov_cone else 0.0
        self._model.geom_rgba[gid, 3] = alpha

  @messages.handler
  def on_set_head_control(self, event: user_messages.SetHeadControlEvent) -> None:
    mode_changed = (self.assembly_mode != bool(event.assembly_mode))
    self.assembly_mode = bool(event.assembly_mode)
    self.pan_cmd_deg = float(np.clip(event.pan_deg, -90.0, 90.0))
    self.tilt_cmd_deg = float(np.clip(event.tilt_deg, -15.0, 68.0))
    self.auto_demo = bool(event.auto_demo)
    if event.arm_pose in _ARM_PRESETS:
      self.arm_pose = event.arm_pose
    if self.show_fov_cone != event.show_fov_cone:
      self.show_fov_cone = bool(event.show_fov_cone)
      self._apply_fov_visibility()
    if mode_changed:
      self.handle.reload()

  @messages.handler
  def on_pre_step(self, event: messages.PreStepEvent) -> None:
    d = event.data
    dt = self._model.opt.timestep if self._model is not None else 0.002

    if self._qadr_flex >= 0 and not self._settled_eq:
      self._flex_eq_mm = float(d.qpos[self._qadr_flex] * 820.0)
      if d.time > 0.4:
        self._settled_eq = True

    if self.auto_demo:
      self._demo_t = (self._demo_t + dt) % 9.6
      t = self._demo_t
      if t < 3.0:
        pan_t = 60.0 * math.sin(2.0 * math.pi * t / 3.0)
        tilt_t = 20.0
        arm_t = _ARM_PRESETS["unfold"]
        self._demo_phase = "1. Nav Wide Scan (20 deg, +-60 Pan)"
      elif t < 6.0:
        pan_t = 35.0 * math.sin(2.0 * math.pi * (t - 3.0) / 3.0)
        tilt_t = 48.0
        arm_t = _ARM_PRESETS["shelf_mid"]
        self._demo_phase = "2. 3-Tier Shelf Scan (48 deg, +-35 Pan)"
      else:
        pan_t = 24.0 * math.sin(2.0 * math.pi * (t - 6.0) / 3.6)
        tilt_t = 62.0
        arm_t = _ARM_PRESETS["floor_shoe"]
        self._demo_phase = "3. Floor Grasp Peek (62 deg, +-24 Pan)"
      self.pan_cmd_deg = pan_t
      self.tilt_cmd_deg = tilt_t
    else:
      arm_t = _ARM_PRESETS.get(self.arm_pose, _ARM_PRESETS["unfold"])
      self._demo_phase = "Floor Assembly (Static Reference)" if self.assembly_mode else "Manual Control"

    # Realistic STS3215 rate limiter (<= 150 deg/s prevents step ringing!)
    max_step_deg = 150.0 * dt
    self._pan_slew_deg += float(np.clip(self.pan_cmd_deg - self._pan_slew_deg, -max_step_deg, max_step_deg))
    self._tilt_slew_deg += float(np.clip(self.tilt_cmd_deg - self._tilt_slew_deg, -max_step_deg, max_step_deg))
    self._arm_slew_q += np.clip(arm_t - self._arm_slew_q, -1.2 * dt, 1.2 * dt)

    if not self.assembly_mode:
      d.ctrl[0:3] = 0.0
      d.ctrl[3:9] = self._arm_slew_q
      d.ctrl[9:16] = [0.107446, 0.108143, 0.107442, 0.109290, 1.20, 0.038356, 0.109869]
    if self._id_pan_act >= 0:
      d.ctrl[self._id_pan_act] = math.radians(self._pan_slew_deg)
    if self._id_tilt_act >= 0:
      d.ctrl[self._id_tilt_act] = math.radians(self._tilt_slew_deg)

  @messages.handler
  def on_post_step(self, event: messages.PostStepEvent) -> None:
    now = time.monotonic()
    if now - self._last_ui_ts < 0.05 or self._model is None:
      return
    self._last_ui_ts = now
    d = event.data
    m = self._model

    col_ok = True
    col_note = "CLEAR (0 contacts)"
    for ci in range(d.ncon):
      con = d.contact[ci]
      b1, b2 = int(m.geom_bodyid[con.geom1]), int(m.geom_bodyid[con.geom2])
      if (b1 in self._head_body_ids or b2 in self._head_body_ids) and con.dist < 0.002:
        col_ok = False
        col_note = f"HIT: {m.geom(con.geom1).name} <-> {m.geom(con.geom2).name}"
        break

    flex_mm = float(d.qpos[self._qadr_flex] * 820.0 - self._flex_eq_mm) if self._qadr_flex >= 0 else 0.0
    self.handle.send_to_viewer(
        user_messages.HeadGantrySnapshot(
            pan_cmd_deg=self.pan_cmd_deg,
            tilt_cmd_deg=self.tilt_cmd_deg,
            pan_act_deg=math.degrees(float(d.qpos[self._qadr_pan])),
            tilt_act_deg=math.degrees(float(d.qpos[self._qadr_tilt])),
            pan_torque_nm=float(d.actuator_force[self._id_pan_act]) if self._id_pan_act >= 0 else 0.0,
            tilt_torque_nm=float(d.actuator_force[self._id_tilt_act]) if self._id_tilt_act >= 0 else 0.0,
            mast_flex_mm=flex_mm,
            auto_demo=self.auto_demo,
            arm_pose=self.arm_pose,
            show_fov_cone=self.show_fov_cone,
            assembly_mode=self.assembly_mode,
            collision_ok=col_ok,
            collision_note=col_note,
            sim_time_s=float(d.time),
            demo_phase=self._demo_phase,
        )
    )

"""Simulation-side MuJoCo Studio plugin for DragonBot V0.2 3D Workspace Explorer.

Visualizes the calibrated YAM + Aero Hand operating envelope ("reach sphere cut by
ground collision and TidyBot2/D435 self-collision") directly in 3D MuJoCo Studio,
with live X-Z / X-Y slicing and an interactive 6-DOF collision-guarded IK target probe.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import time
from typing import Any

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
from simulation.dragonbot_digital_twin.collision_guard import (
    DragonbotCollisionGuard,
    YAM_JOINT_HIGH,
    YAM_JOINT_LOW,
)
from workspace_map import BASE_HALF_X, DRAGONBOT_XML, load_or_compute_workspace

_WATCH_FILES = [
    str(DRAGONBOT_XML),
    str(DRAGONBOT_XML.parent.parent / "assets" / "aero_hand" / "right_hand_wrist.xml"),
]

_R_PALM_DOWN = np.array(
    [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float64
)


def _rz(a: float) -> np.ndarray:
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _ry(a: float) -> np.ndarray:
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _rx(a: float) -> np.ndarray:
  c, s = math.cos(a), math.sin(a)
  return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _rot_err_vec(r_cur: np.ndarray, r_des: np.ndarray) -> np.ndarray:
  r_err = r_des @ r_cur.T
  q = np.zeros(4)
  mujoco.mju_mat2Quat(q, r_err.ravel())
  if q[0] < 0.0:
    q = -q
  sin_half = float(np.linalg.norm(q[1:]))
  if sin_half < 1e-9:
    return np.zeros(3)
  angle = 2.0 * math.atan2(sin_half, float(q[0]))
  return (angle / sin_half) * q[1:]


def _extract_shell_voxels(pts: list[list[float]], res: float) -> list[list[float]]:
  """Keeps only boundary voxels (those missing at least 1 of 6 face neighbors) for crisp 3D shells."""
  if not pts:
    return []
  keys = {(int(round(p[0] / res)), int(round(p[1] / res)), int(round(p[2] / res))): p for p in pts}
  shell = []
  nbrs = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))
  for k, p in keys.items():
    if any((k[0] + dx, k[1] + dy, k[2] + dz) not in keys for dx, dy, dz in nbrs):
      shell.append(p)
  return shell


class SimPlugin(plugin.SimPlugin):
  """Builds calibrated DragonBot + 3D workspace shell/slices and runs live IK probe."""

  slice_mode: str = "xz_slice"
  slice_z_m: float = 0.08
  slice_y_m: float = 0.0
  show_safe: bool = True
  show_self_cut: bool = True
  show_floor_cut: bool = True
  show_sphere_ref: bool = True
  show_floor_rings: bool = True

  target_xyz: list[float] = [0.62, 0.0, 0.15]
  pitch_deg: float = 45.0
  roll_deg: float = 0.0
  yaw_deg: float = 0.0
  floor_clearance_mm: float = 15.0

  probe_status: str = "SAFE"
  probe_detail: str = ""
  ik_pos_err_mm: float = 0.0
  ik_rot_err_deg: float = 0.0
  min_clearance_mm: float = 50.0
  arm_q: np.ndarray = np.array([0.0, 1.9, 1.1, 0.4, 0.0, 0.0], dtype=np.float64)

  _ws_data: dict[str, Any] | None = None
  _safe_shell: list[list[float]] = []
  _self_shell: list[list[float]] = []
  _guard: DragonbotCollisionGuard | None = None
  _model: mujoco.MjModel | None = None
  _ik_data: mujoco.MjData | None = None
  _grasp_site_id: int = -1
  _probe_mocap_id: int = -1
  _probe_geom_id: int = -1
  _last_ui_ts: float = 0.0
  _slice_bounds: tuple[float, float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

  def _ensure_ws(self) -> dict[str, Any]:
    if self._ws_data is None:
      self._ws_data = load_or_compute_workspace(force=False)
      res = float(self._ws_data["metrics"]["voxel_res_m"])
      self._safe_shell = _extract_shell_voxels(self._ws_data["safe_vox"], res)
      self._self_shell = _extract_shell_voxels(self._ws_data["self_vox"], res)
    return self._ws_data

  def _build_spec(self) -> mujoco.MjSpec:
    ws = self._ensure_ws()
    metrics = ws["metrics"]
    res = float(metrics["voxel_res_m"])
    half = res * 0.46
    sh = metrics["shoulder_pos"]
    r_max = float(metrics["max_kinematic_radius_m"])

    spec = mujoco.MjSpec()
    spec.modelname = "dragonbot_workspace_explorer"
    spec.compiler.degree = False
    spec.compiler.autolimits = True
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0

    spec.stat.center = [0.35, 0.0, 0.42]
    spec.stat.extent = 1.6
    spec.stat.meansize = 0.05

    # Lighting & studio floor
    spec.visual.headlight.ambient = [0.45, 0.45, 0.48]
    spec.visual.headlight.diffuse = [0.65, 0.65, 0.65]
    tex = spec.add_texture(
        name="floor_grid",
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        rgb1=[0.20, 0.22, 0.25],
        rgb2=[0.24, 0.26, 0.29],
        width=512,
        height=512,
    )
    mat_floor = spec.add_material(name="floor_mat", reflectance=0.05, shininess=0.1)
    mat_floor.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "floor_grid"
    mat_floor.texrepeat = [10.0, 10.0]

    fl = spec.worldbody.add_geom()
    fl.name = "garage_floor"
    fl.type = mujoco.mjtGeom.mjGEOM_PLANE
    fl.size = [3.0, 3.0, 0.05]
    fl.material = "floor_mat"
    fl.contype = 1
    fl.conaffinity = 1

    # Attach calibrated DragonBot V0.2
    robot_spec = mujoco.MjSpec.from_file(str(DRAGONBOT_XML))
    spec.attach(robot_spec, prefix="", suffix="", frame=spec.worldbody.add_frame(pos=[0.0, 0.0, 0.0]))

    # Add shoulder origin marker + subtle reference kinematic sphere (cut visually by floor)
    if self.show_sphere_ref:
      s_orig = spec.worldbody.add_geom()
      s_orig.name = "shoulder_origin"
      s_orig.type = mujoco.mjtGeom.mjGEOM_SPHERE
      s_orig.pos = sh
      s_orig.size = [0.022, 0.0, 0.0]
      s_orig.rgba = [1.0, 0.85, 0.15, 0.95]
      s_orig.contype = 0
      s_orig.conaffinity = 0

      # Thin wireframe-like translucent kinematic outer sphere
      sph = spec.worldbody.add_geom()
      sph.name = "kinematic_reach_sphere"
      sph.type = mujoco.mjtGeom.mjGEOM_SPHERE
      sph.pos = sh
      sph.size = [r_max, 0.0, 0.0]
      sph.rgba = [0.55, 0.70, 0.95, 0.06]
      sph.contype = 0
      sph.conaffinity = 0

    # Floor pickup arcs painted at z = 0.003 m in front of bumper
    if self.show_floor_rings:
      # Floor shoe pickup zone (x in [0.47, 0.74], |y| <= 0.35)
      for idx, (x_val, rgba) in enumerate([
          (BASE_HALF_X, [0.95, 0.30, 0.25, 0.65]),  # Front bumper line x=0.275
          (0.47,        [0.15, 0.90, 0.45, 0.80]),  # Floor shoe min reach x=0.47
          (0.74,        [0.15, 0.90, 0.45, 0.80]),  # Floor shoe max reach x=0.74
          (0.84,        [0.20, 0.75, 0.95, 0.65]),  # Bottle max reach x=0.84
      ]):
        bar = spec.worldbody.add_geom()
        bar.name = f"floor_line_{idx}"
        bar.type = mujoco.mjtGeom.mjGEOM_BOX
        bar.pos = [x_val, 0.0, 0.002]
        bar.size = [0.005, 0.42, 0.0015]
        bar.rgba = rgba
        bar.contype = 0
        bar.conaffinity = 0

      # Sweet-spot floor pickup mat patch (x in [0.47, 0.74], y in [-0.30, +0.30])
      patch = spec.worldbody.add_geom()
      patch.name = "floor_shoe_sweetspot"
      patch.type = mujoco.mjtGeom.mjGEOM_BOX
      patch.pos = [0.605, 0.0, 0.0015]
      patch.size = [0.135, 0.30, 0.001]
      patch.rgba = [0.15, 0.88, 0.45, 0.22]
      patch.contype = 0
      patch.conaffinity = 0

    # Filter workspace voxels according to active slice_mode
    def _filter(pts: list[list[float]], is_shell: bool = False) -> list[list[float]]:
      if self.slice_mode == "xz_slice":
        return [p for p in pts if abs(p[1] - self.slice_y_m) <= res * 0.75]
      if self.slice_mode == "xy_slice":
        return [p for p in pts if abs(p[2] - self.slice_z_m) <= res * 0.75]
      # 3d_shell: cutaway half (y <= +0.04) or sparse full shell so user sees INSIDE the sphere!
      pts_use = pts
      if is_shell and len(pts_use) > 700:
        # Keep right-side cutaway (y <= 0.05) + forward full arc so the inner base cutout is visible!
        pts_use = [p for p in pts_use if p[1] <= 0.06 or (p[0] > 0.35 and p[2] < 0.22)]
      if len(pts_use) > 900:
        stride = max(1, len(pts_use) // 900)
        pts_use = pts_use[::stride]
      return pts_use

    safe_pts = _filter(self._safe_shell if self.slice_mode == "3d_shell" else ws["safe_vox"], is_shell=True)
    self_pts = _filter(self._self_shell if self.slice_mode == "3d_shell" else ws["self_vox"], is_shell=True)
    floor_pts = _filter(ws["floor_vox"], is_shell=False)

    # Record active slice safe bounds for UI HUD
    if safe_pts:
      arr = np.asarray(safe_pts, dtype=np.float64)
      self._slice_bounds = (
          float(np.min(arr[:, 0])), float(np.max(arr[:, 0])),
          float(np.min(arr[:, 1])), float(np.max(arr[:, 1])),
          float(np.min(arr[:, 2])), float(np.max(arr[:, 2])),
      )
    else:
      self._slice_bounds = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def _add_voxels(pts: list[list[float]], prefix: str, rgba: list[float], scale: float = 1.0) -> None:
      sz = [half * scale, half * scale, half * scale]
      for i, p in enumerate(pts):
        g = spec.worldbody.add_geom()
        g.name = f"{prefix}_{i}"
        g.type = mujoco.mjtGeom.mjGEOM_BOX
        g.pos = p
        g.size = sz
        g.rgba = rgba
        g.contype = 0
        g.conaffinity = 0

    if self.show_safe:
      alpha_s = 0.28 if self.slice_mode == "3d_shell" else 0.55
      _add_voxels(safe_pts, "ws_safe", [0.12, 0.85, 0.55, alpha_s], scale=0.88)
    if self.show_self_cut:
      alpha_c = 0.38 if self.slice_mode == "3d_shell" else 0.65
      _add_voxels(self_pts, "ws_self", [0.95, 0.22, 0.22, alpha_c], scale=0.82)
    if self.show_floor_cut:
      _add_voxels(floor_pts, "ws_floor", [0.98, 0.68, 0.10, 0.72], scale=0.86)

    # Interactive 3D Target Probe mocap sphere + water-bottle ghost preview
    probe = spec.worldbody.add_body(name="probe_target", pos=self.target_xyz)
    probe.mocap = True
    pg = probe.add_geom()
    pg.name = "probe_target_geom"
    pg.type = mujoco.mjtGeom.mjGEOM_SPHERE
    pg.size = [0.026, 0.0, 0.0]
    pg.rgba = [0.15, 0.95, 0.45, 0.90]
    pg.contype = 0
    pg.conaffinity = 0

    return spec

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    spec = self._build_spec()
    self.handle.set_model(spec, watch=_WATCH_FILES)
    return True

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    self._model = event.model
    self._ik_data = mujoco.MjData(event.model)
    self._grasp_site_id = mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site")
    pb = mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_BODY, "probe_target")
    self._probe_mocap_id = int(event.model.body_mocapid[pb]) if pb >= 0 else -1
    self._probe_geom_id = mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_GEOM, "probe_target_geom")

    if self._guard is None:
      self._guard = DragonbotCollisionGuard(
          xml_path=DRAGONBOT_XML,
          self_margin_m=0.015,
          floor_clearance_m=self.floor_clearance_mm / 1000.0,
      )
    self._solve_probe(event.data)

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      self.handle.reload()

  @messages.handler
  def on_view_config(self, event: user_messages.SetViewConfigEvent) -> None:
    self.slice_mode = event.slice_mode
    self.slice_z_m = float(np.clip(event.slice_z_m, 0.04, 1.15))
    self.slice_y_m = float(np.clip(event.slice_y_m, -0.50, 0.50))
    self.show_safe = bool(event.show_safe)
    self.show_self_cut = bool(event.show_self_cut)
    self.show_floor_cut = bool(event.show_floor_cut)
    self.show_sphere_ref = bool(event.show_sphere_ref)
    self.show_floor_rings = bool(event.show_floor_rings)
    self.handle.set_model(self._build_spec(), watch=_WATCH_FILES)

  @messages.handler
  def on_probe_target(self, event: user_messages.SetProbeTargetEvent) -> None:
    self.target_xyz = [float(x) for x in event.target_xyz]
    self.pitch_deg = float(event.pitch_deg)
    self.roll_deg = float(event.roll_deg)
    self.yaw_deg = float(event.yaw_deg)
    self.floor_clearance_mm = float(np.clip(event.floor_clearance_mm, 5.0, 60.0))
    if self._guard is not None:
      self._guard.set_margins(floor_clearance_m=self.floor_clearance_mm / 1000.0)
    self._solve_probe(None)

  def _solve_probe(self, data: mujoco.MjData | None) -> None:
    if self._model is None or self._ik_data is None or self._guard is None or self._grasp_site_id < 0:
      return
    tgt = np.asarray(self.target_xyz, dtype=np.float64)
    r_des = (
        _rz(math.radians(self.yaw_deg))
        @ _ry(math.radians(self.pitch_deg))
        @ _rx(math.radians(self.roll_deg))
        @ _R_PALM_DOWN
    )
    d = self._ik_data
    jacp = np.zeros((3, self._model.nv))
    jacr = np.zeros((3, self._model.nv))
    j_low = self._guard.j_low
    j_high = self._guard.j_high

    seeds = [
        self.arm_q.copy(),
        np.array([0.0, 1.8, 1.1, 0.4, 0.0, 0.0]),
        np.array([0.0, 2.5, 1.3, 0.6, 0.0, 0.0]),
        np.array([0.0, 2.9, 1.8, 0.3, 0.0, 0.0]),
        np.array([math.atan2(tgt[1], max(tgt[0], 0.1)), 1.6, 1.1, 0.3, 0.0, 0.0]),
    ]

    best_q = self.arm_q.copy()
    best_pe, best_re = np.inf, np.inf
    best_safe = False
    best_chk = None

    for seed in seeds:
      q = np.clip(seed.copy(), j_low, j_high)
      for _ in range(120):
        d.qpos[:] = 0.0
        d.qpos[3:9] = q
        mujoco.mj_forward(self._model, d)
        ep = tgt - d.site_xpos[self._grasp_site_id]
        er = _rot_err_vec(d.site_xmat[self._grasp_site_id].reshape(3, 3), r_des)
        pe = float(np.linalg.norm(ep))
        re = float(np.linalg.norm(er))
        if pe < 1.5e-3 and re < 2.0e-2:
          break
        mujoco.mj_jacSite(self._model, d, jacp, jacr, self._grasp_site_id)
        J = np.vstack([jacp[:, 3:9], 0.5 * jacr[:, 3:9]])
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), np.concatenate([ep, 0.5 * er]))
        nrm = float(np.linalg.norm(dq))
        if nrm > 0.22:
          dq *= 0.22 / nrm
        q = np.clip(q + dq, j_low, j_high)

      chk = self._guard.check_pose(q)
      if chk.safe and (not best_safe or pe < best_pe):
        best_safe = True
        best_q, best_pe, best_re, best_chk = q.copy(), pe, re, chk
      elif not best_safe and pe < best_pe:
        best_q, best_pe, best_re, best_chk = q.copy(), pe, re, chk

    self.arm_q = best_q
    self.ik_pos_err_mm = best_pe * 1000.0
    self.ik_rot_err_deg = math.degrees(best_re)
    self.min_clearance_mm = (best_chk.min_clearance_m * 1000.0) if best_chk else -1.0

    if best_pe > 0.025:
      self.probe_status = "OUT_OF_REACH"
      self.probe_detail = f"Outside kinematic sphere ({self.ik_pos_err_mm:.0f} mm short)"
      rgba = [0.55, 0.55, 0.60, 0.85]
    elif best_chk and not best_chk.safe:
      if "Floor" in best_chk.violation:
        self.probe_status = "FLOOR_CUT"
        rgba = [0.98, 0.68, 0.10, 0.95]
      else:
        self.probe_status = "SELF_COLLIDE"
        rgba = [0.95, 0.20, 0.20, 0.95]
      self.probe_detail = best_chk.violation
    else:
      self.probe_status = "SAFE"
      self.probe_detail = f"CLEAR ({self.min_clearance_mm:.1f} mm margin)"
      rgba = [0.15, 0.95, 0.45, 0.92]

    if self._probe_geom_id >= 0:
      self._model.geom_rgba[self._probe_geom_id] = rgba

  @messages.handler
  def on_pre_step(self, event: messages.PreStepEvent) -> None:
    # Keep robot cleanly pinned at solved IK pose (kinematic explorer)
    event.data.qpos[0:3] = 0.0
    event.data.qpos[3:9] = self.arm_q
    event.data.qvel[:] = 0.0
    event.data.ctrl[0:3] = 0.0
    event.data.ctrl[3:9] = self.arm_q
    # Hold Aero Hand in open pregrasp pose so fingertips match real reach
    event.data.ctrl[9:16] = [0.107446, 0.108143, 0.107442, 0.109290, 1.20, 0.038356, 0.109869]
    if self._probe_mocap_id >= 0:
      event.data.mocap_pos[self._probe_mocap_id] = self.target_xyz

  @messages.handler
  def on_post_step(self, event: messages.PostStepEvent) -> None:
    now = time.monotonic()
    if now - self._last_ui_ts < 0.06:
      return
    self._last_ui_ts = now
    ws = self._ensure_ws()
    m = ws["metrics"]
    b = self._slice_bounds
    self.handle.send_to_viewer(
        user_messages.WorkspaceSnapshot(
            slice_mode=self.slice_mode,
            slice_z_m=self.slice_z_m,
            slice_y_m=self.slice_y_m,
            show_safe=self.show_safe,
            show_self_cut=self.show_self_cut,
            show_floor_cut=self.show_floor_cut,
            show_sphere_ref=self.show_sphere_ref,
            show_floor_rings=self.show_floor_rings,
            target_xyz=list(self.target_xyz),
            pitch_deg=self.pitch_deg,
            roll_deg=self.roll_deg,
            yaw_deg=self.yaw_deg,
            floor_clearance_mm=self.floor_clearance_mm,
            probe_status=self.probe_status,
            probe_detail=self.probe_detail,
            ik_pos_err_mm=self.ik_pos_err_mm,
            ik_rot_err_deg=self.ik_rot_err_deg,
            min_clearance_mm=self.min_clearance_mm,
            arm_q=[round(float(x), 3) for x in self.arm_q],
            bumper_dist_cm=(self.target_xyz[0] - BASE_HALF_X) * 100.0,
            shoulder_pos=list(m["shoulder_pos"]),
            max_radius_m=float(m["max_kinematic_radius_m"]),
            safe_vox_count=int(m["counts"]["safe"]),
            self_vox_count=int(m["counts"]["self_collide"]),
            floor_vox_count=int(m["counts"]["floor_cut"]),
            slice_x_min=b[0], slice_x_max=b[1],
            slice_y_min=b[2], slice_y_max=b[3],
            slice_z_min=b[4], slice_z_max=b[5],
        )
    )

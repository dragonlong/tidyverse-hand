"""Simulation-side MuJoCo Studio plugin for the latest calibrated DragonBot V0.3 in Animation Mode.

Loads the exact calibrated `simulation/dragonbot/dragonbot_v03.xml` (which attaches calibrated
`right_hand_wrist.xml`, calibrated `T_base_yam`, `aero_hand_mount=(0.009, 0.006, 0.052)`,
`head_cam` 0.264 px, `wrist_cam` 2.86 px, and `config/aero_hand_calib.json` unilateral tendons)
plus floor sweet-spot markers and translucent camera FOV frustums.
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
from manipulation.api import (
    AERO_HAND_CALIB_JSON,
    DRAGONBOT_V03_XML,
    HAND_OPEN_SLIDERS,
    clamp_hand_sliders,
    find_hand_actuator_ids,
)
from simulation.dragonbot_grasp_bench.hand_physics import (
    HARDWARE_REGIMES,
    configure_hand_contacts,
    sliders_to_mj_hand_ctrl,
)

RIGHT_HAND_XML = _REPO_ROOT / "simulation" / "assets" / "aero_hand" / "right_hand_wrist.xml"

_WATCH_FILES = [
    str(DRAGONBOT_V03_XML),
    str(RIGHT_HAND_XML),
    str(AERO_HAND_CALIB_JSON),
]

# Safe calibrated YAM presets (all CollisionGuard PASS on V0.3)
_ARM_PRESETS: dict[str, np.ndarray] = {
    "home":          np.array([0.00, 0.00, 0.00,  0.00, 0.00,  0.00], dtype=np.float64),
    "unfold":        np.array([0.00, 0.80, 0.85,  0.00, 0.00,  0.00], dtype=np.float64),
    "shoe_obs":      np.array([0.15, 1.95, 1.65, -0.85, 0.00,  0.00], dtype=np.float64),
    "floor_grasp":   np.array([0.05, 2.72, 1.68, -0.45, 0.00,  0.00], dtype=np.float64),
    "thumb_profile": np.array([0.02, 2.55, 1.55, -0.35, 0.00, +0.75], dtype=np.float64),
}

# Smooth choreography keyframes: (duration_s, label, yam_q, hand_sliders)
_ANIM_TIMELINE: list[tuple[float, str, np.ndarray, np.ndarray]] = [
    (2.2, "Home -> Unfold",         _ARM_PRESETS["unfold"],        np.array([0.105, 0.00, 0.00, 0.00, 0.00, 0.00])),
    (2.2, "Unfold -> Shoe Scan",    _ARM_PRESETS["shoe_obs"],      np.array([0.72,  0.00, 0.00, 0.00, 0.00, 0.00])),
    (2.4, "Approach Sweet Spot",    _ARM_PRESETS["floor_grasp"],   np.array([0.72,  0.00, 0.00, 0.00, 0.00, 0.00])),
    (2.0, "Calibrated 50% Curl",    _ARM_PRESETS["floor_grasp"],   np.array([0.72,  0.45, 0.50, 0.50, 0.50, 0.48])),
    (2.2, "Calibrated 85% Wrap",    _ARM_PRESETS["floor_grasp"],   np.array([0.72,  0.80, 0.85, 0.85, 0.85, 0.82])),
    (1.8, "Lift & Hold Wrap",       _ARM_PRESETS["shoe_obs"],      np.array([0.72,  0.80, 0.85, 0.85, 0.85, 0.82])),
    (1.8, "Release Open",           _ARM_PRESETS["unfold"],        np.array([0.72,  0.00, 0.00, 0.00, 0.00, 0.00])),
    (2.0, "Thumb Profile (0%)",     _ARM_PRESETS["thumb_profile"], np.array([0.72,  0.00, 0.00, 0.00, 0.00, 0.00])),
    (1.8, "Thumb Profile (85%)",    _ARM_PRESETS["thumb_profile"], np.array([0.72,  0.85, 0.00, 0.00, 0.00, 0.00])),
    (1.6, "Single-Finger Wave",     _ARM_PRESETS["thumb_profile"], np.array([0.105, 0.00, 0.85, 0.65, 0.45, 0.25])),
    (2.0, "Return Unfold",          _ARM_PRESETS["unfold"],        np.array([0.105, 0.00, 0.00, 0.00, 0.00, 0.00])),
]


def _smoothstep(u: float) -> float:
  u = max(0.0, min(1.0, u))
  return u * u * (3.0 - 2.0 * u)


def _add_frustum_geoms(
    body: mujoco.MjsBody,
    cam: mujoco.MjsCamera,
    depth_m: float,
    rgba: list[float],
) -> None:
  pos = np.asarray(cam.pos, dtype=np.float64)
  quat = np.asarray(cam.quat, dtype=np.float64)
  if np.linalg.norm(quat) < 1e-6:
    quat = np.array([1.0, 0.0, 0.0, 0.0])
  rot = np.zeros(9, dtype=np.float64)
  mujoco.mju_quat2Mat(rot, quat)
  R = rot.reshape(3, 3)

  fovy = float(cam.fovy) if cam.fovy > 0 else 58.0
  tan_v = math.tan(math.radians(fovy) * 0.5) * 1.05
  tan_h = tan_v * (640.0 / 480.0)
  n = 0.045
  near = [
      np.array([-n * tan_h,  n * tan_v, -n]),
      np.array([ n * tan_h,  n * tan_v, -n]),
      np.array([ n * tan_h, -n * tan_v, -n]),
      np.array([-n * tan_h, -n * tan_v, -n]),
  ]
  far = [
      np.array([-depth_m * tan_h,  depth_m * tan_v, -depth_m]),
      np.array([ depth_m * tan_h,  depth_m * tan_v, -depth_m]),
      np.array([ depth_m * tan_h, -depth_m * tan_v, -depth_m]),
      np.array([-depth_m * tan_h, -depth_m * tan_v, -depth_m]),
  ]
  p_near = [pos + R @ c for c in near]
  p_far = [pos + R @ c for c in far]
  edges = [(f"{cam.name}_r{i}", p_near[i], p_far[i]) for i in range(4)] + [
      (f"{cam.name}_f{i}", p_far[i], p_far[(i + 1) % 4]) for i in range(4)
  ]
  for gname, a, b in edges:
    g = body.add_geom()
    g.name = gname
    g.type = mujoco.mjtGeom.mjGEOM_CAPSULE
    g.fromto = [a[0], a[1], a[2], b[0], b[1], b[2]]
    g.size = [0.0022, 0.0, 0.0]
    g.rgba = rgba
    g.contype = 0
    g.conaffinity = 0
    g.group = 2


def build_v03_spec(show_frustums: bool = True) -> mujoco.MjSpec:
  spec = mujoco.MjSpec()
  spec.modelname = "dragonbot_v03_calibrated"
  spec.compiler.degree = False
  spec.compiler.autolimits = True
  spec.option.timestep = 0.002
  spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
  spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
  spec.option.impratio = 10.0

  spec.visual.headlight.diffuse = [0.65, 0.65, 0.65]
  spec.visual.headlight.ambient = [0.25, 0.25, 0.25]
  spec.visual.global_.azimuth = 135.0
  spec.visual.global_.elevation = -22.0
  spec.stat.center = [0.28, 0.0, 0.58]
  spec.stat.extent = 1.55

  # Studio sky & checkered floor
  tex_sky = spec.add_texture()
  tex_sky.type = mujoco.mjtTexture.mjTEXTURE_SKYBOX
  tex_sky.builtin = mujoco.mjtBuiltin.mjBUILTIN_GRADIENT
  tex_sky.rgb1 = [0.22, 0.30, 0.40]
  tex_sky.rgb2 = [0.06, 0.08, 0.12]
  tex_sky.width = 256
  tex_sky.height = 1536

  tex_fl = spec.add_texture()
  tex_fl.name = "floor_tex"
  tex_fl.type = mujoco.mjtTexture.mjTEXTURE_2D
  tex_fl.builtin = mujoco.mjtBuiltin.mjBUILTIN_CHECKER
  tex_fl.mark = mujoco.mjtMark.mjMARK_EDGE
  tex_fl.rgb1 = [0.28, 0.30, 0.34]
  tex_fl.rgb2 = [0.23, 0.25, 0.29]
  tex_fl.markrgb = [0.42, 0.46, 0.52]
  tex_fl.width = 256
  tex_fl.height = 256

  mat_fl = spec.add_material()
  mat_fl.name = "floor_mat"
  mat_fl.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "floor_tex"
  mat_fl.texuniform = True
  mat_fl.texrepeat = [4.0, 4.0]
  mat_fl.reflectance = 0.08

  wb = spec.worldbody
  l1 = wb.add_light()
  l1.pos = [0.4, 0.3, 2.6]
  l1.dir = [-0.1, -0.1, -1.0]
  l1.type = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
  l1.diffuse = [0.75, 0.75, 0.75]

  l2 = wb.add_light()
  l2.pos = [1.5, -1.2, 2.0]
  l2.dir = [-0.5, 0.4, -0.8]
  l2.type = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
  l2.diffuse = [0.35, 0.35, 0.35]

  fl = wb.add_geom()
  fl.name = "floor"
  fl.type = mujoco.mjtGeom.mjGEOM_PLANE
  fl.size = [0.0, 0.0, 0.05]
  fl.material = "floor_mat"

  # Floor manipulation sweet-spot zone overlay: x in [0.54, 0.70] m, y in [-0.14, +0.14] m
  ss_mat = spec.add_material()
  ss_mat.name = "sweet_spot_mat"
  ss_mat.rgba = [0.15, 0.85, 0.45, 0.22]
  ss = wb.add_geom()
  ss.name = "floor_sweet_spot"
  ss.type = mujoco.mjtGeom.mjGEOM_BOX
  ss.pos = [0.62, 0.0, 0.0012]
  ss.size = [0.08, 0.14, 0.001]
  ss.material = "sweet_spot_mat"
  ss.contype = 0
  ss.conaffinity = 0
  ss.group = 2

  # Sweet-spot perimeter outline
  corners = [(0.54, -0.14), (0.70, -0.14), (0.70, 0.14), (0.54, 0.14)]
  for i in range(4):
    a, b = corners[i], corners[(i + 1) % 4]
    eg = wb.add_geom()
    eg.name = f"sweet_spot_edge_{i}"
    eg.type = mujoco.mjtGeom.mjGEOM_CAPSULE
    eg.fromto = [a[0], a[1], 0.0025, b[0], b[1], 0.0025]
    eg.size = [0.003, 0.0, 0.0]
    eg.rgba = [0.15, 0.95, 0.50, 0.85]
    eg.contype = 0
    eg.conaffinity = 0
    eg.group = 2

  # Visual shoe-sized target silhouette on sweet spot (non-colliding so animation stays clean)
  shoe_vis = wb.add_geom()
  shoe_vis.name = "target_shoe_placeholder"
  shoe_vis.type = mujoco.mjtGeom.mjGEOM_BOX
  shoe_vis.pos = [0.62, 0.02, 0.042]
  shoe_vis.size = [0.13, 0.048, 0.040]
  shoe_vis.rgba = [0.22, 0.52, 0.82, 0.40]
  shoe_vis.contype = 0
  shoe_vis.conaffinity = 0
  shoe_vis.group = 2

  # Attach exact calibrated DragonBot V0.3!
  robot_spec = mujoco.MjSpec.from_file(str(DRAGONBOT_V03_XML))
  if show_frustums:
    frustum_cfg = {
        "head_cam":  (1.25, [0.20, 0.85, 1.00, 0.45]),
        "wrist_cam": (0.42, [1.00, 0.72, 0.15, 0.50]),
        "base_cam":  (0.75, [0.45, 0.95, 0.45, 0.35]),
    }
    for body in robot_spec.bodies:
      for cam in body.cameras:
        if cam.name in frustum_cfg:
          d_m, col = frustum_cfg[cam.name]
          _add_frustum_geoms(body, cam, d_m, col)

  base_frame = wb.add_frame()
  base_frame.attach_body(robot_spec.body("base_link"), "", "")
  return spec


class SimPlugin(plugin.SimPlugin):
  """Drives calibrated DragonBot V0.3 in smooth animation or manual slider mode."""

  animate: bool = True
  anim_speed: float = 1.0
  arm_preset: str = "unfold"
  show_frustums: bool = True
  hand_sliders: np.ndarray = HAND_OPEN_SLIDERS.copy()
  _anim_t: float = 0.0
  _phase_label: str = "Home -> Unfold"
  _hand_act_ids: np.ndarray = np.arange(11, 18, dtype=np.int32)
  _last_snap_t: float = 0.0

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    spec = build_v03_spec(show_frustums=self.show_frustums)
    self.handle.set_model(spec, watch=_WATCH_FILES)
    return True

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    model = self.handle.model
    data = self.handle.data
    configure_hand_contacts(model, HARDWARE_REGIMES["bare_2300"])
    self._hand_act_ids = find_hand_actuator_ids(model)
    # Start cleanly unfolded with calibrated open hand
    data.qpos[3:9] = _ARM_PRESETS["home"]
    data.ctrl[3:9] = _ARM_PRESETS["home"]
    data.ctrl[9:11] = [0.0, 0.0]
    data.ctrl[self._hand_act_ids] = sliders_to_mj_hand_ctrl(HAND_OPEN_SLIDERS)
    data.qpos[21] = math.radians(10.5)
    mujoco.mj_forward(model, data)

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    self.handle.reload()

  @messages.handler
  def on_control(self, event: user_messages.V03ControlEvent) -> None:
    if event.animate is not None:
      self.animate = bool(event.animate)
    if event.anim_speed is not None:
      self.anim_speed = float(np.clip(event.anim_speed, 0.25, 3.0))
    if event.reset_anim:
      self._anim_t = 0.0
    if event.arm_preset is not None and event.arm_preset in _ARM_PRESETS:
      self.arm_preset = event.arm_preset
      self.animate = False
    if event.hand_sliders is not None:
      self.hand_sliders = clamp_hand_sliders(list(event.hand_sliders))
      self.animate = False
    if event.show_frustums is not None and bool(event.show_frustums) != self.show_frustums:
      self.show_frustums = bool(event.show_frustums)
      self.handle.reload()

  def _eval_animation(self, t_sec: float) -> tuple[str, np.ndarray, np.ndarray]:
    total = sum(k[0] for k in _ANIM_TIMELINE)
    t_mod = t_sec % total
    prev_q = _ARM_PRESETS["home"]
    prev_s = HAND_OPEN_SLIDERS.copy()
    acc = 0.0
    for dur, lbl, q_end, s_end in _ANIM_TIMELINE:
      if t_mod <= acc + dur:
        alpha = _smoothstep((t_mod - acc) / max(dur, 1e-6))
        q = (1.0 - alpha) * prev_q + alpha * q_end
        s = (1.0 - alpha) * prev_s + alpha * s_end
        return lbl, q, s
      acc += dur
      prev_q, prev_s = q_end, s_end
    return _ANIM_TIMELINE[-1][1], _ANIM_PRESETS["unfold"], HAND_OPEN_SLIDERS.copy()

  @messages.handler
  def on_pre_step(self, event: messages.PreStepEvent) -> None:
    model = self.handle.model
    data = self.handle.data
    # Hold base stationary & physical fixed head at calibrated [0, 0]
    data.qpos[0:3] = 0.0
    data.qvel[0:3] = 0.0
    data.ctrl[0:3] = 0.0
    data.ctrl[9:11] = [0.0, 0.0]

    if self.animate:
      self._anim_t += float(model.opt.timestep) * self.anim_speed
      lbl, q_cmd, sl_cmd = self._eval_animation(self._anim_t)
      self._phase_label = lbl
      self.hand_sliders = clamp_hand_sliders(sl_cmd)
      data.ctrl[3:9] = q_cmd
      data.ctrl[self._hand_act_ids] = sliders_to_mj_hand_ctrl(self.hand_sliders)
    else:
      self._phase_label = f"Manual ({self.arm_preset})"
      q_tgt = _ARM_PRESETS.get(self.arm_preset, _ARM_PRESETS["unfold"])
      data.ctrl[3:9] = q_tgt
      data.ctrl[self._hand_act_ids] = sliders_to_mj_hand_ctrl(self.hand_sliders)

    now = time.monotonic()
    if now - self._last_snap_t >= 0.06:
      self._last_snap_t = now
      idx_mcp = math.degrees(float(data.qpos[9]))
      idx_pip = math.degrees(float(data.qpos[10]))
      th_abd = math.degrees(float(data.qpos[21]))
      th_flx = math.degrees(float(data.qpos[23]))
      yam_deg = tuple(round(math.degrees(float(x)), 1) for x in data.qpos[3:9])
      self.handle.send_to_viewer(
          user_messages.V03Snapshot(
              animate=self.animate,
              anim_speed=self.anim_speed,
              phase_label=self._phase_label,
              arm_preset=self.arm_preset,
              show_frustums=self.show_frustums,
              hand_sliders=tuple(float(x) for x in self.hand_sliders),
              index_mcp_pip_deg=(round(idx_mcp, 1), round(idx_pip, 1)),
              thumb_abd_flx_deg=(round(th_abd, 1), round(th_flx, 1)),
              yam_q_deg=yam_deg,
          )
      )

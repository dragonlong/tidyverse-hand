"""Simulation-side MuJoCo Studio plugin for the true 2-car Garage Digital Twin (v4)."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin

_DIR = Path(__file__).resolve().parent
if str(_DIR) not in sys.path:
  sys.path.insert(0, str(_DIR))

from garage_layout import (
    ARENA_CENTER_XY,
    NUM_STAGES,
    STAGES,
    Pose6D,
    arena_bounds_for_layout,
    compute_robot_target,
    compute_spatial_metrics,
    compute_stage_layout,
    euler_deg_to_quat,
    interpolate_pose,
    smoothstep,
)
import messages as user_messages
from scene_builder import DRAGONBOT_XML, build_garage_spec

_WATCH_FILES = [
    str(DRAGONBOT_XML),
    str(DRAGONBOT_XML.parent.parent / "assets" / "aero_hand" / "right_hand_wrist.xml"),
]

_ARM_STOWED = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
_ARM_READY = (0.0, 0.80, 1.20, -0.40, 0.0, 0.0)
_HAND_OPEN = (0.107446, 0.108143, 0.107442, 0.109290, 0.0, 0.038356, 0.109869)

_TRANSITION_DUR_S = 1.6
_TOUR_HOLD_DUR_S = 1.8


class SimPlugin(plugin.SimPlugin):
  """Animates 6-stage rearrangement from current state & controls real DragonBot."""

  south_layout: int = 0
  server_tier: int = 2
  show_bmw: bool = True
  show_zones: bool = True
  show_vive_fov: bool = True
  show_towel: bool = True
  smooth_transition: bool = True

  current_stage: int = 0
  target_stage: int = 0
  transition_t: float = 1.0
  tour_running: bool = False
  tour_hold_timer: float = 0.0

  calib_running: bool = False
  calib_t: float = 0.0
  calib_phase: str = "UNDER WOOD DESK"
  manual_vx: float = 0.0
  manual_vy: float = 0.0
  manual_wz: float = 0.0
  base_cmd_x: float = 1.62
  base_cmd_y: float = -1.52
  base_cmd_th: float = math.pi * 0.5

  mocap_ids: dict[str, int] | None = None
  from_layout: dict[str, Pose6D] | None = None
  to_layout: dict[str, Pose6D] | None = None
  from_robot: tuple[float, float, float] = (1.62, -1.52, math.pi * 0.5)
  to_robot: tuple[float, float, float] = (1.62, -1.52, math.pi * 0.5)
  qpos_base_ids: tuple[int, int, int] = (0, 1, 2)
  act_base_ids: tuple[int, int, int] = (0, 1, 2)
  act_arm_ids: tuple[int, ...] = ()
  qpos_arm_ids: tuple[int, ...] = ()
  needs_robot_snap: bool = True
  last_sim_time: float = 0.0

  def _layout_for(self, stage: int) -> dict[str, Pose6D]:
    return compute_stage_layout(
        stage=stage,
        south_layout=self.south_layout,
        server_tier=self.server_tier,
        show_towel=self.show_towel,
    )

  def _apply_mocap(self, data: mujoco.MjData, alpha: float) -> None:
    if not self.mocap_ids or not self.from_layout or not self.to_layout:
      return
    for name, mid in self.mocap_ids.items():
      p0, p1 = self.from_layout[name], self.to_layout[name]
      if p0.z < -1.0 or p1.z < -1.0:
        p = p1 if alpha >= 0.5 else p0
        data.mocap_pos[mid] = [p.x, p.y, p.z]
        data.mocap_quat[mid] = euler_deg_to_quat(p.roll, p.pitch, p.yaw)
      else:
        pos, quat = interpolate_pose(p0, p1, alpha)
        data.mocap_pos[mid] = pos
        data.mocap_quat[mid] = quat

  def _set_robot_pose_direct(self, model: mujoco.MjModel, data: mujoco.MjData, x: float, y: float, th: float, arm_q: tuple[float, ...]) -> None:
    qx, qy, qth = self.qpos_base_ids
    data.qpos[qx], data.qpos[qy], data.qpos[qth] = x, y, th
    data.qvel[:] = 0.0
    ax, ay, ath = self.act_base_ids
    data.ctrl[ax], data.ctrl[ay], data.ctrl[ath] = x, y, th
    for idx, qval in enumerate(arm_q):
      if idx < len(self.qpos_arm_ids):
        data.qpos[self.qpos_arm_ids[idx]] = qval
      if idx < len(self.act_arm_ids):
        data.ctrl[self.act_arm_ids[idx]] = qval
    if model.nu >= 16:
      data.ctrl[9:16] = _HAND_OPEN
    self.base_cmd_x, self.base_cmd_y, self.base_cmd_th = x, y, th
    mujoco.mj_forward(model, data)

  def _begin_stage_transition(self, new_stage: int, snap: bool = False) -> None:
    new_stage = max(0, min(NUM_STAGES - 1, int(new_stage)))
    if new_stage == self.target_stage and self.transition_t >= 1.0 and not snap:
      return
    self.from_layout = self.to_layout if (self.to_layout is not None and self.transition_t >= 1.0) else self._layout_for(self.current_stage)
    self.to_layout = self._layout_for(new_stage)
    self.from_robot = (self.base_cmd_x, self.base_cmd_y, self.base_cmd_th)
    self.to_robot = compute_robot_target(new_stage, south_layout=self.south_layout)
    self.target_stage = new_stage
    if snap or not self.smooth_transition:
      self.current_stage = new_stage
      self.transition_t = 1.0
      self.needs_robot_snap = True
    else:
      self.transition_t = 0.0

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    spec = build_garage_spec(
        stage=self.target_stage,
        south_layout=self.south_layout,
        server_tier=self.server_tier,
        show_bmw=self.show_bmw,
        show_zones=self.show_zones,
        show_vive_fov=self.show_vive_fov,
        show_towel=self.show_towel,
    )
    self.handle.set_model(spec, watch=_WATCH_FILES)
    return True

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    model, data = event.model, event.data
    layout = self._layout_for(self.target_stage)
    self.mocap_ids = {}
    for name in layout:
      bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
      if bid >= 0 and model.body_mocapid[bid] >= 0:
        self.mocap_ids[name] = int(model.body_mocapid[bid])

    self.from_layout = layout
    self.to_layout = layout
    self.current_stage = self.target_stage
    self.transition_t = 1.0

    jx = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "joint_x")
    jy = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "joint_y")
    jth = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "joint_th")
    self.qpos_base_ids = (int(model.jnt_qposadr[jx]), int(model.jnt_qposadr[jy]), int(model.jnt_qposadr[jth]))
    self.act_base_ids = (
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_x"),
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_y"),
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_th"),
    )
    q_arm, a_arm = [], []
    for k in range(1, 7):
      jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"joint{k}")
      aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_joint{k}")
      if jid >= 0:
        q_arm.append(int(model.jnt_qposadr[jid]))
      if aid >= 0:
        a_arm.append(aid)
    self.qpos_arm_ids, self.act_arm_ids = tuple(q_arm), tuple(a_arm)

    self._apply_mocap(data, 1.0)
    rx, ry, rth = compute_robot_target(self.target_stage, south_layout=self.south_layout)
    self._set_robot_pose_direct(model, data, rx, ry, rth, _ARM_READY if self.target_stage >= 4 else _ARM_STOWED)
    self.needs_robot_snap = False
    self.last_sim_time = float(data.time)

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      self.handle.reload()

  @messages.handler
  def on_config(self, snapshot: user_messages.GarageConfigSnapshot) -> None:
    structural = (
        snapshot.server_tier != self.server_tier
        or snapshot.south_layout != self.south_layout
        or snapshot.show_bmw != self.show_bmw
        or snapshot.show_zones != self.show_zones
        or snapshot.show_vive_fov != self.show_vive_fov
    )
    layout_chg = snapshot.south_layout != self.south_layout or snapshot.show_towel != self.show_towel
    self.south_layout = snapshot.south_layout
    self.server_tier = snapshot.server_tier
    self.show_bmw = snapshot.show_bmw
    self.show_zones = snapshot.show_zones
    self.show_vive_fov = snapshot.show_vive_fov
    self.show_towel = snapshot.show_towel
    self.smooth_transition = snapshot.smooth_transition

    if snapshot.stage != self.target_stage:
      self.tour_running = False
      self.calib_running = False
      self._begin_stage_transition(snapshot.stage)
    elif layout_chg:
      self._begin_stage_transition(self.target_stage, snap=not self.smooth_transition)
    if structural:
      self.handle.reload()

  @messages.handler
  def on_set_stage(self, event: user_messages.SetStageEvent) -> None:
    self.tour_running = False
    self.calib_running = False
    self.manual_vx = self.manual_vy = self.manual_wz = 0.0
    prev_k = (self.target_stage >= 1, self.target_stage >= 3, self.target_stage >= 4)
    new_k = (event.stage >= 1, event.stage >= 3, event.stage >= 4)
    self._begin_stage_transition(event.stage)
    if prev_k != new_k and (self.show_zones or self.show_vive_fov):
      self.handle.reload()

  @messages.handler
  def on_toggle_tour(self, event: user_messages.ToggleTourEvent) -> None:
    del event
    self.calib_running = False
    self.manual_vx = self.manual_vy = self.manual_wz = 0.0
    if self.tour_running:
      self.tour_running = False
    else:
      self.tour_running = True
      self.tour_hold_timer = 0.0
      self._begin_stage_transition(0, snap=True)

  @messages.handler
  def on_toggle_calib(self, event: user_messages.ToggleCalibrationSweepEvent) -> None:
    del event
    self.tour_running = False
    self.manual_vx = self.manual_vy = self.manual_wz = 0.0
    if self.calib_running:
      self.calib_running = False
      self.calib_phase = "STOPPED"
    else:
      if self.target_stage < NUM_STAGES - 1:
        self._begin_stage_transition(NUM_STAGES - 1)
        if self.show_zones or self.show_vive_fov:
          self.handle.reload()
      self.calib_running = True
      self.calib_t = 0.0
      self.calib_phase = "MOVING TO ARENA"

  @messages.handler
  def on_manual_twist(self, snapshot: user_messages.ManualBaseTwist) -> None:
    self.manual_vx, self.manual_vy, self.manual_wz = float(snapshot.vx), float(snapshot.vy), float(snapshot.wz)
    if abs(self.manual_vx) > 1e-4 or abs(self.manual_vy) > 1e-4 or abs(self.manual_wz) > 1e-4:
      self.calib_running = False
      self.calib_phase = "MANUAL JOG"

  def _step_calibration_sweep(self, dt: float) -> tuple[float, float, float, tuple[float, ...]]:
    """Drives DragonBot strictly inside East-half empty center arena (never crosses BMW 330e line!)."""
    self.calib_t += dt
    t = self.calib_t
    cx, cy, ahw, ahd = arena_bounds_for_layout(self.south_layout)
    sx = min(0.55, ahw - 0.40)
    sy = min(0.95, ahd - 0.45)

    if t < 2.0:
      self.calib_phase = "1/4 ARM + VIVE SYNC"
      s = smoothstep(t / 2.0)
      return (cx, cy, 0.0, tuple(a + s * (b - a) for a, b in zip(_ARM_STOWED, _ARM_READY)))
    if t < 10.0:
      self.calib_phase = "2/4 HOLONOMIC SQUARE (BMW 330e SAFE)"
      u = (t - 2.0) / 8.0
      corners = [(cx - sx, cy - sy), (cx + sx, cy - sy), (cx + sx, cy + sy), (cx - sx, cy + sy), (cx - sx, cy - sy)]
      seg = min(3, int(u * 4.0))
      loc = smoothstep(u * 4.0 - seg)
      p0, p1 = corners[seg], corners[seg + 1]
      return (p0[0] + loc * (p1[0] - p0[0]), p0[1] + loc * (p1[1] - p0[1]), 0.0, _ARM_READY)
    if t < 14.5:
      self.calib_phase = "3/4 360 YAW + WRIST TRACKER"
      u = smoothstep((t - 10.0) / 4.5)
      j1 = 0.65 * math.sin(u * 2.0 * math.pi)
      return ((cx - sx) + u * sx, (cy - sy) + u * sy, u * 2.0 * math.pi, (j1, 1.0, 1.25, -0.55, 0.0, 0.0))
    if t < 18.5:
      # Approach East-Wall shoe shelf cleanly (y = -0.98 m in Option 0/1, -0.30 in Option 2)
      self.calib_phase = "4/4 EAST SHOE SHELF CHECK"
      u = smoothstep((t - 14.5) / 4.0)
      ty = -0.92 if self.south_layout in (0, 1) else -0.30
      return (cx + u * (1.62 - cx), cy + u * (ty - cy), -0.25 * u, (0.0, 1.15, 1.50, -0.75, 0.0, 0.0))
    if t < 21.0:
      self.calib_phase = "RETURNING TO CENTER"
      u = smoothstep((t - 18.5) / 2.5)
      ty = -0.92 if self.south_layout in (0, 1) else -0.30
      return (1.62 + u * (cx - 1.62), ty + u * (cy - ty), -0.25 * (1.0 - u), _ARM_READY)

    self.calib_running = False
    self.calib_phase = "VIVE CALIBRATION OK"
    return (cx, cy, 0.0, _ARM_READY)

  @messages.handler
  def on_pre_step(self, event: messages.PreStepEvent) -> None:
    model, data = event.model, event.data
    dt = max(0.0, min(0.05, float(data.time) - self.last_sim_time)) or float(model.opt.timestep)
    self.last_sim_time = float(data.time)

    if self.needs_robot_snap:
      self._apply_mocap(data, 1.0)
      rx, ry, rth = compute_robot_target(self.target_stage, south_layout=self.south_layout)
      self._set_robot_pose_direct(model, data, rx, ry, rth, _ARM_READY if self.target_stage >= 4 else _ARM_STOWED)
      self.needs_robot_snap = False
      return

    if self.transition_t < 1.0:
      self.transition_t = min(1.0, self.transition_t + dt / _TRANSITION_DUR_S)
      self._apply_mocap(data, self.transition_t)
      s = smoothstep(self.transition_t)
      self.base_cmd_x = self.from_robot[0] + s * (self.to_robot[0] - self.from_robot[0])
      self.base_cmd_y = self.from_robot[1] + s * (self.to_robot[1] - self.from_robot[1])
      self.base_cmd_th = self.from_robot[2] + s * (self.to_robot[2] - self.from_robot[2])
      if self.transition_t >= 1.0:
        self.current_stage = self.target_stage
    else:
      self._apply_mocap(data, 1.0)
      if self.tour_running:
        self.tour_hold_timer += dt
        if self.tour_hold_timer >= _TOUR_HOLD_DUR_S:
          self.tour_hold_timer = 0.0
          if self.target_stage < NUM_STAGES - 1:
            self._begin_stage_transition(self.target_stage + 1)
          else:
            self.tour_running = False
            self.calib_running = True
            self.calib_t = 0.0

    arm_cmd = _ARM_READY if self.target_stage >= 4 else _ARM_STOWED
    if self.calib_running and self.transition_t >= 1.0 and self.target_stage >= NUM_STAGES - 1:
      self.base_cmd_x, self.base_cmd_y, self.base_cmd_th, arm_cmd = self._step_calibration_sweep(dt)
    elif (
        self.target_stage >= 4
        and self.transition_t >= 1.0
        and (abs(self.manual_vx) > 1e-4 or abs(self.manual_vy) > 1e-4 or abs(self.manual_wz) > 1e-4)
    ):
      c, s_th = math.cos(self.base_cmd_th), math.sin(self.base_cmd_th)
      wx = c * self.manual_vx - s_th * self.manual_vy
      wy = s_th * self.manual_vx + c * self.manual_vy
      # Virtual BMW 330e safety fence: never let DragonBot cross West of x = -0.15 m!
      acx, acy, ahw, ahd = arena_bounds_for_layout(self.south_layout)
      self.base_cmd_x = max(acx - ahw + 0.05, min(acx + ahw - 0.10, self.base_cmd_x + wx * dt))
      self.base_cmd_y = max(acy - ahd + 0.05, min(acy + ahd - 0.05, self.base_cmd_y + wy * dt))
      self.base_cmd_th += self.manual_wz * dt
    elif not self.calib_running:
      self.calib_phase = "UNDER WOOD DESK" if self.target_stage <= 3 else (
          "PARKING DOCK" if self.target_stage == 4 else "READY IN VIVE ARENA"
      )

    ax, ay, ath = self.act_base_ids
    data.ctrl[ax], data.ctrl[ay], data.ctrl[ath] = self.base_cmd_x, self.base_cmd_y, self.base_cmd_th
    for idx, qval in enumerate(arm_cmd):
      if idx < len(self.act_arm_ids):
        data.ctrl[self.act_arm_ids[idx]] = qval
    if model.nu >= 16:
      data.ctrl[9:16] = _HAND_OPEN

  @messages.handler
  def on_post_step(self, event: messages.PostStepEvent) -> None:
    data = event.data
    qx, qy, qth = self.qpos_base_ids
    bx, by, bth = float(data.qpos[qx]), float(data.qpos[qy]), math.degrees(float(data.qpos[qth]))
    metrics = compute_spatial_metrics(
        stage=self.target_stage,
        south_layout=self.south_layout,
        server_tier=self.server_tier,
        robot_xy=(bx, by),
    )
    st_info = STAGES[self.target_stage]
    self.handle.send_to_viewer(
        user_messages.GarageTelemetry(
            stage=self.current_stage,
            target_stage=self.target_stage,
            stage_title=st_info.title,
            transition_pct=self.transition_t * 100.0,
            tour_running=self.tour_running,
            calib_running=self.calib_running,
            calib_phase=self.calib_phase,
            sim_time=float(data.time),
            robot_trapped=bool(metrics["robot_trapped"]),
            clear_arena_w_m=float(metrics["clear_arena_w_m"]),
            clear_arena_d_m=float(metrics["clear_arena_d_m"]),
            clear_arena_area_m2=float(metrics["clear_arena_area_m2"]),
            bmw_buffer_cm=float(metrics["bmw_buffer_cm"]),
            min_robot_clearance_cm=float(metrics["min_robot_clearance_cm"]),
            desk_height_m=float(metrics["desk_height_m"]),
            server_status=str(metrics["server_status"]),
            vive_status=str(metrics["vive_status"]),
            sofa_status=str(metrics["sofa_status"]),
            base_x=bx,
            base_y=by,
            base_th_deg=bth,
        )
    )

"""Simulation-side MuJoCo Studio plugin for the Dragonbot Interactive Digital Twin.

Features:
  - Starts safely at YAM zero-joint home [0..0] + Aero Hand OPEN in PREVIEW (Sim Only) mode.
  - Joint Jog (6-DOF) + Cartesian IK (base-frame X,Y,Z,R,P,Y) + quick presets.
  - Live 3D self-collision, joint-limit, and floor-clearance guard (DragonbotCollisionGuard)
    enforced BEFORE every command in both sim and real hardware sync.
  - Non-blocking TCP bridge client (127.0.0.1:18765 over SSH tunnel) to Robot PC:
      * Sync Twin <- Real (zero-jump alignment before arming)
      * ARMED live streaming of rate-limited /yam/joint_cmd, /right/joint_control, /spacemouse/cmd_vel
      * Live telemetry overlay (real YAM joints, Aero Hand mA/°C, real SpaceMouse Twist)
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
if str(_DIR) not in sys.path:
  sys.path.insert(0, str(_DIR))

from collision_guard import DragonbotCollisionGuard, YAM_HOME_Q, YAM_JOINT_HIGH, YAM_JOINT_LOW
import messages as user_messages
from scene_builder import _DRAGONBOT_XML, build_digital_twin_spec
from spacemouse_hid import SpaceMouseHIDReader
from twin_client import TwinBridgeClient

_WATCH_FILES = [
    str(_DRAGONBOT_XML),
    str(_DRAGONBOT_XML.parent.parent / "assets" / "aero_hand" / "right_hand_wrist.xml"),
]

# Arm presets (6-DOF YAM rad)
ARM_PRESETS = {
    "home":    np.array([0.0, 0.00, 0.00,  0.00, 0.0, 0.0], dtype=np.float64),
    "ready":   np.array([0.0, 0.80, 1.20, -0.40, 0.0, 0.0], dtype=np.float64),
    "forward": np.array([0.0, 1.45, 1.25,  0.20, 0.0, 0.0], dtype=np.float64),
    "floor":   np.array([0.0, 2.35, 1.15,  0.45, 0.0, 0.0], dtype=np.float64),
}

# Aero Hand slider presets: [thumb_abd, thumb_flex, index, middle, ring, pinky] in [0, 1]
# Open keeps thumb_abd slightly off 0.0 (~10 deg) to avoid pressing the 0-deg mechanical stop.
HAND_SLIDER_PRESETS = {
    "open":     [0.12, 0.00, 0.00, 0.00, 0.00, 0.00],
    "pregrasp": [0.85, 0.00, 0.00, 0.00, 0.00, 0.00],
    "pinch":    [0.90, 0.72, 0.78, 0.15, 0.10, 0.10],
    "grasp":    [0.95, 0.80, 0.85, 0.85, 0.85, 0.85],
}

HAND_OPEN_CTRL = np.array([0.107446, 0.108143, 0.107442, 0.109290, 0.00, 0.038356, 0.109869])
HAND_CLOSED_CTRL = np.array([0.056, 0.056, 0.056, 0.056, 1.50, 0.0245, 0.076])

HAND_JOINT_NAMES_16 = [
    "hand_right_thumb_cmc_abd",
    "hand_right_thumb_cmc_flex",
    "hand_right_thumb_mcp",
    "hand_right_thumb_ip",
    "hand_right_index_mcp_flex",
    "hand_right_index_pip",
    "hand_right_index_dip",
    "hand_right_middle_mcp_flex",
    "hand_right_middle_pip",
    "hand_right_middle_dip",
    "hand_right_ring_mcp_flex",
    "hand_right_ring_pip",
    "hand_right_ring_dip",
    "hand_right_pinky_mcp_flex",
    "hand_right_pinky_pip",
    "hand_right_pinky_dip",
]

# Palm-down neutral rotation matrix in base frame:
# +X_palm(thumb)=+Y_base, +Y_palm(dorsal)=+Z_base, +Z_palm(fingers)=+X_base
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


def _rpy_deg_to_hand_rot(rpy_deg: np.ndarray) -> np.ndarray:
  r, p, y = [math.radians(float(v)) for v in rpy_deg]
  return _rz(y) @ _ry(p) @ _rx(r) @ _R_PALM_DOWN


def _hand_rot_to_rpy_deg(r_hand_in_base: np.ndarray) -> list[float]:
  r_rel = r_hand_in_base @ _R_PALM_DOWN.T
  pitch = math.asin(float(np.clip(-r_rel[2, 0], -1.0, 1.0)))
  roll = math.atan2(float(r_rel[2, 1]), float(r_rel[2, 2]))
  yaw = math.atan2(float(r_rel[1, 0]), float(r_rel[0, 0]))
  return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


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


def _sliders_to_hand_ctrl(sliders: list[float]) -> np.ndarray:
  s = np.clip(np.asarray(sliders, dtype=np.float64), 0.0, 1.0)
  ctrl = HAND_OPEN_CTRL.copy()
  # [index, middle, ring, pinky, thumb_abd, th1, th2]
  ctrl[0] = HAND_OPEN_CTRL[0] + s[2] * (HAND_CLOSED_CTRL[0] - HAND_OPEN_CTRL[0])
  ctrl[1] = HAND_OPEN_CTRL[1] + s[3] * (HAND_CLOSED_CTRL[1] - HAND_OPEN_CTRL[1])
  ctrl[2] = HAND_OPEN_CTRL[2] + s[4] * (HAND_CLOSED_CTRL[2] - HAND_OPEN_CTRL[2])
  ctrl[3] = HAND_OPEN_CTRL[3] + s[5] * (HAND_CLOSED_CTRL[3] - HAND_OPEN_CTRL[3])
  ctrl[4] = HAND_OPEN_CTRL[4] + s[0] * (HAND_CLOSED_CTRL[4] - HAND_OPEN_CTRL[4])
  ctrl[5] = HAND_OPEN_CTRL[5] + s[1] * (HAND_CLOSED_CTRL[5] - HAND_OPEN_CTRL[5])
  ctrl[6] = HAND_OPEN_CTRL[6] + s[1] * (HAND_CLOSED_CTRL[6] - HAND_OPEN_CTRL[6])
  return ctrl


class SimPlugin(plugin.SimPlugin):
  """Interactive Digital Twin simulator, collision guard, IK solver, and Robot-PC sync."""

  arm_mode: str = "joint"
  q_target: np.ndarray = YAM_HOME_Q.copy()
  q_cmd: np.ndarray = YAM_HOME_Q.copy()
  ee_pos_base: np.ndarray = np.array([0.20, 0.0, 0.55], dtype=np.float64)
  ee_rpy_deg: np.ndarray = np.array([0.0, 0.0, 0.0], dtype=np.float64)
  ik_pos_err_mm: float = 0.0
  ik_rot_err_deg: float = 0.0

  hand_preset: str = "open"
  hand_sliders: list[float] = HAND_SLIDER_PRESETS["open"].copy()
  hand_sliders_cmd: np.ndarray = np.array(HAND_SLIDER_PRESETS["open"], dtype=np.float64)
  _hand_curr_ema: np.ndarray = np.zeros(7, dtype=np.float64)
  base_pose_cmd: np.ndarray = np.zeros(3, dtype=np.float64)
  base_jog_vel: np.ndarray = np.zeros(3, dtype=np.float64)
  base_active_cmd_vel: np.ndarray = np.zeros(3, dtype=np.float64)
  sm_enabled: bool = True
  sm_require_deadman: bool = True
  sm_max_xy: float = 0.20
  sm_max_wz: float = 0.60
  _prev_sm_btn_right: bool = False

  collision_safe: bool = True
  min_clearance_mm: float = 100.0
  collision_msg: str = "CLEAR"
  floor_clearance_mm: float = 25.0
  show_camera_frustums: bool = True
  _preserve_pose_on_reload: bool = False
  _q_waypoints: list[np.ndarray] | None = None

  guard: DragonbotCollisionGuard | None = None
  bridge: TwinBridgeClient | None = None
  spacemouse: SpaceMouseHIDReader | None = None
  _model: mujoco.MjModel | None = None
  _ik_data: mujoco.MjData | None = None
  _grasp_site_id: int = -1
  _mocap_id: int = -1
  _hand_qpos_adrs: list[int] = []
  _last_tx_ts: float = 0.0
  _last_ui_ts: float = 0.0

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    spec = build_digital_twin_spec(show_camera_frustums=self.show_camera_frustums)
    self.handle.set_model(spec, watch=_WATCH_FILES)
    return True

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    self._model = event.model
    self._ik_data = mujoco.MjData(event.model)
    self._grasp_site_id = mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site")
    tgt_body = mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_BODY, "ee_target_marker")
    self._mocap_id = int(event.model.body_mocapid[tgt_body]) if tgt_body >= 0 else -1
    self._hand_qpos_adrs = [
        int(event.model.jnt_qposadr[mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_JOINT, n)])
        for n in HAND_JOINT_NAMES_16
    ]

    # Always refresh guard on model load so dragonbot.xml edits take effect immediately
    self.guard = DragonbotCollisionGuard(floor_clearance_m=self.floor_clearance_mm / 1000.0)
    if self.bridge is None:
      self.bridge = TwinBridgeClient(host="127.0.0.1", port=18765)
    if self.spacemouse is None:
      self.spacemouse = SpaceMouseHIDReader(max_xy_vel=self.sm_max_xy, max_wz_vel=self.sm_max_wz)

    mujoco.mj_resetData(event.model, event.data)
    if self._preserve_pose_on_reload:
      self._preserve_pose_on_reload = False
    else:
      # Start cleanly at YAM zero-joint home + Aero Hand OPEN
      self.q_target = YAM_HOME_Q.copy()
      self.q_cmd = YAM_HOME_Q.copy()
      self._q_waypoints = None
      self.hand_sliders_cmd = np.asarray(self.hand_sliders, dtype=np.float64)
      self._hand_curr_ema = np.zeros(7, dtype=np.float64)
      self.base_pose_cmd = np.zeros(3, dtype=np.float64)
      self.base_jog_vel = np.zeros(3, dtype=np.float64)
    event.data.qpos[0:3] = self.base_pose_cmd
    event.data.qpos[3:9] = self.q_cmd
    event.data.ctrl[0:3] = self.base_pose_cmd
    event.data.ctrl[3:9] = self.q_cmd
    event.data.ctrl[9:16] = _sliders_to_hand_ctrl(self.hand_sliders_cmd.tolist())
    mujoco.mj_forward(event.model, event.data)
    self._sync_ee_from_q(self.q_cmd)
    self._update_mocap(event.data)

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      self.handle.reload()

  # ── Kinematics helpers ──────────────────────────────────────────────────────

  def _sync_ee_from_q(self, q_arm: np.ndarray) -> None:
    if self._model is None or self._ik_data is None or self._grasp_site_id < 0:
      return
    self._ik_data.qpos[:] = 0.0
    self._ik_data.qpos[3:9] = q_arm
    mujoco.mj_kinematics(self._model, self._ik_data)
    self.ee_pos_base = self._ik_data.site_xpos[self._grasp_site_id].copy()
    r_hand = self._ik_data.site_xmat[self._grasp_site_id].reshape(3, 3).copy()
    self.ee_rpy_deg = np.array(_hand_rot_to_rpy_deg(r_hand), dtype=np.float64)
    self.ik_pos_err_mm = 0.0
    self.ik_rot_err_deg = 0.0

  def _solve_cartesian_ik(self, pos_base: np.ndarray, rpy_deg: np.ndarray, q_seed: np.ndarray) -> np.ndarray:
    if self._model is None or self._ik_data is None or self._grasp_site_id < 0:
      return q_seed.copy()
    d = self._ik_data
    d.qpos[:] = 0.0
    q = np.clip(q_seed.copy(), YAM_JOINT_LOW, YAM_JOINT_HIGH)
    r_des = _rpy_deg_to_hand_rot(rpy_deg)
    jacp = np.zeros((3, self._model.nv))
    jacr = np.zeros((3, self._model.nv))
    pos_err = 0.0
    rot_err = 0.0
    for _ in range(120):
      d.qpos[3:9] = q
      mujoco.mj_forward(self._model, d)
      e_pos = pos_base - d.site_xpos[self._grasp_site_id]
      e_rot = _rot_err_vec(d.site_xmat[self._grasp_site_id].reshape(3, 3), r_des)
      pos_err = float(np.linalg.norm(e_pos))
      rot_err = float(np.linalg.norm(e_rot))
      if pos_err < 1.0e-3 and rot_err < 1.5e-2:
        break
      mujoco.mj_jacSite(self._model, d, jacp, jacr, self._grasp_site_id)
      J = np.vstack([jacp[:, 3:9], 0.35 * jacr[:, 3:9]])
      err = np.concatenate([e_pos, 0.35 * e_rot])
      dq = J.T @ np.linalg.solve(J @ J.T + 2.25e-4 * np.eye(6), err)
      nrm = float(np.linalg.norm(dq))
      if nrm > 0.22:
        dq *= 0.22 / nrm
      q = np.clip(q + dq, YAM_JOINT_LOW, YAM_JOINT_HIGH)
    self.ik_pos_err_mm = pos_err * 1000.0
    self.ik_rot_err_deg = math.degrees(rot_err)
    return q

  def _apply_guarded_arm_target(self, q_des: np.ndarray, q_hand: np.ndarray | None = None) -> None:
    if self.guard is None:
      self.q_target = np.clip(q_des, YAM_JOINT_LOW, YAM_JOINT_HIGH)
      return
    q_safe, res = self.guard.project_safe_target(self.q_cmd, q_des, q_hand=q_hand)
    self.q_target = q_safe
    self.collision_safe = res.safe
    self.min_clearance_mm = res.min_clearance_m * 1000.0
    self.collision_msg = "CLEAR" if res.safe else res.violation

  def _update_mocap(self, data: mujoco.MjData) -> None:
    if self._mocap_id < 0:
      return
    bx, by, bth = float(data.qpos[0]), float(data.qpos[1]), float(data.qpos[2])
    r_b = _rz(bth)
    p_w = np.array([bx, by, 0.0]) + r_b @ self.ee_pos_base
    r_w = r_b @ _rpy_deg_to_hand_rot(self.ee_rpy_deg)
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, r_w.ravel())
    data.mocap_pos[self._mocap_id] = p_w
    data.mocap_quat[self._mocap_id] = quat

  # ── Viewer UI Event Handlers ────────────────────────────────────────────────

  @messages.handler
  def on_set_arm_mode(self, ev: user_messages.SetArmMode) -> None:
    self.arm_mode = ev.mode
    if ev.mode == "cartesian":
      self._sync_ee_from_q(self.q_cmd)

  @messages.handler
  def on_set_arm_joints(self, ev: user_messages.SetArmJoints) -> None:
    if len(ev.q) == 6:
      self.arm_mode = "joint"
      self._q_waypoints = None
      self._apply_guarded_arm_target(np.asarray(ev.q, dtype=np.float64))
      self._sync_ee_from_q(self.q_target)

  @messages.handler
  def on_step_arm_joint(self, ev: user_messages.StepArmJoint) -> None:
    if 0 <= ev.joint_idx < 6:
      self.arm_mode = "joint"
      self._q_waypoints = None
      q_des = self.q_target.copy()
      q_des[ev.joint_idx] += math.radians(ev.delta_deg)
      self._apply_guarded_arm_target(q_des)
      self._sync_ee_from_q(self.q_target)

  @messages.handler
  def on_set_cartesian(self, ev: user_messages.SetCartesianTarget) -> None:
    if len(ev.pos_base) == 3 and len(ev.rpy_deg) == 3:
      self.arm_mode = "cartesian"
      self._q_waypoints = None
      self.ee_pos_base = np.asarray(ev.pos_base, dtype=np.float64)
      self.ee_rpy_deg = np.asarray(ev.rpy_deg, dtype=np.float64)
      q_ik = self._solve_cartesian_ik(self.ee_pos_base, self.ee_rpy_deg, self.q_cmd)
      self._apply_guarded_arm_target(q_ik)

  @messages.handler
  def on_apply_preset(self, ev: user_messages.ApplyArmPreset) -> None:
    if ev.preset in ARM_PRESETS:
      self.arm_mode = "joint"
      self._q_waypoints = None
      q_dest = ARM_PRESETS[ev.preset]
      # If straight-line unfold/fold near folded [0..0] clips wrist D435 against link_2,
      # route automatically through a safe neutral-wrist unfold waypoint.
      if self.guard is not None and not self.guard.check_path(self.q_cmd, q_dest).safe:
        unfold_mid = np.array([float(q_dest[0]), 0.55, 0.85, 0.0, 0.0, 0.0], dtype=np.float64)
        if (
            self.guard.check_path(self.q_cmd, unfold_mid).safe
            and self.guard.check_path(unfold_mid, q_dest).safe
        ):
          self._q_waypoints = [q_dest.copy()]
          self._apply_guarded_arm_target(unfold_mid)
          self._sync_ee_from_q(q_dest)
          return
      self._apply_guarded_arm_target(q_dest)
      self._sync_ee_from_q(self.q_target)

  @messages.handler
  def on_set_show_camera_frustums(self, ev: user_messages.SetShowCameraFrustums) -> None:
    want = bool(ev.show)
    if want != self.show_camera_frustums:
      self.show_camera_frustums = want
      self._preserve_pose_on_reload = True
      self.handle.reload()

  @messages.handler
  def on_set_hand_preset(self, ev: user_messages.SetHandPreset) -> None:
    if ev.preset in HAND_SLIDER_PRESETS:
      self.hand_preset = ev.preset
      self.hand_sliders = list(HAND_SLIDER_PRESETS[ev.preset])

  @messages.handler
  def on_set_hand_sliders(self, ev: user_messages.SetHandSliders) -> None:
    if len(ev.sliders) == 6:
      self.hand_preset = "custom"
      self.hand_sliders = [float(np.clip(v, 0.0, 1.0)) for v in ev.sliders]

  @messages.handler
  def on_set_base_jog(self, ev: user_messages.SetBaseJog) -> None:
    self.base_jog_vel = np.clip(
        np.array([ev.vx, ev.vy, ev.wz], dtype=np.float64),
        [-0.25, -0.25, -0.75],
        [0.25, 0.25, 0.75],
    )

  @messages.handler
  def on_set_spacemouse_config(self, ev: user_messages.SetSpaceMouseConfig) -> None:
    self.sm_enabled = bool(ev.enabled)
    self.sm_require_deadman = bool(ev.require_deadman)
    self.sm_max_xy = float(np.clip(ev.max_xy, 0.05, 0.50))
    self.sm_max_wz = float(np.clip(ev.max_wz, 0.15, 1.50))
    if self.spacemouse is not None:
      self.spacemouse.set_limits(self.sm_max_xy, self.sm_max_wz)

  @messages.handler
  def on_set_floor_clearance(self, ev: user_messages.SetFloorClearance) -> None:
    self.floor_clearance_mm = float(np.clip(ev.clearance_mm, 5.0, 100.0))
    if self.guard is not None:
      self.guard.set_margins(floor_clearance_m=self.floor_clearance_mm / 1000.0)
      self._apply_guarded_arm_target(self.q_target)

  @messages.handler
  def on_bridge_action(self, ev: user_messages.BridgeAction) -> None:
    if self.bridge is None:
      return
    act = ev.action
    telem = self.bridge.get_telemetry()
    if act == "connect":
      self.bridge.request_connect()
    elif act == "sync_from_real":
      if telem.yam_q is not None and len(telem.yam_q) == 6:
        q_real = np.clip(np.asarray(telem.yam_q, dtype=np.float64), YAM_JOINT_LOW, YAM_JOINT_HIGH)
        self.q_cmd = q_real.copy()
        self.q_target = q_real.copy()
        self._sync_ee_from_q(self.q_cmd)
    elif act == "arm":
      if self.collision_safe:
        self.bridge.send_mode("arm", sim_arm_q=self.q_cmd.tolist())
    elif act == "disarm":
      self.base_jog_vel[:] = 0.0
      self.bridge.send_mode("disarm")
    elif act == "park":
      self.base_jog_vel[:] = 0.0
      self._apply_guarded_arm_target(YAM_HOME_Q)
      self._sync_ee_from_q(self.q_target)
      self.bridge.send_mode("park")
    elif act == "estop":
      self.base_jog_vel[:] = 0.0
      self.q_target = self.q_cmd.copy()
      self.bridge.send_mode("estop")

  # ── Physics Step & Bridge Sync ──────────────────────────────────────────────

  @messages.handler
  def on_pre_step(self, event: messages.PreStepEvent) -> None:
    dt = event.model.opt.timestep
    telem = self.bridge.get_telemetry() if self.bridge is not None else None

    # 1. Rate-limit arm motion (stricter 0.40 rad/s when armed on real hardware!)
    armed = bool(telem is not None and telem.armed and not telem.estop)
    if self._q_waypoints and float(np.max(np.abs(self.q_target - self.q_cmd))) < 0.02:
      next_wp = self._q_waypoints.pop(0)
      self._apply_guarded_arm_target(next_wp)
    max_vel = 0.40 if armed else 1.25
    max_step = max_vel * dt
    delta = np.clip(self.q_target - self.q_cmd, -max_step, max_step)
    q_next = self.q_cmd + delta

    if self.guard is not None:
      res = self.guard.check_pose(q_next)
      self.collision_safe = res.safe
      self.min_clearance_mm = res.min_clearance_m * 1000.0
      if res.safe:
        self.q_cmd = q_next
        if self.collision_msg != "CLEAR" and float(np.max(np.abs(self.q_target - self.q_cmd))) < 1e-3:
          self.collision_msg = "CLEAR"
      else:
        self.collision_msg = res.violation
        self.q_target = self.q_cmd.copy()
    else:
      self.q_cmd = q_next

    # 2. Holonomic base velocity integration:
    #    Priority: MacBook SpaceMouse HID -> Studio manual jog sliders -> Robot-PC SpaceMouse mirror
    sm = self.spacemouse.get_state() if self.spacemouse is not None else None
    if sm is not None and sm.connected and sm.btn_right and not self._prev_sm_btn_right:
      # Right SpaceMouse button = instant zero velocity + E-STOP on real robot!
      self.base_jog_vel[:] = 0.0
      self.base_active_cmd_vel[:] = 0.0
      if armed and self.bridge is not None:
        self.bridge.send_mode("estop")
    self._prev_sm_btn_right = bool(sm is not None and sm.btn_right)

    sm_vel = np.zeros(3, dtype=np.float64)
    if sm is not None and sm.connected and self.sm_enabled and not sm.btn_right:
      # In SIM PREVIEW move freely; when ARMED on real hardware honor Left-Btn deadman if enabled
      deadman_ok = (not armed) or (not self.sm_require_deadman) or sm.btn_left
      if deadman_ok:
        sm_vel = np.array([sm.vx, sm.vy, sm.wz], dtype=np.float64)

    if float(np.linalg.norm(sm_vel)) > 1e-4:
      bv = sm_vel
      self.base_active_cmd_vel = sm_vel.copy()
    elif float(np.linalg.norm(self.base_jog_vel)) > 1e-4:
      bv = self.base_jog_vel
      self.base_active_cmd_vel = self.base_jog_vel.copy()
    else:
      self.base_active_cmd_vel[:] = 0.0
      if telem is not None and telem.connected and 0.0 <= telem.base_age_s < 0.5:
        bv = np.asarray(telem.base_vel, dtype=np.float64)
      else:
        bv = np.zeros(3, dtype=np.float64)

    th = float(self.base_pose_cmd[2])
    c, s = math.cos(th), math.sin(th)
    self.base_pose_cmd[0] += (bv[0] * c - bv[1] * s) * dt
    self.base_pose_cmd[1] += (bv[0] * s + bv[1] * c) * dt
    self.base_pose_cmd[2] = (th + bv[2] * dt + math.pi) % (2.0 * math.pi) - math.pi

    # 3. Smoothly slew-rate limit Aero Hand sliders so presets glide gently on hardware
    h_target = np.asarray(self.hand_sliders, dtype=np.float64)
    max_h_step = (1.1 if armed else 3.0) * dt
    self.hand_sliders_cmd = self.hand_sliders_cmd + np.clip(
        h_target - self.hand_sliders_cmd, -max_h_step, max_h_step
    )

    # 4. Apply commands to MuJoCo actuators
    event.data.ctrl[0:3] = self.base_pose_cmd
    event.data.ctrl[3:9] = self.q_cmd
    event.data.ctrl[9:16] = _sliders_to_hand_ctrl(self.hand_sliders_cmd.tolist())
    self._update_mocap(event.data)

  @messages.handler
  def on_post_step(self, event: messages.PostStepEvent) -> None:
    now = time.monotonic()
    telem = self.bridge.get_telemetry() if self.bridge is not None else None

    # Read coupled 16-DOF Aero Hand joint angles (rad) from MuJoCo for /right/joint_control
    hand_q16 = [float(event.data.qpos[adr]) for adr in self._hand_qpos_adrs]

    # Stream to Robot PC at 30 Hz ONLY when armed, collision-safe, and not in E-STOP
    if (
        self.bridge is not None
        and telem is not None
        and telem.connected
        and telem.armed
        and not telem.estop
        and self.collision_safe
        and (now - self._last_tx_ts) >= (1.0 / 30.0)
    ):
      self._last_tx_ts = now
      self.bridge.send_cmd(
          arm_q=self.q_cmd.tolist(),
          hand_q=hand_q16,
          base_vel=self.base_active_cmd_vel.tolist(),
      )

    # Throttle Viewer snapshot to 25 Hz
    if (now - self._last_ui_ts) < 0.04:
      return
    self._last_ui_ts = now

    sim_q = event.data.qpos[3:9].tolist()
    has_real_arm = bool(telem is not None and telem.yam_q is not None and 0.0 <= telem.yam_age_s < 2.0)
    real_q = list(telem.yam_q) if has_real_arm else [0.0] * 6
    max_err = (
        float(np.max(np.abs(np.asarray(self.q_cmd) - np.asarray(real_q))))
        if has_real_arm
        else 0.0
    )

    has_real_hand = bool(
        telem is not None and telem.hand_currents_ma is not None and 0.0 <= telem.hand_age_s < 2.0
    )
    if has_real_hand and len(telem.hand_currents_ma) == 7:
      raw_abs = np.abs(np.asarray(telem.hand_currents_ma, dtype=np.float64))
      # 0.25s EMA smooths single-frame 20ms Feetech acceleration transients while preserving sustained load
      self._hand_curr_ema = 0.80 * self._hand_curr_ema + 0.20 * raw_abs
      max_ma = float(np.max(self._hand_curr_ema))
    else:
      max_ma = 0.0
    max_temp = max(telem.hand_temps_c, default=0.0) if (has_real_hand and telem.hand_temps_c) else 0.0

    sm = self.spacemouse.get_state() if self.spacemouse is not None else None
    self.handle.send_to_viewer(
        user_messages.TwinSnapshot(
            bridge_connected=bool(telem.connected) if telem else False,
            bridge_armed=bool(telem.armed) if telem else False,
            bridge_estop=bool(telem.estop) if telem else False,
            bridge_fault=telem.fault if telem else "",
            bridge_latency_ms=telem.latency_ms if telem else 0.0,
            arm_mode=self.arm_mode,
            sim_arm_q=sim_q,
            target_arm_q=self.q_target.tolist(),
            real_arm_q=real_q,
            has_real_arm=has_real_arm,
            max_arm_err_rad=max_err,
            ee_pos_base=self.ee_pos_base.tolist(),
            ee_rpy_deg=self.ee_rpy_deg.tolist(),
            ik_pos_err_mm=self.ik_pos_err_mm,
            ik_rot_err_deg=self.ik_rot_err_deg,
            collision_safe=self.collision_safe,
            min_clearance_mm=self.min_clearance_mm,
            collision_msg=self.collision_msg,
            floor_clearance_mm=self.floor_clearance_mm,
            hand_preset=self.hand_preset,
            hand_sliders=list(self.hand_sliders),
            has_real_hand=has_real_hand,
            hand_max_current_ma=max_ma,
            hand_max_temp_c=max_temp,
            base_pose=event.data.qpos[0:3].tolist(),
            base_jog_vel=self.base_active_cmd_vel.tolist(),
            real_base_vel=list(telem.base_vel) if telem else [0.0, 0.0, 0.0],
            sm_connected=bool(sm.connected) if sm else False,
            sm_name=sm.product_name if sm else "",
            sm_vel=[sm.vx, sm.vy, sm.wz] if sm else [0.0, 0.0, 0.0],
            sm_btn_left=bool(sm.btn_left) if sm else False,
            sm_btn_right=bool(sm.btn_right) if sm else False,
            sm_enabled=self.sm_enabled,
            sm_require_deadman=self.sm_require_deadman,
            sm_max_xy=self.sm_max_xy,
            sm_max_wz=self.sm_max_wz,
            show_camera_frustums=self.show_camera_frustums,
        )
    )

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
_REPO_ROOT = _DIR.parents[1]
for _p in (str(_DIR), str(_REPO_ROOT)):
  if _p not in sys.path:
    sys.path.insert(0, _p)

from audio_feedback import AudioFeedback
from collision_guard import DragonbotCollisionGuard, YAM_HOME_Q, YAM_JOINT_HIGH, YAM_JOINT_LOW
from manipulation.api import (
    AERO_HAND_CALIB_JSON,
    clamp_hand_sliders,
    clamp_head_pan_tilt,
    find_hand_actuator_ids,
    find_head_actuator_ids,
)
import messages as user_messages
from quest3_hand import (
    EgoTrajectoryRecorder,
    EgoTrajectoryReplayer,
    FILTER_PRESETS,
    Quest3HandReceiver,
    THUMB_ABD_SLIDER_MAX,
    THUMB_ABD_SLIDER_MIN,
    compute_horizontal_yaw_align,
)
from quest3_webxr_bridge import Quest3WebXRBridge
from scene_builder import (
    DEFAULT_SHOE_XY,
    DEFAULT_SHOE_YAW_DEG,
    _DRAGONBOT_XML,
    build_digital_twin_spec,
)
from simulation.dragonbot_grasp_bench.hand_physics import (
    HARDWARE_REGIMES,
    configure_hand_contacts,
    sliders_to_mj_hand_ctrl,
)
from spacemouse_hid import SpaceMouseHIDReader
from twin_client import TwinBridgeClient

_WATCH_FILES = [
    str(_DRAGONBOT_XML),
    str(_DRAGONBOT_XML.parent.parent / "assets" / "aero_hand" / "right_hand_wrist.xml"),
    str(AERO_HAND_CALIB_JSON),
]

# Arm presets (6-DOF YAM rad) — verified high-manipulability V0.3 hover poses!
ARM_PRESETS = {
    "home":           np.array([0.00, 0.00, 0.00,  0.00, 0.00, 0.0], dtype=np.float64),
    "ready":          np.array([0.10, 1.65, 1.35, -0.35, 0.18, 0.0], dtype=np.float64),
    "shoe_approach":  np.array([0.08, 2.45, 1.15,  0.20, 0.00, 0.0], dtype=np.float64),
    "lift":           np.array([0.08, 1.45, 1.25, -0.25, 0.00, 0.0], dtype=np.float64),
    "shelf_approach": np.array([0.92, 1.80, 1.28,  0.05, 0.00, 0.0], dtype=np.float64),
    "forward":        np.array([0.00, 1.45, 1.25,  0.20, 0.00, 0.0], dtype=np.float64),
    "floor":          np.array([0.00, 2.35, 1.15,  0.45, 0.00, 0.0], dtype=np.float64),
}

# Aero Hand slider presets: [thumb_abd, thumb_flex, index, middle, ring, pinky]
# Canonical V0.3 thumb_abd safe bounds: [0.105, 0.740] -> [10.5 deg, 74.0 deg].
HAND_SLIDER_PRESETS = {
    "open":     [0.105, 0.00, 0.00, 0.00, 0.00, 0.00],
    "pregrasp": [0.72,  0.00, 0.00, 0.00, 0.00, 0.00],
    "pinch":    [0.74,  0.72, 0.78, 0.15, 0.10, 0.10],
    "grasp":    [0.74,  0.80, 0.85, 0.85, 0.85, 0.82],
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
  return sliders_to_mj_hand_ctrl(clamp_hand_sliders(sliders))


class SimPlugin(plugin.SimPlugin):
  """Interactive Digital Twin simulator, collision guard, IK solver, and Robot-PC sync."""

  arm_mode: str = "joint"
  q_target: np.ndarray = YAM_HOME_Q.copy()
  q_cmd: np.ndarray = YAM_HOME_Q.copy()
  ee_pos_base: np.ndarray = np.array([0.20, 0.0, 0.55], dtype=np.float64)
  ee_rpy_deg: np.ndarray = np.array([0.0, 0.0, 0.0], dtype=np.float64)
  ee_rot_base: np.ndarray = _R_PALM_DOWN.copy()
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
  quest3: Quest3HandReceiver | None = None
  webxr: Quest3WebXRBridge | None = None
  ego_recorder: EgoTrajectoryRecorder | None = None
  ego_replayer: EgoTrajectoryReplayer | None = None
  audio: AudioFeedback | None = None

  # Quest 3 dual-hand streaming, pinch-clutch, safe STANDBY gate & Ego state
  q3_enabled: bool = True
  q3_transport: str = "udp"
  q3_port: int = 9000
  q3_side: str = "right"
  q3_control_mode: str = "split_lr"    # "split_lr" (L=Arm+Mode, R=Hand) | "right_only"
  q3_clutch_mode: str = "left_pinch"   # "left_pinch" | "sm_lbtn" | "always"
  q3_clutch_engaged: bool = False
  q3_drive_hand: bool = False          # SAFE STANDBY on boot! Tap L-Mid Pinch or click button when ready
  q3_drive_arm: bool = True
  q3_drive_rot: bool = True
  q3_precision_mode: bool = False      # Agile 1.50x by default (hold TRIGGER for Fine 0.40x!)
  q3_arm_scale: float = 1.50
  q3_filter_preset: str = "balanced"
  audio_enabled: bool = True
  q3_status_msg: str = "READY: Hold Left [GRIP] to move Arm (1.5x Agile) | Tap Left [X] to arm Right Hand!"
  _q3_wrist_anchor_flu: np.ndarray | None = None
  _q3_wrist_rot_anchor_flu: np.ndarray | None = None
  _q3_left_vis_origin_flu: np.ndarray | None = None
  _q3_yaw_align: np.ndarray = np.eye(3, dtype=np.float64)
  _q3_ee_anchor_base: np.ndarray | None = None
  _q3_ee_rot_anchor_base: np.ndarray | None = None
  _q3_unfolding_for_anchor: bool = False
  _q3_hand_ramp_t0: float = 0.0
  _q3_hand_ramp_from: np.ndarray = np.array([0.105, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
  _q3_prev_clutch: bool = False
  _q3_prev_l_mid_pinch: bool = False
  _q3_prev_l_ring_pinch: bool = False
  _xr_prev_btn_x: bool = False
  _xr_prev_btn_y: bool = False
  _xr_prev_btn_stick: bool = False
  _q3_last_mid_toggle_ts: float = 0.0
  _q3_last_ring_toggle_ts: float = 0.0
  _xr_last_btn_ts: float = 0.0
  _xr_last_stick_click_ts: float = 0.0
  _q3_last_ik_ts: float = 0.0
  _q3_last_rec_ts: float = 0.0
  _q3_prev_glitches: int = 0
  _prev_collision_safe: bool = True

  # Smooth arm joint velocity state (C1 acceleration-limited tracking)
  _q_vel_cmd: np.ndarray = np.zeros(6, dtype=np.float64)

  # Shoe physics & tactile contact tracking
  _shoe_body_id: int = -1
  _shoe_qpos_adr: int = -1
  _shoe_dof_adr: int = -1
  _shoe_reset_requested: bool = False
  _shoe_geom_ids: set[int] = set()
  _hand_geom_finger_map: dict[int, str] = {}
  shoe_contact_fingers: int = 0
  shoe_grasp_locked: bool = False
  shoe_height_cm: float = 0.0
  _prev_shoe_contacts: int = 0
  _prev_shoe_grasp_locked: bool = False

  # DragonBot V0.3 2-DOF Pan-Tilt Head [pan_rad, tilt_rad]
  head_pan_tilt_rad: np.ndarray = np.array([0.0, 0.0], dtype=np.float64)
  _hand_act_ids: np.ndarray = np.arange(11, 18, dtype=np.int32)
  _head_act_ids: tuple[int, int] | None = (9, 10)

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
    configure_hand_contacts(event.model, HARDWARE_REGIMES["bare_2300"])
    self._hand_act_ids = find_hand_actuator_ids(event.model)
    self._head_act_ids = find_head_actuator_ids(event.model)
    self._ik_data = mujoco.MjData(event.model)
    self._grasp_site_id = mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site")
    tgt_body = mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_BODY, "ee_target_marker")
    self._mocap_id = int(event.model.body_mocapid[tgt_body]) if tgt_body >= 0 else -1
    self._hand_qpos_adrs = [
        int(event.model.jnt_qposadr[mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_JOINT, n)])
        for n in HAND_JOINT_NAMES_16
    ]

    # Always refresh V0.3 guard on model load so dragonbot_v03.xml edits take effect immediately
    self.guard = DragonbotCollisionGuard(
        xml_path=_DRAGONBOT_XML,
        floor_clearance_m=self.floor_clearance_mm / 1000.0,
    )
    if self.bridge is None:
      self.bridge = TwinBridgeClient(host="127.0.0.1", port=18765)
    if self.spacemouse is None:
      self.spacemouse = SpaceMouseHIDReader(max_xy_vel=self.sm_max_xy, max_wz_vel=self.sm_max_wz)
    if self.quest3 is None:
      self.quest3 = Quest3HandReceiver(
          transport_mode=self.q3_transport,
          port=self.q3_port,
          target_side=self.q3_side,
          filter_preset=self.q3_filter_preset,
      )
      if self.q3_enabled:
        self.quest3.start()
    if self.webxr is None:
      self.webxr = Quest3WebXRBridge(host="0.0.0.0", port=8766, filter_preset=self.q3_filter_preset)
      self.webxr.start()
    if self.ego_recorder is None:
      self.ego_recorder = EgoTrajectoryRecorder()
    if self.ego_replayer is None:
      self.ego_replayer = EgoTrajectoryReplayer()
    if self.audio is None:
      self.audio = AudioFeedback(enabled=self.audio_enabled)

    # Index target_shoe and Aero Hand finger geoms for live tactile audio/HUD contact sensing
    self._shoe_body_id = mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_BODY, "target_shoe")
    shoe_j = mujoco.mj_name2id(event.model, mujoco.mjtObj.mjOBJ_JOINT, "target_shoe_freejoint")
    self._shoe_qpos_adr = int(event.model.jnt_qposadr[shoe_j]) if shoe_j >= 0 else -1
    self._shoe_dof_adr = int(event.model.jnt_dofadr[shoe_j]) if shoe_j >= 0 else -1
    self._shoe_geom_ids = set()
    self._hand_geom_finger_map = {}
    for g in range(event.model.ngeom):
      bid = int(event.model.geom_bodyid[g])
      bname = event.model.body(bid).name or ""
      if bid == self._shoe_body_id:
        self._shoe_geom_ids.add(g)
      elif bname.startswith("hand_"):
        for digit in ("thumb", "index", "middle", "ring", "pinky", "palm"):
          if digit in bname:
            self._hand_geom_finger_map[g] = digit
            break
    self._q_vel_cmd = np.zeros(6, dtype=np.float64)

    mujoco.mj_resetData(event.model, event.data)
    if self._preserve_pose_on_reload:
      self._preserve_pose_on_reload = False
    else:
      # Start cleanly at YAM zero-joint home + calibrated V0.3 Aero Hand OPEN + head [0, 0]
      self.q_target = YAM_HOME_Q.copy()
      self.q_cmd = YAM_HOME_Q.copy()
      self._q_waypoints = None
      self.hand_sliders_cmd = clamp_hand_sliders(self.hand_sliders)
      self._hand_curr_ema = np.zeros(7, dtype=np.float64)
      self.base_pose_cmd = np.zeros(3, dtype=np.float64)
      self.base_jog_vel = np.zeros(3, dtype=np.float64)
      self.head_pan_tilt_rad = np.array([0.0, 0.0], dtype=np.float64)
      self._q3_wrist_anchor_flu = None
      self._q3_wrist_rot_anchor_flu = None
      self._q3_ee_anchor_base = None
      self._q3_ee_rot_anchor_base = None
      self._q3_unfolding_for_anchor = False
    event.data.qpos[0:3] = self.base_pose_cmd
    event.data.qpos[3:9] = self.q_cmd
    event.data.ctrl[0:3] = self.base_pose_cmd
    event.data.ctrl[3:9] = self.q_cmd
    if self._head_act_ids is not None:
      event.data.ctrl[self._head_act_ids[0]] = float(self.head_pan_tilt_rad[0])
      event.data.ctrl[self._head_act_ids[1]] = float(self.head_pan_tilt_rad[1])
    event.data.ctrl[self._hand_act_ids] = _sliders_to_hand_ctrl(self.hand_sliders_cmd.tolist())
    event.data.qpos[21] = math.radians(10.5)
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
    self.ee_rot_base = r_hand.copy()
    self.ee_rpy_deg = np.array(_hand_rot_to_rpy_deg(r_hand), dtype=np.float64)
    self.ik_pos_err_mm = 0.0
    self.ik_rot_err_deg = 0.0

  def _solve_cartesian_ik(
      self,
      pos_base: np.ndarray,
      rpy_deg: np.ndarray,
      q_seed: np.ndarray,
      *,
      incremental: bool = False,
      rot_des: np.ndarray | None = None,
  ) -> np.ndarray:
    """Singularity-safe, pure-SO(3) damped least-squares 6-DOF IK.

    Accepts ``rot_des`` (3x3 SO(3) rotation matrix) directly so teleoperation tracks
    continuous 360-degree wrist orientations with ZERO Euler gimbal clipping, while
    SVD manipulability-adaptive damping cushions singularities cleanly.
    """
    if self._model is None or self._ik_data is None or self._grasp_site_id < 0:
      return q_seed.copy()
    d = self._ik_data
    d.qpos[:] = 0.0
    q_start = np.clip(q_seed.copy(), YAM_JOINT_LOW, YAM_JOINT_HIGH)
    q = q_start.copy()
    q_mid = 0.5 * (YAM_JOINT_LOW + YAM_JOINT_HIGH)
    r_des = rot_des if rot_des is not None else _rpy_deg_to_hand_rot(rpy_deg)
    jacp = np.zeros((3, self._model.nv))
    jacr = np.zeros((3, self._model.nv))
    pos_err = 0.0
    rot_err = 0.0
    max_iters = 30 if incremental else 90
    step_cap = 0.22 if incremental else 0.18
    w_rot = 0.55
    for _ in range(max_iters):
      d.qpos[3:9] = q
      mujoco.mj_kinematics(self._model, d)
      mujoco.mj_comPos(self._model, d)
      e_pos = pos_base - d.site_xpos[self._grasp_site_id]
      e_rot = _rot_err_vec(d.site_xmat[self._grasp_site_id].reshape(3, 3), r_des)
      pos_err = float(np.linalg.norm(e_pos))
      rot_err = float(np.linalg.norm(e_rot))
      if pos_err < 8.0e-4 and rot_err < 8.0e-3:
        break
      mujoco.mj_jacSite(self._model, d, jacp, jacr, self._grasp_site_id)
      J = np.vstack([jacp[:, 3:9], w_rot * jacr[:, 3:9]])
      err = np.concatenate([e_pos, w_rot * e_rot])

      # Manipulability-adaptive SVD damping (crisp away from singularities, cushioned near J5=0)
      U, S, Vt = np.linalg.svd(J, full_matrices=False)
      s_min = float(S[-1]) if len(S) else 0.0
      lam = 0.012 + 0.075 * max(0.0, 1.0 - s_min / 0.060)
      inv_s = S / (S * S + lam * lam)
      J_pinv = (Vt.T * inv_s[None, :]) @ U.T
      dq_task = J_pinv @ err

      # Gentle posture continuity regularizer (prevents sudden branch flips)
      P_null = np.eye(6) - J_pinv @ J
      dq_null = P_null @ (0.06 * (q_start - q) + 0.015 * (q_mid - q))
      dq = dq_task + dq_null

      nrm = float(np.linalg.norm(dq))
      if nrm > step_cap:
        dq *= step_cap / nrm
      q = np.clip(q + dq, YAM_JOINT_LOW, YAM_JOINT_HIGH)

    # Cap total single-tick displacement in incremental teleop mode (generous for agile 90 Hz tracking)
    if incremental:
      total_diff = q - q_start
      max_d = float(np.max(np.abs(total_diff)))
      if max_d > 0.45:
        q = q_start + total_diff * (0.45 / max_d)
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
    r_w = r_b @ self.ee_rot_base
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
      self.ee_rot_base = _rpy_deg_to_hand_rot(self.ee_rpy_deg)
      q_ik = self._solve_cartesian_ik(
          self.ee_pos_base, self.ee_rpy_deg, self.q_cmd, rot_des=self.ee_rot_base
      )
      self._apply_guarded_arm_target(q_ik)

  def _go_to_arm_preset(self, preset: str, *, status_prefix: str = "") -> None:
    if preset not in ARM_PRESETS:
      return
    self.arm_mode = "joint"
    self._q_waypoints = None
    self._clear_quest3_anchor()
    # Automatically lower floor margin to 5 mm pickup mode when approaching floor shoe!
    if preset in ("shoe_approach", "floor") and self.floor_clearance_mm > 6.0:
      self.floor_clearance_mm = 5.0
      if self.guard is not None:
        self.guard.set_margins(floor_clearance_m=0.005)
    if self.audio is not None:
      self.audio.play("preset")
    q_dest = ARM_PRESETS[preset]
    if status_prefix:
      self.q3_status_msg = status_prefix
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
  def on_apply_preset(self, ev: user_messages.ApplyArmPreset) -> None:
    self._go_to_arm_preset(ev.preset)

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
  def on_set_head_pan_tilt(self, ev: user_messages.SetHeadPanTilt) -> None:
    self.head_pan_tilt_rad = clamp_head_pan_tilt([
        math.radians(float(ev.pan_deg)),
        math.radians(float(ev.tilt_deg)),
    ])

  def _set_hand_live(self, want_live: bool, reason: str = "") -> None:
    if want_live == self.q3_drive_hand:
      return
    self.q3_drive_hand = bool(want_live)
    if self.q3_drive_hand:
      # Smooth 0.40 s blend-in so fingers NEVER snap abruptly from open/standby!
      self._q3_hand_ramp_t0 = time.monotonic()
      self._q3_hand_ramp_from = np.asarray(self.hand_sliders_cmd, dtype=np.float64).copy()
      if self.audio is not None:
        self.audio.play("hand_live")
      self.q3_status_msg = f"{reason}Right Hand LIVE (smooth ramp-in)"
    else:
      if self.audio is not None:
        self.audio.play("hand_standby")
      self.q3_status_msg = f"{reason}Right Hand STANDBY (safe to use mouse/kb)"

  @messages.handler
  def on_set_quest3_config(self, ev: user_messages.SetQuest3Config) -> None:
    self.q3_enabled = bool(ev.enabled)
    self.q3_transport = str(ev.transport)
    self.q3_port = int(ev.port)
    self.q3_side = str(ev.side).lower()
    self.audio_enabled = bool(ev.audio_enabled)
    if self.audio is not None:
      self.audio.enabled = self.audio_enabled
    if ev.control_mode in ("split_lr", "right_only"):
      if ev.control_mode != self.q3_control_mode:
        self._clear_quest3_anchor()
      self.q3_control_mode = str(ev.control_mode)
    if ev.clutch_mode in ("left_pinch", "sm_lbtn", "always"):
      if ev.clutch_mode != self.q3_clutch_mode:
        self._clear_quest3_anchor()
      self.q3_clutch_mode = str(ev.clutch_mode)
    if bool(ev.drive_hand) != self.q3_drive_hand:
      self._set_hand_live(bool(ev.drive_hand))
    was_arm = self.q3_drive_arm
    self.q3_drive_arm = bool(ev.drive_arm)
    self.q3_drive_rot = bool(ev.drive_rot)
    if bool(ev.precision_mode) != self.q3_precision_mode:
      self.q3_precision_mode = bool(ev.precision_mode)
      self.q3_arm_scale = float(np.clip(ev.arm_scale, 0.25, 2.50))
    else:
      self.q3_arm_scale = float(np.clip(ev.arm_scale, 0.25, 2.50))
    if ev.filter_preset in FILTER_PRESETS:
      self.q3_filter_preset = str(ev.filter_preset)
    if self.q3_drive_arm and not was_arm:
      self._clear_quest3_anchor()
    elif not self.q3_drive_arm:
      self._clear_quest3_anchor()
    if self.quest3 is not None:
      self.quest3.reconfigure(
          transport_mode=self.q3_transport,
          port=self.q3_port,
          target_side=self.q3_side,
          filter_preset=self.q3_filter_preset,
          enable=self.q3_enabled,
      )
    if self.webxr is not None:
      self.webxr.set_filter_preset(self.q3_filter_preset)
      if self.q3_enabled:
        mode_lbl = "Split L-Arm/R-Hand" if self.q3_control_mode == "split_lr" else "Right-Only"
        prec_lbl = "Fine 0.35x" if self.q3_precision_mode else f"Scale {self.q3_arm_scale:.2f}x"
        self.q3_status_msg = f"{mode_lbl} | {prec_lbl} | 1E={self.q3_filter_preset}"
      else:
        self.q3_status_msg = "Quest 3 listener paused"

  def _clear_quest3_anchor(self) -> None:
    self._q3_wrist_anchor_flu = None
    self._q3_wrist_rot_anchor_flu = None
    self._q3_ee_anchor_base = None
    self._q3_ee_rot_anchor_base = None
    self._q3_unfolding_for_anchor = False
    self.q3_clutch_engaged = False

  def _begin_unfold_to_ready(self) -> None:
    """Safely routes arm from folded home [0..0] to Ready workspace pose before wrist anchoring."""
    q_dest = ARM_PRESETS["ready"]
    self.arm_mode = "joint"
    self._q_waypoints = None
    if self.guard is not None and not self.guard.check_path(self.q_cmd, q_dest).safe:
      unfold_mid = np.array([0.0, 0.55, 0.85, 0.0, 0.0, 0.0], dtype=np.float64)
      if (
          self.guard.check_path(self.q_cmd, unfold_mid).safe
          and self.guard.check_path(unfold_mid, q_dest).safe
      ):
        self._q_waypoints = [q_dest.copy()]
        self._apply_guarded_arm_target(unfold_mid)
        self._q3_unfolding_for_anchor = True
        self.q3_status_msg = "Unfolding arm to Ready before wrist anchor..."
        return
    self._apply_guarded_arm_target(q_dest)
    self._q3_unfolding_for_anchor = True
    self.q3_status_msg = "Moving arm to Ready before wrist anchor..."

  def _anchor_quest3_wrist(self, q3_override: Any = None, xr_override: Any = None) -> None:
    xr = xr_override if xr_override is not None else (self.webxr.get_state() if self.webxr else None)
    q3 = q3_override if q3_override is not None else (self.quest3.get_state() if self.quest3 else None)
    self._sync_ee_from_q(self.q_cmd)
    self._q3_ee_anchor_base = self.ee_pos_base.copy()
    self._q3_ee_rot_anchor_base = self.ee_rot_base.copy()
    self._q3_unfolding_for_anchor = False

    # Prefer physical Left Quest 3 Controller when WebXR multimodal is active!
    if xr is not None and xr.left_ctrl.active and self.q3_control_mode == "split_lr":
      self._q3_yaw_align = (
          compute_horizontal_yaw_align(xr.head_rot_flu)
          if xr.has_head_pose
          else np.eye(3, dtype=np.float64)
      )
      self._q3_wrist_anchor_flu = xr.left_ctrl.pos_flu.copy()
      self._q3_wrist_rot_anchor_flu = xr.left_ctrl.rot_flu.copy()
      self.q3_status_msg = "Anchored LEFT Quest Controller -> current EE (relative)"
      return

    if q3 is None:
      return
    arm_hand = q3.left if self.q3_control_mode == "split_lr" else q3.right
    self._q3_yaw_align = (
        compute_horizontal_yaw_align(q3.head_rot_flu)
        if q3.has_head_pose
        else np.eye(3, dtype=np.float64)
    )
    if arm_hand.active:
      self._q3_wrist_anchor_flu = arm_hand.wrist_pos_flu.copy()
      self._q3_wrist_rot_anchor_flu = arm_hand.wrist_rot_flu.copy()
      self.q3_status_msg = f"Anchored {arm_hand.side.upper()} wrist -> current EE (relative)"
    else:
      self._q3_wrist_anchor_flu = None
      self._q3_wrist_rot_anchor_flu = None
      self.q3_status_msg = f"Waiting for {arm_hand.side.upper()} tracker to anchor"

  @messages.handler
  def on_quest3_action(self, ev: user_messages.Quest3Action) -> None:
    act = ev.action
    if act == "anchor_wrist":
      self._anchor_quest3_wrist()
    elif act == "ready_and_anchor":
      self._clear_quest3_anchor()
      self._begin_unfold_to_ready()
    elif act == "reset_shoe":
      self._shoe_reset_requested = True
      if self.audio is not None:
        self.audio.play("preset")
      self.q3_status_msg = "Practice shoe reset to floor sweet spot"
    elif act == "test_sound":
      if self.audio is not None:
        self.audio.play("grasp_lock", cooldown_s=0.0)
      if self.webxr is not None:
        self.webxr.send_haptic(0.80, 110)
    elif act == "start_record":
      if self.ego_recorder is not None:
        if self.ego_replayer is not None:
          self.ego_replayer.stop()
        path = self.ego_recorder.start(tag="ego_v03")
        if self.audio is not None:
          self.audio.play("rec_start")
        self.q3_status_msg = f"Recording -> {path.name}"
    elif act == "stop_record":
      if self.ego_recorder is not None:
        saved = self.ego_recorder.stop()
        if self.audio is not None:
          self.audio.play("rec_stop")
        if saved is not None:
          self.q3_status_msg = f"Saved {self.ego_recorder.frame_count} frames -> {saved.name}"
    elif act == "replay_latest":
      if self.ego_recorder is not None and self.ego_recorder.recording:
        self.ego_recorder.stop()
      if self.ego_replayer is not None:
        ok, msg = self.ego_replayer.start()
        self.q3_status_msg = msg
    elif act == "stop_replay":
      if self.ego_replayer is not None:
        self.ego_replayer.stop()
        self.q3_status_msg = "Replay stopped"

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

    # 0. Handle one-click practice shoe reset cleanly inside sim thread
    if self._shoe_reset_requested and self._shoe_qpos_adr >= 0 and self._shoe_dof_adr >= 0:
      self._shoe_reset_requested = False
      half = 0.5 * math.radians(DEFAULT_SHOE_YAW_DEG)
      event.data.qpos[self._shoe_qpos_adr : self._shoe_qpos_adr + 7] = [
          DEFAULT_SHOE_XY[0],
          DEFAULT_SHOE_XY[1],
          0.002,
          math.cos(half),
          0.0,
          0.0,
          math.sin(half),
      ]
      event.data.qvel[self._shoe_dof_adr : self._shoe_dof_adr + 6] = 0.0

    # 1. Smooth C1 acceleration-limited proportional arm tracking
    #    (strict 0.40 rad/s when armed on real hardware, agile low-lag 5.5 rad/s in sim)
    armed = bool(telem is not None and telem.armed and not telem.estop)
    if self._q_waypoints and float(np.max(np.abs(self.q_target - self.q_cmd))) < 0.02:
      next_wp = self._q_waypoints.pop(0)
      self._apply_guarded_arm_target(next_wp)
    max_vel = 0.40 if armed else 5.50
    # Critically-damped desired velocity along the collision-checked straight segment
    diff = self.q_target - self.q_cmd
    v_des = np.clip(diff * (6.0 if armed else 28.0), -max_vel, max_vel)
    max_v_des = float(np.max(np.abs(v_des)))
    if max_v_des > max_vel:
      v_des *= max_vel / max_v_des
    max_dv = (4.0 if armed else 65.0) * dt
    self._q_vel_cmd = self._q_vel_cmd + np.clip(v_des - self._q_vel_cmd, -max_dv, max_dv)
    # Snap cleanly when within 1e-4 rad so stationary hold is dead still
    if float(np.max(np.abs(diff))) < 2e-4 and float(np.max(np.abs(self._q_vel_cmd))) < 5e-3:
      self._q_vel_cmd[:] = 0.0
      q_next = self.q_target.copy()
    else:
      q_next = self.q_cmd + self._q_vel_cmd * dt

    if self.guard is not None:
      res = self.guard.check_pose(q_next, head_pan_tilt=self.head_pan_tilt_rad)
      self.collision_safe = res.safe
      self.min_clearance_mm = res.min_clearance_m * 1000.0
      if res.safe:
        self.q_cmd = q_next
        if self.collision_msg != "CLEAR" and float(np.max(np.abs(self.q_target - self.q_cmd))) < 1e-3:
          self.collision_msg = "CLEAR"
      else:
        self.collision_msg = res.violation
        self.q_target = self.q_cmd.copy()
        self._q_vel_cmd[:] = 0.0
        if self._prev_collision_safe and self.audio is not None:
          self.audio.play("boundary")
        if self._prev_collision_safe and self.webxr is not None:
          self.webxr.send_haptic(0.95, 110)
      self._prev_collision_safe = res.safe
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

    # 2b. Quest 3 Multimodal (WebXR Left Controller + Right Hand, OR UDP Hand Streamer) / Ego Replay
    now_mono = time.monotonic()
    q3_state = self.quest3.get_state() if self.quest3 is not None else None
    xr_state = self.webxr.get_state() if self.webxr is not None else None
    has_xr_lc = bool(xr_state is not None and xr_state.left_ctrl.active)
    has_xr_rh = bool(xr_state is not None and xr_state.right_hand.active)
    has_any_stream = bool(has_xr_lc or has_xr_rh or (q3_state is not None and q3_state.active))

    if self.ego_replayer is not None and self.ego_replayer.active:
      self.q3_clutch_engaged = False
      rf = self.ego_replayer.sample()
      if rf is not None:
        sl = rf.get("retargeted_hand_sliders")
        if isinstance(sl, list) and len(sl) == 6:
          self.hand_preset = "ego_replay"
          self.hand_sliders = [
              float(np.clip(sl[0], THUMB_ABD_SLIDER_MIN, THUMB_ABD_SLIDER_MAX)),
              *[float(np.clip(v, 0.0, 1.0)) for v in sl[1:]],
          ]
        if self.q3_drive_arm:
          arm_q = rf.get("sim_arm_q")
          if isinstance(arm_q, list) and len(arm_q) == 6:
            self._apply_guarded_arm_target(np.asarray(arm_q, dtype=np.float64))
    elif has_any_stream:
      # 1) Physical Left Quest 3 Controller discrete buttons (X, Y, Thumbstick Click)
      if has_xr_lc and xr_state is not None:
        lc = xr_state.left_ctrl
        if lc.btn_x and not self._xr_prev_btn_x and (now_mono - self._xr_last_btn_ts) > 0.30:
          self._xr_last_btn_ts = now_mono
          self._set_hand_live(not self.q3_drive_hand, reason="Controller [X]: ")
          if self.webxr is not None:
            self.webxr.send_haptic(0.55, 50)
        if lc.btn_y and not self._xr_prev_btn_y and (now_mono - self._xr_last_btn_ts) > 0.30:
          self._xr_last_btn_ts = now_mono
          # [Y] = One-tap Reset Arm -> natural Ready hover pose (ready to go down!)
          self._go_to_arm_preset(
              "ready",
              status_prefix="Controller [Y]: Reset Arm -> Ready (hover ready to reach down)",
          )
          if self.webxr is not None:
            self.webxr.send_haptic(0.55, 50)
        if lc.btn_stick and not self._xr_prev_btn_stick and (now_mono - self._xr_last_btn_ts) > 0.30:
          self._xr_last_btn_ts = now_mono
          if (now_mono - self._xr_last_stick_click_ts) < 0.55:
            # Double-click Joystick -> Reset Floor Shoe to sweet spot
            self._xr_last_stick_click_ts = 0.0
            self._shoe_reset_requested = True
            if self.audio is not None:
              self.audio.play("preset")
            if self.webxr is not None:
              self.webxr.send_haptic(0.50, 45)
            self.q3_status_msg = "Controller [2x Joystick]: Reset shoe to floor sweet spot"
          else:
            # Single-click Joystick -> Start / Stop Ego Demo Recording
            self._xr_last_stick_click_ts = now_mono
            if self.ego_recorder is not None:
              if self.ego_recorder.recording:
                saved = self.ego_recorder.stop()
                if self.audio is not None:
                  self.audio.play("rec_stop")
                if self.webxr is not None:
                  self.webxr.send_haptic(0.45, 45)
                self.q3_status_msg = f"Controller [Joystick]: Saved {self.ego_recorder.frame_count}f -> {saved.name if saved else ''}"
              else:
                path = self.ego_recorder.start(tag="ego_v03")
                if self.audio is not None:
                  self.audio.play("rec_start")
                if self.webxr is not None:
                  self.webxr.send_haptic(0.65, 65)
                self.q3_status_msg = f"Controller [Joystick]: Recording -> {path.name}"
        self._xr_prev_btn_x = lc.btn_x
        self._xr_prev_btn_y = lc.btn_y
        self._xr_prev_btn_stick = lc.btn_stick
      else:
        self._xr_prev_btn_x = False
        self._xr_prev_btn_y = False
        self._xr_prev_btn_stick = False

      # 2) Bare Left-Hand pinch gestures (fallback when using hand-tracking-streamer without controller)
      l_hand = q3_state.left if q3_state is not None else None
      r_hand_udp = q3_state.right if q3_state is not None else None
      if (not has_xr_lc) and l_hand is not None and l_hand.active:
        l_mid = bool(l_hand.middle_pinched and not l_hand.index_pinched)
        l_ring = bool(l_hand.ring_pinched and not l_hand.index_pinched)
        if l_mid and not self._q3_prev_l_mid_pinch and (now_mono - self._q3_last_mid_toggle_ts) > 0.45:
          self._q3_last_mid_toggle_ts = now_mono
          self._set_hand_live(not self.q3_drive_hand, reason="L-Mid Pinch: ")
        if l_ring and not self._q3_prev_l_ring_pinch and (now_mono - self._q3_last_ring_toggle_ts) > 0.55:
          self._q3_last_ring_toggle_ts = now_mono
          if self.ego_recorder is not None:
            if self.ego_recorder.recording:
              saved = self.ego_recorder.stop()
              if self.audio is not None:
                self.audio.play("rec_stop")
              self.q3_status_msg = f"L-Ring Pinch: Saved {self.ego_recorder.frame_count}f -> {saved.name if saved else ''}"
            else:
              path = self.ego_recorder.start(tag="ego_v03")
              if self.audio is not None:
                self.audio.play("rec_start")
              self.q3_status_msg = f"L-Ring Pinch: Recording -> {path.name}"
        self._q3_prev_l_mid_pinch = l_mid
        self._q3_prev_l_ring_pinch = l_ring
      else:
        self._q3_prev_l_mid_pinch = False
        self._q3_prev_l_ring_pinch = False

      # 3) Right Bare Hand -> Aero Hand fingers (WebXR primary, UDP hand-tracking-streamer fallback)
      r_sliders = None
      if has_xr_rh and xr_state is not None:
        r_sliders = xr_state.right_hand.retargeted_sliders
      elif r_hand_udp is not None and r_hand_udp.active:
        r_sliders = r_hand_udp.retargeted_sliders

      if self.q3_drive_hand and r_sliders is not None:
        self.hand_preset = "quest3"
        raw_sl = np.asarray(r_sliders, dtype=np.float64)
        blend = min(1.0, max(0.0, (now_mono - self._q3_hand_ramp_t0) / 0.40))
        if blend < 1.0:
          blended = (1.0 - blend) * self._q3_hand_ramp_from + blend * raw_sl
          self.hand_sliders = clamp_hand_sliders(blended).tolist()
        else:
          self.hand_sliders = raw_sl.tolist()

      # 4) Arm 6-DOF EE pose + Clutch source:
      #    Priority: Physical Left Quest 3 Controller (GRIP = hold clutch, TRIGGER = ultra-fine 0.25x!)
      arm_pos_flu: np.ndarray | None = None
      arm_rot_flu: np.ndarray | None = None
      clutch_held = False
      eff_scale = self.q3_arm_scale

      if has_xr_lc and xr_state is not None and self.q3_control_mode == "split_lr":
        lc = xr_state.left_ctrl
        arm_pos_flu = lc.pos_flu
        arm_rot_flu = lc.rot_flu
        if self.q3_clutch_mode == "sm_lbtn":
          clutch_held = bool(sm is not None and sm.connected and sm.btn_left)
        elif self.q3_clutch_mode == "always":
          clutch_held = True
        else:
          clutch_held = bool(lc.grip_pressed)
        # Holding Trigger gives instant Fine 0.40x near-object precision!
        if lc.trigger_pressed:
          eff_scale = min(eff_scale, 0.40)
      elif q3_state is not None and q3_state.active:
        arm_hand = q3_state.left if self.q3_control_mode == "split_lr" else q3_state.right
        if arm_hand.active:
          arm_pos_flu = arm_hand.wrist_pos_flu
          arm_rot_flu = arm_hand.wrist_rot_flu
          if self.q3_clutch_mode == "left_pinch":
            clutch_held = bool(q3_state.left.active and q3_state.left.index_pinched)
          elif self.q3_clutch_mode == "sm_lbtn":
            clutch_held = bool(sm is not None and sm.connected and sm.btn_left)
          else:
            clutch_held = True

      total_glitches = (q3_state.glitches_rejected if q3_state else 0) + (
          (xr_state.left_ctrl.glitches_rejected + xr_state.right_hand.glitches_rejected) if xr_state else 0
      )
      if total_glitches > self._q3_prev_glitches:
        self._q3_prev_glitches = total_glitches
        if self.audio is not None and self.q3_clutch_engaged:
          self.audio.play("glitch")

      self.q3_clutch_engaged = bool(self.q3_drive_arm and clutch_held and arm_pos_flu is not None)

      if self.q3_clutch_engaged and arm_pos_flu is not None and arm_rot_flu is not None:
        if not self._q3_prev_clutch:
          if self.audio is not None:
            self.audio.play("clutch_on")
          if self.webxr is not None:
            self.webxr.send_haptic(0.45, 35)
          if (not armed) and float(self.q_cmd[1]) < 0.45 and float(self.q_cmd[2]) < 0.55:
            self._begin_unfold_to_ready()
          else:
            self._anchor_quest3_wrist(q3_state, xr_state)

        if self._q3_unfolding_for_anchor:
          if (not self._q_waypoints) and float(np.max(np.abs(self.q_target - self.q_cmd))) < 0.04:
            self._anchor_quest3_wrist(q3_state, xr_state)
        elif (now_mono - self._q3_last_ik_ts) >= (1.0 / 90.0):
          self._q3_last_ik_ts = now_mono
          if (
              self._q3_wrist_anchor_flu is None
              or self._q3_ee_anchor_base is None
              or self._q3_wrist_rot_anchor_flu is None
              or self._q3_ee_rot_anchor_base is None
          ):
            self._anchor_quest3_wrist(q3_state, xr_state)
          assert self._q3_wrist_anchor_flu is not None
          assert self._q3_ee_anchor_base is not None
          assert self._q3_wrist_rot_anchor_flu is not None
          assert self._q3_ee_rot_anchor_base is not None

          delta_flu = (self._q3_yaw_align @ (arm_pos_flu - self._q3_wrist_anchor_flu)) * eff_scale
          tgt_pos = np.clip(
              self._q3_ee_anchor_base + delta_flu,
              [0.12, -0.58, 0.04],
              [0.82, 0.58, 0.92],
          )
          if self.q3_drive_rot:
            # Pure SO(3) relative orientation tracking — continuous 360 deg with ZERO Euler clipping!
            r_delta_world = arm_rot_flu @ self._q3_wrist_rot_anchor_flu.T
            r_delta_body = self._q3_yaw_align @ r_delta_world @ self._q3_yaw_align.T
            r_des = r_delta_body @ self._q3_ee_rot_anchor_base
          else:
            r_des = self._q3_ee_rot_anchor_base.copy()

          self.arm_mode = "cartesian"
          self.ee_pos_base = tgt_pos
          self.ee_rot_base = r_des
          self.ee_rpy_deg = np.asarray(_hand_rot_to_rpy_deg(r_des), dtype=np.float64)
          q_seed_ik = (
              self.q_target
              if float(np.max(np.abs(self.q_target - self.q_cmd))) < 0.45
              else self.q_cmd
          )
          q_ik = self._solve_cartesian_ik(
              self.ee_pos_base,
              self.ee_rpy_deg,
              q_seed_ik,
              incremental=True,
              rot_des=r_des,
          )
          self._apply_guarded_arm_target(q_ik)
      elif self._q3_prev_clutch:
        if self.audio is not None:
          self.audio.play("clutch_off")
        if self.webxr is not None:
          self.webxr.send_haptic(0.25, 25)
        self._q_waypoints = None
        self._q3_unfolding_for_anchor = False
        self.q_target = self.q_cmd.copy()
        self._q_vel_cmd[:] = 0.0
        self._sync_ee_from_q(self.q_cmd)
        self._q3_wrist_anchor_flu = None
        self._q3_wrist_rot_anchor_flu = None
        self._q3_ee_anchor_base = None
        self._q3_ee_rot_anchor_base = None
        self.q3_status_msg = "Clutch released -> Arm EE holding cleanly (rest left hand)"
      self._q3_prev_clutch = bool(self.q3_clutch_engaged)
    else:
      self.q3_clutch_engaged = False
      if self._q3_prev_clutch:
        if self.audio is not None:
          self.audio.play("clutch_off")
        self.q_target = self.q_cmd.copy()
        self._q_vel_cmd[:] = 0.0
        self._clear_quest3_anchor()
      self._q3_prev_clutch = False

    # 3. Smoothly slew-rate limit Aero Hand sliders (fast 10/s in SIM PREVIEW, safe 1.1/s when ARMED)
    h_target = np.asarray(self.hand_sliders, dtype=np.float64)
    max_h_step = (1.1 if armed else 10.0) * dt
    self.hand_sliders_cmd = self.hand_sliders_cmd + np.clip(
        h_target - self.hand_sliders_cmd, -max_h_step, max_h_step
    )

    # 4. Apply commands to MuJoCo V0.3 actuators
    event.data.ctrl[0:3] = self.base_pose_cmd
    event.data.ctrl[3:9] = self.q_cmd
    if self._head_act_ids is not None:
      event.data.ctrl[self._head_act_ids[0]] = float(self.head_pan_tilt_rad[0])
      event.data.ctrl[self._head_act_ids[1]] = float(self.head_pan_tilt_rad[1])
    event.data.ctrl[self._hand_act_ids] = _sliders_to_hand_ctrl(self.hand_sliders_cmd.tolist())
    self._update_mocap(event.data)

  @messages.handler
  def on_post_step(self, event: messages.PostStepEvent) -> None:
    now = time.monotonic()
    telem = self.bridge.get_telemetry() if self.bridge is not None else None

    # Detect live Aero Hand <-> target_shoe tactile contacts for audio + HUD feedback!
    touching_digits: set[str] = set()
    if self._shoe_geom_ids:
      for c_idx in range(event.data.ncon):
        con = event.data.contact[c_idx]
        g1, g2 = int(con.geom1), int(con.geom2)
        if g1 in self._shoe_geom_ids and g2 in self._hand_geom_finger_map:
          touching_digits.add(self._hand_geom_finger_map[g2])
        elif g2 in self._shoe_geom_ids and g1 in self._hand_geom_finger_map:
          touching_digits.add(self._hand_geom_finger_map[g1])
    finger_hits = len(touching_digits - {"palm"})
    grasp_locked = ("thumb" in touching_digits) and (len(touching_digits - {"thumb", "palm"}) >= 1)
    if grasp_locked and not self._prev_shoe_grasp_locked:
      if self.audio is not None:
        self.audio.play("grasp_lock")
      if self.webxr is not None:
        self.webxr.send_haptic(0.85, 95)
    elif finger_hits > self._prev_shoe_contacts:
      if self.audio is not None:
        self.audio.play("contact")
      if self.webxr is not None:
        self.webxr.send_haptic(0.35, 25)
    self._prev_shoe_contacts = finger_hits
    self._prev_shoe_grasp_locked = grasp_locked
    self.shoe_contact_fingers = finger_hits
    self.shoe_grasp_locked = grasp_locked
    if self._shoe_body_id >= 0:
      self.shoe_height_cm = max(0.0, float(event.data.xpos[self._shoe_body_id][2]) * 100.0)

    # Read coupled 16-DOF Aero Hand joint angles (rad) from MuJoCo for /right/joint_control
    hand_q16 = [float(event.data.qpos[adr]) for adr in self._hand_qpos_adrs]

    # Record Ego cross-embodiment frame at 30 Hz when recording is active
    if (
        self.ego_recorder is not None
        and self.ego_recorder.recording
        and self.quest3 is not None
        and (now - self._q3_last_rec_ts) >= (1.0 / 30.0)
    ):
      q3_rec = self.quest3.get_state()
      if q3_rec.active:
        self._q3_last_rec_ts = now
        self.ego_recorder.record_frame(
            q3=q3_rec,
            sim_arm_q=event.data.qpos[3:9].tolist(),
            sim_hand_q16=hand_q16,
            hand_sliders=list(self.hand_sliders),
            ee_pos_base=self.ee_pos_base.tolist(),
            ee_rpy_deg=self.ee_rpy_deg.tolist(),
            collision_safe=self.collision_safe,
            head_pan_tilt=self.head_pan_tilt_rad.tolist(),
        )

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
    q3 = self.quest3.get_state() if self.quest3 is not None else None
    q3_msg = self.q3_status_msg
    if q3 is not None and q3.last_error:
      q3_msg = f"Err: {q3.last_error}"
    xr = self.webxr.get_state() if self.webxr is not None else None
    lc_vis_pos: list[float] = []
    lc_vis_rot: list[float] = []
    if xr is not None and xr.left_ctrl.active:
      if self._q3_left_vis_origin_flu is None:
        self._q3_left_vis_origin_flu = xr.left_ctrl.pos_flu.copy()
      yaw_al = (
          compute_horizontal_yaw_align(xr.head_rot_flu)
          if xr.has_head_pose
          else self._q3_yaw_align
      )
      bx, by, bth = float(event.data.qpos[0]), float(event.data.qpos[1]), float(event.data.qpos[2])
      r_b = _rz(bth)
      rel_c = np.clip(yaw_al @ (xr.left_ctrl.pos_flu - self._q3_left_vis_origin_flu), [-0.30, -0.30, -0.30], [0.30, 0.30, 0.30])
      c_pos_base = np.array([0.24, 0.42, 0.78], dtype=np.float64) + rel_c * 0.70
      c_pos_world = np.array([bx, by, 0.0], dtype=np.float64) + r_b @ c_pos_base
      c_rot_world = r_b @ (yaw_al @ xr.left_ctrl.rot_flu)
      lc_vis_pos = [round(float(v), 4) for v in c_pos_world]
      lc_vis_rot = [round(float(v), 4) for v in c_rot_world.ravel()]

    # Project Left Hand 21-point skeleton (when bare left hand is used instead of physical controller)
    left_lm_3d: list[list[float]] = []
    if (not lc_vis_pos) and q3 is not None and q3.left.active:
      if self._q3_left_vis_origin_flu is None:
        self._q3_left_vis_origin_flu = q3.left.wrist_pos_flu.copy()
      yaw_al = (
          compute_horizontal_yaw_align(q3.head_rot_flu)
          if q3.has_head_pose
          else self._q3_yaw_align
      )
      bx, by, bth = float(event.data.qpos[0]), float(event.data.qpos[1]), float(event.data.qpos[2])
      r_b = _rz(bth)
      rel_w = yaw_al @ (q3.left.wrist_pos_flu - self._q3_left_vis_origin_flu)
      rel_w = np.clip(rel_w, [-0.28, -0.28, -0.28], [0.28, 0.28, 0.28])
      wrist_vis_base = np.array([0.24, 0.42, 0.78], dtype=np.float64) + rel_w * 0.65
      r_vis_base = yaw_al @ q3.left.wrist_rot_flu
      pts_local = q3.left.landmarks_wrist_local * 1.35
      pts_base = (pts_local @ r_vis_base.T) + wrist_vis_base[None, :]
      pts_world = (pts_base @ r_b.T) + np.array([[bx, by, 0.0]], dtype=np.float64)
      left_lm_3d = [[round(float(c), 4) for c in pt] for pt in pts_world]
    elif not lc_vis_pos:
      self._q3_left_vis_origin_flu = None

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
            robot_version="v03",
            head_pan_tilt_deg=[
                math.degrees(float(self.head_pan_tilt_rad[0])),
                math.degrees(float(self.head_pan_tilt_rad[1])),
            ],
            q3_listening=bool(q3.listening) if q3 else False,
            q3_active=bool(q3.active) if q3 else False,
            q3_left_active=bool(q3.left.active) if q3 else False,
            q3_right_active=bool(q3.right.active) if q3 else False,
            q3_left_hz=float(q3.left.rx_hz) if q3 else 0.0,
            q3_right_hz=float(q3.right.rx_hz) if q3 else 0.0,
            q3_transport=self.q3_transport,
            q3_port=self.q3_port,
            q3_side=self.q3_side,
            q3_host_ip=q3.host_ip if q3 else "127.0.0.1",
            q3_hz=float(q3.rx_hz) if q3 else 0.0,
            q3_frame_count=int(q3.frame_count) if q3 else 0,
            q3_control_mode=self.q3_control_mode,
            q3_clutch_mode=self.q3_clutch_mode,
            q3_clutch_engaged=self.q3_clutch_engaged,
            q3_left_pinch_mm=float(q3.left.pinch_dist_m * 1000.0) if (q3 and q3.left.active) else 100.0,
            q3_left_mid_pinch_mm=float(q3.left.mid_pinch_dist_m * 1000.0) if (q3 and q3.left.active) else 100.0,
            q3_left_ring_pinch_mm=float(q3.left.ring_pinch_dist_m * 1000.0) if (q3 and q3.left.active) else 100.0,
            q3_left_index_pinched=bool(q3.left.index_pinched) if (q3 and q3.left.active) else False,
            q3_left_middle_pinched=bool(q3.left.middle_pinched) if (q3 and q3.left.active) else False,
            q3_left_ring_pinched=bool(q3.left.ring_pinched) if (q3 and q3.left.active) else False,
            q3_left_landmarks_3d=left_lm_3d,
            q3_drive_hand=self.q3_drive_hand,
            q3_drive_arm=self.q3_drive_arm,
            q3_drive_rot=self.q3_drive_rot,
            q3_precision_mode=self.q3_precision_mode,
            q3_arm_scale=self.q3_arm_scale,
            q3_filter_preset=self.q3_filter_preset,
            q3_track_state=q3.track_state if q3 else "WAITING",
            q3_glitches_rejected=int(q3.glitches_rejected) if q3 else 0,
            q3_confidence=float(q3.confidence) if q3 else 0.0,
            q3_pinch_mm=float(q3.pinch_dist_m * 1000.0) if q3 else 100.0,
            q3_has_head=bool(q3.has_head_pose) if q3 else False,
            q3_recording=bool(self.ego_recorder.recording) if self.ego_recorder else False,
            q3_rec_frames=int(self.ego_recorder.frame_count) if self.ego_recorder else 0,
            q3_rec_path=Path(self.ego_recorder.active_path).name if (self.ego_recorder and self.ego_recorder.active_path) else "",
            q3_replaying=bool(self.ego_replayer.active) if self.ego_replayer else False,
            q3_replay_progress=float(self.ego_replayer.progress) if self.ego_replayer else 0.0,
            q3_status_msg=q3_msg,
            audio_enabled=self.audio_enabled,
            shoe_contact_fingers=self.shoe_contact_fingers,
            shoe_grasp_locked=self.shoe_grasp_locked,
            shoe_height_cm=self.shoe_height_cm,
            xr_server_running=bool(xr.server_running) if xr else False,
            xr_connected=bool(xr.client_connected) if xr else False,
            xr_left_ctrl_active=bool(xr.left_ctrl.active) if xr else False,
            xr_left_ctrl_hz=float(xr.left_ctrl.rx_hz) if xr else 0.0,
            xr_right_hand_active=bool(xr.right_hand.active) if xr else False,
            xr_right_hand_hz=float(xr.right_hand.rx_hz) if xr else 0.0,
            xr_lc_grip_val=float(xr.left_ctrl.grip_val) if xr else 0.0,
            xr_lc_grip=bool(xr.left_ctrl.grip_pressed) if xr else False,
            xr_lc_trigger_val=float(xr.left_ctrl.trigger_val) if xr else 0.0,
            xr_lc_trigger=bool(xr.left_ctrl.trigger_pressed) if xr else False,
            xr_lc_btn_x=bool(xr.left_ctrl.btn_x) if xr else False,
            xr_lc_btn_y=bool(xr.left_ctrl.btn_y) if xr else False,
            xr_lc_btn_stick=bool(xr.left_ctrl.btn_stick) if xr else False,
            xr_lc_stick_xy=[float(xr.left_ctrl.stick_x), float(xr.left_ctrl.stick_y)] if xr else [0.0, 0.0],
            xr_lc_vis_pos=lc_vis_pos,
            xr_lc_vis_rot=lc_vis_rot,
        )
    )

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
import shutil
import subprocess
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
    sliders_to_hand_q16,
)
from mcap_recorder import TeleopMcapRecorder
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
    # 3 Canonical Stick-Axis Parallel-Gripper Oracle Hover Poses
    # (ALL verified 6/6 SMOOTH across X/Y/Z/Roll/Pitch/Yaw, 0 guard blocks, & coplanar 5-tip floor plane!):
    #   1. Stick +Z Vertical (Standing Bottle):       rpy=[-75, +45, -35] deg (56.1 deg margin)
    #   2. Stick +-Y Lateral (Coplanar 5-Tip Floor):  rpy=[ -5, +36,   0] deg (th-4f +7.7/+1.6mm, 27.1 deg margin)
    #   3. Stick +X Forward (Coplanar 5-Tip Shoe!):   rpy=[+10, +28, -64] deg (th-4f -2.3/-0.5mm, 4f_lvl 4.2mm, 4/4 lift +14.2cm!)
    "pick_bottle":    np.array([0.3885, 2.5451, 1.1743,  0.4460, 0.5915, -0.5693], dtype=np.float64),
    "pick_lateral":   np.array([0.1653, 2.3940, 0.7619,  1.0983, 0.0611, -0.0410], dtype=np.float64),
    "pick_forward":   np.array([0.4187, 2.5463, 1.3398, -0.0403, 1.0665,  1.4868], dtype=np.float64),
    "pick_ready":     np.array([0.4187, 2.5463, 1.3398, -0.0403, 1.0665,  1.4868], dtype=np.float64),
    "shoe_approach":  np.array([0.08, 2.45, 1.15,  0.20, 0.00, 0.0], dtype=np.float64),
    "lift":           np.array([0.08, 1.45, 1.25, -0.25, 0.00, 0.0], dtype=np.float64),
    "shelf_approach": np.array([0.92, 1.80, 1.28,  0.05, 0.00, 0.0], dtype=np.float64),
    "forward":        np.array([0.00, 1.45, 1.25,  0.20, 0.00, 0.0], dtype=np.float64),
    "floor":          np.array([0.00, 2.35, 1.15,  0.45, 0.00, 0.0], dtype=np.float64),
}

# Canonical Stick-Axis Parallel-Gripper Orientation Presets: (roll_deg, pitch_deg, yaw_deg, preset_key, label)
STICK_AXIS_PRESETS: dict[str, tuple[float, float, float, str, str]] = {
    "bottle_z":  (-75.0, 45.0, -35.0, "pick_bottle",  "1. Stick +Z (Standing Bottle)"),
    "lateral_y": ( -5.0, 36.0,   0.0, "pick_lateral", "2. Stick +-Y (Coplanar 5-Tip Lateral)"),
    "forward_x": ( 10.0, 28.0, -64.0, "pick_forward", "3. Stick +X (Coplanar 5-Tip Forward Shoe)"),
}

# Aero Hand slider presets: [thumb_abd, thumb_flex, index, middle, ring, pinky]
# Parallel-Gripper thumb_abd = 0.92 (92 deg, 8 deg below 100 deg upper stop), safely paired
# with dynamic coupled act[1] = (2.5*abd + 12.4931*cmc_flex)/9 <= 34.0 deg (well below ~40 deg stop).
PARALLEL_THUMB_ABD_SLIDER = 0.92
HAND_SLIDER_PRESETS = {
    "open":       [0.105, 0.00, 0.00, 0.00, 0.00, 0.00],
    "pregrasp":   [0.72,  0.00, 0.00, 0.00, 0.00, 0.00],
    "claw_open":  [0.92,  0.00, 0.08, 0.08, 0.08, 0.08],
    "claw_clamp": [0.92,  1.00, 0.90, 0.90, 0.90, 0.90],
    "pinch":      [0.88,  0.72, 0.78, 0.15, 0.10, 0.10],
    "grasp":      [0.88,  0.80, 0.85, 0.85, 0.85, 0.82],
}

HAND_OPEN_CTRL = np.array([0.107446, 0.108143, 0.107442, 0.109290, 0.00, 0.038356, 0.109869])
HAND_CLOSED_CTRL = np.array([0.056, 0.056, 0.056, 0.056, 1.50, 0.0245, 0.076])

# Canonical safe V0.2/V0.3 unfold transit waypoint (avoids wrist_d435_col <-> yam_link2_col near [0..0])
YAM_UNFOLD_Q = np.array([0.0, 0.80, 0.85, 0.0, 0.0, 0.0], dtype=np.float64)

# Hardware-verified safe Aero Hand joint bounds (rad) for /right/joint_control:
# - thumb_cmc_abd in [10.5 deg, 92.0 deg]: off 0 deg lower stop and 8 deg below 100 deg upper stop
# - coupled act[1] = (2.5*abd + 12.4931*cmc_flex)/9 <= 34.0 deg (6+ deg clear of ~40 deg mechanical stop!)
#   -> at 92 deg abd, thumb_cmc_flex is automatically bounded <= 6.08 deg while act[2] (mcp+ip) drives full 170 deg bend!
REAL_THUMB_ABD_MIN_RAD = math.radians(10.5)
REAL_THUMB_ABD_MAX_RAD = math.radians(92.0)
REAL_THUMB_CMC_FLEX_MAX_RAD = math.radians(15.0)
REAL_THUMB_ACT1_MAX_DEG = 34.0
REAL_FINGER_JOINT_MAX_RAD = 1.65


def sanitize_real_hand_q16(q16: list[float]) -> list[float]:
  """Strictly clamps ROS2 /right/joint_control 16-DOF vector with coupled act[1] <= 34 deg safety."""
  safe = [REAL_THUMB_ABD_MIN_RAD] + [0.0] * 15
  if len(q16) != 16:
    return safe
  out: list[float] = []
  abd_deg = 10.5
  for i, raw in enumerate(q16):
    v = float(raw) if math.isfinite(float(raw)) else safe[i]
    if i == 0:
      v = float(np.clip(v, REAL_THUMB_ABD_MIN_RAD, REAL_THUMB_ABD_MAX_RAD))
      abd_deg = math.degrees(v)
    elif i == 1:
      # Exact TetherIA JointsToActuationsModel coupling: act[1] = (2.5*abd + 12.4931*cmc_flex)/9 <= 34.0 deg
      max_cmc_deg = min(
          math.degrees(REAL_THUMB_CMC_FLEX_MAX_RAD),
          max(0.0, (9.0 * REAL_THUMB_ACT1_MAX_DEG - 2.5 * abd_deg) / 12.4931),
      )
      v = float(np.clip(v, 0.0, math.radians(max_cmc_deg)))
    else:
      v = float(np.clip(v, 0.0, REAL_FINGER_JOINT_MAX_RAD))
    out.append(v)
  return out


def _clamp_teleop_hand_sliders(sliders: np.ndarray | list[float]) -> np.ndarray:
  """Clamps teleop sliders allowing parallel-opposed thumb_abd up to 0.92 (92 deg)."""
  s = np.clip(np.asarray(sliders, dtype=np.float64).reshape(6), 0.0, 1.0).copy()
  s[0] = float(np.clip(s[0], THUMB_ABD_SLIDER_MIN, PARALLEL_THUMB_ABD_SLIDER))
  return s


def _sliders_to_safe_real_hand_q16(sliders: np.ndarray | list[float]) -> list[float]:
  """Maps 6 teleop sliders -> 16-DOF ROS2 /right/joint_control (rad) with coupled act[1] <= 34 deg."""
  s = _clamp_teleop_hand_sliders(sliders)
  t_abd = float(s[0]) * 100.0
  t_flx = float(s[1])
  f_idx, f_mid, f_rng, f_pnk = float(s[2]), float(s[3]), float(s[4]), float(s[5])
  max_cmc_deg = min(15.0, max(0.0, (9.0 * REAL_THUMB_ACT1_MAX_DEG - 2.5 * t_abd) / 12.4931))
  deg16 = [
      t_abd,
      t_flx * max_cmc_deg,
      t_flx * 85.0,
      t_flx * 85.0,
      f_idx * 85.0, f_idx * 85.0, f_idx * 85.0,
      f_mid * 85.0, f_mid * 85.0, f_mid * 85.0,
      f_rng * 85.0, f_rng * 85.0, f_rng * 85.0,
      f_pnk * 85.0, f_pnk * 85.0, f_pnk * 85.0,
  ]
  return sanitize_real_hand_q16([math.radians(d) for d in deg16])


def pinch_dist_to_parallel_sliders(
    pinch_dist_m: float,
    open_ref_m: float,
    closed_ref_m: float = 0.028,
) -> tuple[float, list[float]]:
  """Maps normalized Right-Hand Thumb-Index tip distance -> 2-DOF Parallel-Gripper sliders.

  Captures the operator's comfortable open thumb-index span ``open_ref_m`` as ``0.0``
  (standby Claw Open) and pinching together (<= ``closed_ref_m``) as ``1.0`` (firm
  symmetric parallel clamp with 92 deg opposing thumb abduction and act[1] <= 34 deg).
  """
  ref = float(np.clip(open_ref_m, 0.070, 0.160))
  span = max(ref - float(closed_ref_m), 0.035)
  u = float(np.clip((ref - float(pinch_dist_m)) / span, 0.0, 1.0))
  if u < 0.04:
    u = 0.0
  else:
    u = (u - 0.04) / 0.96
  th_abd = float(PARALLEL_THUMB_ABD_SLIDER)  # 0.92 -> 92 deg true parallel opposition (act[1] <= 34 deg)
  # Drive thumb bend all the way to 1.00 (thumb_mcp=85 deg + thumb_ip=85 deg = 170 deg firm opposition,
  # while thumb_cmc_flex is dynamically capped <= 6.08 deg so coupled act[1] <= 34 deg!) and 4-finger paddle 0.08 -> 0.90.
  th_bend = float(np.clip(1.00 * u, 0.0, 1.00))
  f4_bend = float(np.clip(0.08 + 0.82 * u, 0.0, 0.90))
  return u, [th_abd, th_bend, f4_bend, f4_bend, f4_bend, f4_bend]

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
  s = _clamp_teleop_hand_sliders(sliders)
  ctrl = sliders_to_mj_hand_ctrl(s)
  # Preserve parallel-opposed thumb abduction up to 0.92 (92 deg) in MuJoCo twin too!
  ctrl[4] = float(s[0]) * math.radians(100.0)
  return ctrl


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
  # Reduced 2-DOF Parallel-Gripper Pinch Control (DEFAULT!):
  # Captures Thumb-Index tip distance when entering Hand LIVE as 1.0 open unit,
  # then maps pinch closure [0..1] smoothly to (4-finger bend, thumb bend).
  hand_control_mode: str = "pinch_2dof"  # "pinch_2dof" (DEFAULT) | "full_5f"
  _pinch_open_ref_m: float = 0.095
  _pinch_ref_pending: bool = False
  _pinch_curr_m: float = 0.095
  _pinch_closure_01: float = 0.0
  _pinch_prev_clamped: bool = False
  _dry_run_t0: float = -1.0
  dry_run_hold_s: float = 5.0
  _dry_run_phase: str = ""
  _hand_curr_ema: np.ndarray = np.zeros(7, dtype=np.float64)
  _hand_curr_hist: list[np.ndarray] = []
  _hand_latch_clear_grace_until: float = 0.0
  base_pose_cmd: np.ndarray = np.zeros(3, dtype=np.float64)
  base_jog_vel: np.ndarray = np.zeros(3, dtype=np.float64)
  base_active_cmd_vel: np.ndarray = np.zeros(3, dtype=np.float64)
  sm_enabled: bool = True
  sm_require_deadman: bool = True
  sm_max_xy: float = 0.12
  sm_max_wz: float = 0.40
  _prev_sm_btn_right: bool = False

  collision_safe: bool = True
  min_clearance_mm: float = 100.0
  collision_msg: str = "CLEAR"
  floor_clearance_mm: float = 25.0
  finger_floor_clearance_mm: float = 25.0
  show_camera_frustums: bool = True
  _preserve_pose_on_reload: bool = False
  _q_waypoints: list[np.ndarray] | None = None

  # Real-hardware per-subsystem output gates & active damage-prevention guards
  send_arm_real: bool = False      # Default OFF for Stage 2 (Hand-Only); enable explicitly for Stage 3
  send_hand_real: bool = True
  send_base_real: bool = False     # Default OFF (Base locked out for Stages 0-3)
  real_arm_max_vel: float = 0.40   # rad/s responsive safe cap when armed (0.15..0.55)
  safety_guard_alert: str = ""
  _prev_bridge_armed: bool = False
  _arm_diverge_since: float = 0.0
  _last_mj_hand_q16: np.ndarray | None = None

  guard: DragonbotCollisionGuard | None = None
  bridge: TwinBridgeClient | None = None
  spacemouse: SpaceMouseHIDReader | None = None
  quest3: Quest3HandReceiver | None = None
  webxr: Quest3WebXRBridge | None = None
  ego_recorder: EgoTrajectoryRecorder | None = None
  mcap_recorder: TeleopMcapRecorder | None = None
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
  q3_rot_mode: str = "free_6dof"       # "claw_soft3d" | "floor_claw_4dof" | "free_6dof" | "pos_3dof"
  claw_stick_axis: str = "forward_x"   # "forward_x" | "lateral_y" | "bottle_z"
  claw_roll_deg: float = 10.0
  claw_pitch_deg: float = 28.0
  claw_yaw_deg: float = -64.0
  claw_thumb_lock: bool = False
  _q3_roll_anchor_deg: float = 10.0
  _q3_pitch_anchor_deg: float = 28.0
  _q3_yaw_anchor_deg: float = -64.0
  _xr_last_y_tap_ts: float = 0.0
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
  _xr_last_x_tap_ts: float = 0.0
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
        finger_floor_clearance_m=self.finger_floor_clearance_mm / 1000.0,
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
    if self.mcap_recorder is None:
      self.mcap_recorder = TeleopMcapRecorder()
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
    qh = self._last_mj_hand_q16 if q_hand is None else q_hand
    q_safe, res = self.guard.project_safe_target(self.q_cmd, q_des, q_hand=qh)
    self.q_target = q_safe
    self.collision_safe = res.safe
    self.min_clearance_mm = res.min_clearance_m * 1000.0
    self.collision_msg = "CLEAR" if res.safe else res.violation

  def _is_armed_live(self) -> bool:
    if self.bridge is None:
      return False
    telem = self.bridge.get_telemetry()
    return bool(telem.connected and telem.armed and not telem.estop)

  def _engage_real_safe_profile(self, reason: str = "ARMED") -> None:
    """Auto-enforces responsive, safe real-hardware defaults whenever arming."""
    self.q3_drive_hand = False  # Always start Hand in STANDBY when arming!
    self.base_jog_vel[:] = 0.0
    self._clear_quest3_anchor()
    # Default to responsive 1:1 (1.0x) on real hardware (drop 1.5x/2.0x SIM gain to 1.0x;
    # operator can still dial up to 1.5x or hold [TRIGGER] for Fine 0.40x!).
    if self.q3_arm_scale > 1.25:
      self.q3_arm_scale = 1.00
    self.q3_precision_mode = self.q3_arm_scale <= 0.60
    if self.q3_filter_preset == "light":
      self.q3_filter_preset = "balanced"
      if self.quest3 is not None:
        self.quest3.reconfigure(filter_preset="balanced")
      if self.webxr is not None:
        self.webxr.set_filter_preset("balanced")
    if self.floor_clearance_mm < 18.0:
      self.floor_clearance_mm = 20.0
      if self.guard is not None:
        self.guard.set_margins(
            floor_clearance_m=self.floor_clearance_mm / 1000.0,
            finger_floor_clearance_m=self.finger_floor_clearance_mm / 1000.0,
        )
    self.real_arm_max_vel = float(np.clip(self.real_arm_max_vel, 0.15, 0.55))
    arm_gate_txt = "ARM+HAND" if self.send_arm_real else "HAND-ONLY (YAM locked)"
    self.safety_guard_alert = (
        f"{reason} SAFE PROFILE: {arm_gate_txt} | Gain={self.q3_arm_scale:.2f}x | "
        f"1E={self.q3_filter_preset} | Cap={self.real_arm_max_vel:.2f} rad/s | Hand=STANDBY"
    )
    self.q3_status_msg = self.safety_guard_alert

  def _reset_hand_open(self, reason: str = "") -> None:
    """Quick safe Aero Hand reset -> OPEN (thumb_abd=10.5 deg), STANDBY, clears Robot-PC latch."""
    self.q3_drive_hand = False
    self.hand_preset = "open"
    self.hand_sliders = list(HAND_SLIDER_PRESETS["open"])
    self.hand_sliders_cmd = np.asarray(HAND_SLIDER_PRESETS["open"], dtype=np.float64)
    if self.bridge is not None and self.bridge.get_telemetry().connected:
      self.bridge.send_mode("reset_hand")
    if self.audio is not None:
      self.audio.play("hand_standby")
    if self.webxr is not None:
      self.webxr.send_haptic(0.55, 65)
    self.safety_guard_alert = f"{reason}Aero Hand RESET -> OPEN (10.5 deg) & STANDBY"
    self.q3_status_msg = self.safety_guard_alert

  def _enter_pick_ready_claw(self, reason: str = "", stick_mode: str = "forward_x") -> None:
    """Prepares YAM + Aero Hand into one of the 3 Canonical Stick-Axis Parallel-Gripper modes!

    stick_mode:
      - "bottle_z"  : Stick +Z Vertical (standing bottles/cups)
      - "lateral_y" : Stick +-Y Lateral (objects parallel to mobile base front)
      - "forward_x" : Stick +X Forward  (forward-facing objects like the sim shoe — default!)
    """
    armed_now = self._is_armed_live()
    if armed_now and not self.send_arm_real:
      self.safety_guard_alert = "Blocked Pick-Ready: Send Arm Cmd (Real) is OFF (Stage 2 Hand-Only)"
      self.q3_status_msg = self.safety_guard_alert
      if self.audio is not None:
        self.audio.play("boundary")
      return
    r_deg, p_deg, y_deg, preset_key, lbl = STICK_AXIS_PRESETS.get(
        stick_mode, STICK_AXIS_PRESETS["forward_x"]
    )
    self.claw_stick_axis = stick_mode if stick_mode in STICK_AXIS_PRESETS else "forward_x"
    self.q3_rot_mode = "claw_soft3d"
    self.q3_drive_rot = True
    self.claw_roll_deg = r_deg
    self.claw_pitch_deg = p_deg
    self.claw_yaw_deg = y_deg
    self.claw_thumb_lock = True
    # Engage Two-Tier Floor Scoop guard (rigid wrist/D435 >= 20 mm, compliant tips -5 mm)
    self.floor_clearance_mm = 20.0
    self.finger_floor_clearance_mm = -5.0
    if self.guard is not None:
      self.guard.set_margins(floor_clearance_m=0.020, finger_floor_clearance_m=-0.005)
    # Pre-shape Aero Hand into wide 17cm parallel-jaw standby claw (STANDBY until user taps [X])
    self.q3_drive_hand = False
    self.hand_preset = "claw_open"
    self.hand_sliders = list(HAND_SLIDER_PRESETS["claw_open"])
    self._go_to_arm_preset(
        preset_key,
        status_prefix=(
            f"{reason}{lbl} | Soft-3D (XYZ + 1x Yaw + 0.35x Tilt) | R={r_deg:+.0f} P={p_deg:+.0f} Y={y_deg:+.0f}"
        ),
    )
    if self.audio_enabled and shutil.which("say"):
      spoken = {
          "forward_x": "Forward X",
          "lateral_y": "Lateral Y",
          "bottle_z": "Bottle Z",
      }.get(self.claw_stick_axis, "Forward X")
      try:
        subprocess.Popen(["say", "-r", "235", spoken], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
      except Exception:
        pass
    if self.webxr is not None:
      self.webxr.send_haptic(0.65, 70)

  def _cycle_stick_axis(self, reason: str = "") -> None:
    """Cycles cleanly through +X Forward -> +-Y Lateral -> +Z Bottle on a single [Y] tap!"""
    order = ("forward_x", "lateral_y", "bottle_z")
    if self.q3_rot_mode not in ("claw_soft3d", "floor_claw_4dof") or float(self.q_cmd[1]) < 0.50:
      next_mode = "forward_x"
    else:
      idx = order.index(self.claw_stick_axis) if self.claw_stick_axis in order else 0
      next_mode = order[(idx + 1) % len(order)]
    self._enter_pick_ready_claw(reason=reason, stick_mode=next_mode)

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
    armed_now = self._is_armed_live()
    if armed_now and not self.send_arm_real:
      self.safety_guard_alert = "Blocked arm preset: Send Arm Cmd (Real) is OFF (Stage 2 Hand-Only)"
      self.q3_status_msg = self.safety_guard_alert
      if self.audio is not None:
        self.audio.play("boundary")
      return
    self.arm_mode = "joint"
    self._q_waypoints = None
    self._clear_quest3_anchor()
    # In SIM PREVIEW only, auto-lower floor margin for low floor presets.
    # On REAL hardware, NEVER lower floor clearance automatically!
    if (not armed_now) and preset in ("shoe_approach", "floor") and self.floor_clearance_mm > 6.0:
      self.floor_clearance_mm = 5.0
      if self.guard is not None:
        self.guard.set_margins(floor_clearance_m=0.005)
    if self.audio is not None:
      self.audio.play("preset")
    q_dest = ARM_PRESETS[preset]
    if status_prefix:
      self.q3_status_msg = status_prefix
    # Mandatory unfold transit when moving between folded home [0..0] and elevated poses,
    # or whenever straight-line interpolation fails CollisionGuard.
    near_home_src = float(self.q_cmd[1]) < 0.50 and float(self.q_cmd[2]) < 0.60
    near_home_dst = float(q_dest[1]) < 0.50 and float(q_dest[2]) < 0.60
    need_unfold = (near_home_src != near_home_dst) or (
        self.guard is not None and not self.guard.check_path(self.q_cmd, q_dest, q_hand=self._last_mj_hand_q16).safe
    )
    if self.guard is not None and need_unfold:
      for unfold_mid in (
          YAM_UNFOLD_Q.copy(),
          np.array([float(q_dest[0]), 0.80, 0.85, 0.0, 0.0, 0.0], dtype=np.float64),
          np.array([float(q_dest[0]), 0.55, 0.85, 0.0, 0.0, 0.0], dtype=np.float64),
      ):
        if (
            self.guard.check_path(self.q_cmd, unfold_mid, q_hand=self._last_mj_hand_q16).safe
            and self.guard.check_path(unfold_mid, q_dest, q_hand=self._last_mj_hand_q16).safe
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

  def _apply_pinch_u_sliders(self, u: float) -> None:
    """Apply exact 2-DOF Parallel-Gripper bend u in [0, 1] directly to hand_sliders."""
    u_c = float(np.clip(u, 0.0, 1.0))
    self._pinch_closure_01 = u_c
    th_bend = float(np.clip(1.00 * u_c, 0.0, 1.00))
    f4_bend = float(np.clip(0.08 + 0.82 * u_c, 0.0, 0.90))
    self.hand_preset = "pinch_2dof"
    self.hand_sliders = _clamp_teleop_hand_sliders([
        PARALLEL_THUMB_ABD_SLIDER, th_bend, f4_bend, f4_bend, f4_bend, f4_bend
    ]).tolist()

  @messages.handler
  def on_set_hand_preset(self, ev: user_messages.SetHandPreset) -> None:
    self._dry_run_t0 = -1.0
    if ev.preset in HAND_SLIDER_PRESETS:
      self.hand_preset = ev.preset
      self.hand_sliders = list(HAND_SLIDER_PRESETS[ev.preset])

  @messages.handler
  def on_set_hand_sliders(self, ev: user_messages.SetHandSliders) -> None:
    self._dry_run_t0 = -1.0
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
    # Two-tier floor guard: rigid wrist/D435/palm stay >= 15 mm while compliant
    # spring-backed fingers can descend to -8..0 mm in Floor Scoop mode!
    self.floor_clearance_mm = float(np.clip(ev.clearance_mm, 15.0, 100.0))
    self.finger_floor_clearance_mm = float(np.clip(ev.finger_clearance_mm, -8.0, 100.0))
    if self.guard is not None:
      self.guard.set_margins(
          floor_clearance_m=self.floor_clearance_mm / 1000.0,
          finger_floor_clearance_m=self.finger_floor_clearance_mm / 1000.0,
      )
      self._apply_guarded_arm_target(self.q_target)

  @messages.handler
  def on_set_head_pan_tilt(self, ev: user_messages.SetHeadPanTilt) -> None:
    self.head_pan_tilt_rad = clamp_head_pan_tilt([
        math.radians(float(ev.pan_deg)),
        math.radians(float(ev.tilt_deg)),
    ])

  def _get_live_right_pinch_m(self) -> float | None:
    xr = self.webxr.get_state() if self.webxr is not None else None
    if xr is not None and xr.right_hand.active:
      return float(xr.right_hand.pinch_dist_m)
    q3 = self.quest3.get_state() if self.quest3 is not None else None
    if q3 is not None and q3.right.active:
      return float(q3.right.pinch_dist_m)
    return None

  def _set_hand_live(self, want_live: bool, reason: str = "") -> None:
    if want_live == self.q3_drive_hand:
      return
    self.q3_drive_hand = bool(want_live)
    if self.q3_drive_hand:
      self._dry_run_t0 = -1.0
      # If Robot PC had a soft overcurrent latch (and servos are cool < 44 C), auto-clear it
      # so tapping [X] immediately resumes control cleanly instead of getting stuck in STANDBY!
      telem_now = self.bridge.get_telemetry() if self.bridge is not None else None
      max_t_now = max(telem_now.hand_temps_c, default=0.0) if (telem_now and telem_now.hand_temps_c) else 0.0
      if telem_now is not None and telem_now.connected and telem_now.hand_latched:
        if max_t_now < 44.0:
          self.bridge.send_mode("reset_hand")
          self._hand_latch_clear_grace_until = time.monotonic() + 0.60
          self.safety_guard_alert = "Auto-cleared soft hand latch on [X] entry -> 2-DOF Pinch LIVE"
        else:
          self.q3_drive_hand = False
          self.safety_guard_alert = f"Hand still hot ({max_t_now:.1f} C >= 44 C) — wait to cool before [X]!"
          return
      # Smooth 0.30 s blend-in so fingers NEVER snap abruptly from open/standby!
      self._q3_hand_ramp_t0 = time.monotonic()
      self._q3_hand_ramp_from = np.asarray(self.hand_sliders_cmd, dtype=np.float64).copy()
      self._pinch_closure_01 = 0.0
      self._pinch_prev_clamped = False
      # Capture current Right-Hand Thumb-Index span as normalized open unit (1.0 -> 0% closed)!
      d_now = self._get_live_right_pinch_m()
      if d_now is not None and math.isfinite(d_now):
        self._pinch_open_ref_m = float(np.clip(d_now, 0.070, 0.160))
        self._pinch_curr_m = float(d_now)
        self._pinch_ref_pending = False
      else:
        self._pinch_ref_pending = True
      if self.audio is not None:
        self.audio.play("hand_live")
      if self.hand_control_mode == "pinch_2dof":
        self.q3_status_msg = (
            f"{reason}2-DOF Parallel Gripper LIVE (open ref={self._pinch_open_ref_m*1000:.0f}mm — pinch Thumb+Index to close!)"
        )
      else:
        self.q3_status_msg = f"{reason}Right Hand LIVE (smooth ramp-in)"
    else:
      self._pinch_ref_pending = False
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
    if ev.rot_mode in ("claw_soft3d", "floor_claw_4dof", "free_6dof", "pos_3dof"):
      self.q3_rot_mode = str(ev.rot_mode)
      self.q3_drive_rot = self.q3_rot_mode != "pos_3dof"
      if self.q3_rot_mode in ("claw_soft3d", "floor_claw_4dof"):
        self._sync_ee_from_q(self.q_cmd)
        self.claw_roll_deg = float(np.clip(self.ee_rpy_deg[0], -90.0, 45.0))
        self.claw_pitch_deg = float(np.clip(self.ee_rpy_deg[1], 10.0, 65.0))
        self.claw_yaw_deg = float(np.clip(self.ee_rpy_deg[2], -120.0, 120.0))
      self._clear_quest3_anchor()
    else:
      self.q3_drive_rot = bool(ev.drive_rot)
      if not self.q3_drive_rot:
        self.q3_rot_mode = "pos_3dof"
      elif self.q3_rot_mode == "pos_3dof":
        self.q3_rot_mode = "free_6dof"
    claw_angle_changed = False
    if ev.claw_roll_deg > -100.0:
      self.claw_roll_deg = float(np.clip(ev.claw_roll_deg, -90.0, 45.0))
      claw_angle_changed = True
    if ev.claw_pitch_deg > -100.0:
      self.claw_pitch_deg = float(np.clip(ev.claw_pitch_deg, 10.0, 65.0))
      claw_angle_changed = True
    if ev.claw_thumb_lock is not None:
      self.claw_thumb_lock = bool(ev.claw_thumb_lock)
    if ev.hand_control_mode in ("pinch_2dof", "full_5f"):
      self.hand_control_mode = str(ev.hand_control_mode)
      if self.hand_control_mode == "pinch_2dof" and self.q3_drive_hand:
        d_now = self._get_live_right_pinch_m()
        if d_now is not None and math.isfinite(d_now):
          self._pinch_open_ref_m = float(np.clip(d_now, 0.060, 0.160))
          self._pinch_ref_pending = False
        else:
          self._pinch_ref_pending = True
    # Immediately re-orient wrist smoothly in place when user picks a Claw variant/slider!
    if (
        claw_angle_changed
        and self.q3_rot_mode in ("claw_soft3d", "floor_claw_4dof")
        and ((not self._is_armed_live()) or self.send_arm_real)
        and not (self._is_armed_live() and float(self.q_cmd[1]) < 0.45 and float(self.q_cmd[2]) < 0.55)
    ):
      self._sync_ee_from_q(self.q_cmd)
      r_des = _rpy_deg_to_hand_rot(
          np.array([self.claw_roll_deg, self.claw_pitch_deg, self.claw_yaw_deg], dtype=np.float64)
      )
      self.arm_mode = "cartesian"
      self.ee_rot_base = r_des
      self.ee_rpy_deg = np.array([self.claw_roll_deg, self.claw_pitch_deg, self.claw_yaw_deg], dtype=np.float64)
      q_ik = self._solve_cartesian_ik(
          self.ee_pos_base, self.ee_rpy_deg, self.q_cmd, incremental=False, rot_des=r_des
      )
      self._apply_guarded_arm_target(q_ik)
    max_scale = 1.50 if self._is_armed_live() else 2.50
    if bool(ev.precision_mode) != self.q3_precision_mode:
      self.q3_precision_mode = bool(ev.precision_mode)
      self.q3_arm_scale = float(np.clip(ev.arm_scale, 0.25, max_scale))
    else:
      self.q3_arm_scale = float(np.clip(ev.arm_scale, 0.25, max_scale))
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
    in_claw = self.q3_rot_mode in ("claw_soft3d", "floor_claw_4dof")
    self._q3_roll_anchor_deg = float(
        self.claw_roll_deg if in_claw else np.clip(self.ee_rpy_deg[0], -90.0, 45.0)
    )
    self._q3_pitch_anchor_deg = float(
        self.claw_pitch_deg if in_claw else np.clip(self.ee_rpy_deg[1], 10.0, 65.0)
    )
    self._q3_yaw_anchor_deg = float(
        self.claw_yaw_deg if in_claw else np.clip(self.ee_rpy_deg[2], -120.0, 120.0)
    )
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
    elif act == "reset_hand":
      self._dry_run_t0 = -1.0
      self._reset_hand_open(reason="Studio: ")
    elif act == "toggle_dry_run":
      if self._dry_run_t0 >= 0.0:
        self._dry_run_t0 = -1.0
        self._dry_run_phase = ""
        self.q3_status_msg = "Dry-Run 0->1->0 stopped"
      else:
        # Pause Quest 3 bare-hand drive cleanly so dry-run sweep has clean ownership of hand_sliders
        if self.q3_drive_hand:
          self._set_hand_live(False, reason="Dry-Run: ")
        # Auto-clear soft overcurrent latch if cool (< 44 C) so real hand moves immediately!
        telem_now = self.bridge.get_telemetry() if self.bridge is not None else None
        max_t_now = max(telem_now.hand_temps_c, default=0.0) if (telem_now and telem_now.hand_temps_c) else 0.0
        if telem_now is not None and telem_now.connected and telem_now.hand_latched and max_t_now < 44.0:
          self.bridge.send_mode("reset_hand")
          self._hand_latch_clear_grace_until = time.monotonic() + 0.60
        self._dry_run_t0 = time.monotonic()
        self._dry_run_phase = "CLOSING"
        self._apply_pinch_u_sliders(0.0)
        self.q3_status_msg = f"Dry-Run 0->1 (2s) | hold {self.dry_run_hold_s:.0f}s | 1->0 (2s)..."
    elif act == "set_dry_run_hold" and ev.dry_run_hold_s > 0.0:
      self.dry_run_hold_s = float(np.clip(ev.dry_run_hold_s, 1.0, 30.0))
      self.q3_status_msg = f"Dry-Run hold @ 1.0 set to {self.dry_run_hold_s:.0f} s"
    elif act == "set_pinch_u" and ev.pinch_u >= 0.0:
      self._dry_run_t0 = -1.0
      self._dry_run_phase = ""
      if self.q3_drive_hand:
        self._set_hand_live(False, reason="Manual u: ")
      u_val = float(np.clip(ev.pinch_u, 0.0, 1.0))
      self._apply_pinch_u_sliders(u_val)
      self.q3_status_msg = f"Manual 2-DOF Parallel Bend u = {u_val:.2f}"
    elif act == "pick_ready_claw" or act == "pick_stick_forward":
      self._enter_pick_ready_claw(reason="Studio: ", stick_mode="forward_x")
    elif act == "pick_stick_lateral":
      self._enter_pick_ready_claw(reason="Studio: ", stick_mode="lateral_y")
    elif act == "pick_stick_bottle":
      self._enter_pick_ready_claw(reason="Studio: ", stick_mode="bottle_z")
    elif act == "cycle_stick_axis":
      self._cycle_stick_axis(reason="Studio: ")
    elif act == "start_record":
      if self.ego_replayer is not None:
        self.ego_replayer.stop()
      if self.mcap_recorder is not None:
        telem_now = self.bridge.get_telemetry() if self.bridge is not None else None
        path = self.mcap_recorder.start(
            tag="dragonbot_v03",
            metadata={"mode": "real" if (telem_now and telem_now.armed) else "sim"},
        )
        if self.audio is not None:
          self.audio.play("rec_start")
        self.q3_status_msg = f"Recording MCAP -> {path.name}"
    elif act == "stop_record":
      if self.mcap_recorder is not None and self.mcap_recorder.recording:
        saved = self.mcap_recorder.stop()
        if self.audio is not None:
          self.audio.play("rec_stop")
        if saved is not None:
          self.q3_status_msg = f"Saved {self.mcap_recorder.frame_count}f MCAP -> {saved.name}"
      elif self.ego_recorder is not None:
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
  def on_set_real_safety_gates(self, ev: user_messages.SetRealSafetyGates) -> None:
    self.send_hand_real = bool(ev.send_hand_real)
    want_base = bool(ev.send_base_real)
    if want_base and not self.send_base_real:
      # Mandatory Rule-1 safety: force L-Btn Deadman ON & low initial speed (<= 0.12 m/s) on first base enable
      self.sm_require_deadman = True
      self.sm_max_xy = min(self.sm_max_xy, 0.12)
      self.sm_max_wz = min(self.sm_max_wz, 0.40)
      if self.spacemouse is not None:
        self.spacemouse.set_limits(self.sm_max_xy, self.sm_max_wz)
      self.safety_guard_alert = (
          f"Base Real Output ENABLED (L-Btn Deadman ON, cap {self.sm_max_xy:.2f} m/s, {self.sm_max_wz:.2f} rad/s)"
      )
    elif (not want_base) and self.send_base_real:
      self.base_jog_vel[:] = 0.0
      self.safety_guard_alert = "Base Real Output LOCKED OFF"
    self.send_base_real = want_base
    self.real_arm_max_vel = float(np.clip(ev.real_arm_max_vel, 0.15, 0.55))
    want_arm = bool(ev.send_arm_real)
    if want_arm and not self.send_arm_real:
      # Before enabling live YAM arm output, verify Twin matches Real within < 0.08 rad (~4.6 deg)
      telem = self.bridge.get_telemetry() if self.bridge is not None else None
      if telem is not None and telem.connected and telem.yam_q is not None and len(telem.yam_q) == 6:
        q_real = np.clip(np.asarray(telem.yam_q, dtype=np.float64), YAM_JOINT_LOW, YAM_JOINT_HIGH)
        err = float(np.max(np.abs(self.q_cmd - q_real)))
        if telem.armed and err > 0.08:
          self.safety_guard_alert = (
              f"Refused Send Arm Cmd: Twin/Real delta {math.degrees(err):.1f} deg > 4.6 deg. "
              "Click Sync Twin <- Real first!"
          )
          if self.audio is not None:
            self.audio.play("boundary")
          return
        # Snap cleanly to real pose so enabling arm output produces ZERO jump
        self.q_cmd = q_real.copy()
        self.q_target = q_real.copy()
        self._q_vel_cmd[:] = 0.0
        self._sync_ee_from_q(self.q_cmd)
      self.send_arm_real = True
      self._clear_quest3_anchor()
      self.safety_guard_alert = (
          f"Arm Real Output ENABLED (cap {self.real_arm_max_vel:.2f} rad/s, gain {self.q3_arm_scale:.2f}x)"
      )
    elif (not want_arm) and self.send_arm_real:
      self.send_arm_real = False
      self._q_waypoints = None
      self._clear_quest3_anchor()
      self.q_target = self.q_cmd.copy()
      self._q_vel_cmd[:] = 0.0
      self.safety_guard_alert = "Arm Real Output LOCKED OFF (Hand-Only Safe Mode)"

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
        self._q_vel_cmd[:] = 0.0
        self._q_waypoints = None
        self._sync_ee_from_q(self.q_cmd)
        self.safety_guard_alert = "Synced Twin <- Real YAM pose cleanly"
    elif act == "arm":
      if self.collision_safe:
        self._engage_real_safe_profile(reason="ARMING")
        self.bridge.send_mode("arm", sim_arm_q=self.q_cmd.tolist())
    elif act == "disarm":
      self.base_jog_vel[:] = 0.0
      self.q3_drive_hand = False
      self._clear_quest3_anchor()
      self.safety_guard_alert = ""
      self.bridge.send_mode("disarm")
    elif act == "reset_hand":
      self._reset_hand_open(reason="Bridge: ")
    elif act == "park":
      self.base_jog_vel[:] = 0.0
      self.q3_drive_hand = False
      self.hand_preset = "open"
      self.hand_sliders = list(HAND_SLIDER_PRESETS["open"])
      self._clear_quest3_anchor()
      self._apply_guarded_arm_target(YAM_HOME_Q)
      self._sync_ee_from_q(self.q_target)
      self.safety_guard_alert = "SAFE PARK [0..0] sent to Robot PC"
      self.bridge.send_mode("park")
    elif act == "estop":
      self.base_jog_vel[:] = 0.0
      self.q3_drive_hand = False
      self._clear_quest3_anchor()
      self._q_waypoints = None
      self._q_vel_cmd[:] = 0.0
      self.q_target = self.q_cmd.copy()
      self.safety_guard_alert = "E-STOP TRIGGERED — holding pose"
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
    #    (strict real_arm_max_vel <= 0.40 rad/s when armed on real hardware, agile 5.5 rad/s in sim)
    now_step = time.monotonic()
    self._last_mj_hand_q16 = event.data.qpos[9:25].copy()
    armed = bool(telem is not None and telem.connected and telem.armed and not telem.estop)
    if armed and not self._prev_bridge_armed:
      self._engage_real_safe_profile(reason="ARMED")
    self._prev_bridge_armed = armed

    # Real-hardware Stage 2 Hand-Only Lock: keep Twin arm pinned to actual real YAM pose!
    has_fresh_yam = bool(
        telem is not None and telem.yam_q is not None and len(telem.yam_q) == 6 and 0.0 <= telem.yam_age_s < 2.0
    )
    if armed and not self.send_arm_real:
      self._q_waypoints = None
      self._q_vel_cmd[:] = 0.0
      if has_fresh_yam and telem is not None and telem.yam_q is not None:
        q_real = np.clip(np.asarray(telem.yam_q, dtype=np.float64), YAM_JOINT_LOW, YAM_JOINT_HIGH)
        self.q_cmd = q_real.copy()
        self.q_target = q_real.copy()
      else:
        self.q_target = self.q_cmd.copy()
    elif armed and self.send_arm_real and has_fresh_yam and telem is not None and telem.yam_q is not None:
      # Real-arm tracking divergence watchdog (> 0.25 rad sustained > 0.6 s -> freeze to real pose)
      q_real = np.clip(np.asarray(telem.yam_q, dtype=np.float64), YAM_JOINT_LOW, YAM_JOINT_HIGH)
      arm_err = float(np.max(np.abs(self.q_cmd - q_real)))
      if arm_err > 0.25:
        if self._arm_diverge_since <= 0.0:
          self._arm_diverge_since = now_step
        elif (now_step - self._arm_diverge_since) >= 0.60:
          self.q_cmd = q_real.copy()
          self.q_target = q_real.copy()
          self._q_vel_cmd[:] = 0.0
          self._q_waypoints = None
          self._clear_quest3_anchor()
          self._arm_diverge_since = 0.0
          self.safety_guard_alert = (
              f"ARM TRACKING GUARD: Real/Twin diverged {math.degrees(arm_err):.1f} deg -> FROZEN to real pose!"
          )
          self.q3_status_msg = self.safety_guard_alert
          if self.audio is not None:
            self.audio.play("boundary")
          if self.webxr is not None:
            self.webxr.send_haptic(0.95, 140)
      else:
        self._arm_diverge_since = 0.0
    else:
      self._arm_diverge_since = 0.0

    # Real-hardware Aero Hand latch / overtemp (>= 45 C) automatic STANDBY + OPEN guard
    max_hand_temp_live = (
        max(telem.hand_temps_c, default=0.0)
        if (telem is not None and telem.hand_temps_c and 0.0 <= telem.hand_age_s < 2.0)
        else 0.0
    )
    latch_active = bool(
        telem is not None and telem.hand_latched and now_step >= self._hand_latch_clear_grace_until
    )
    if armed and telem is not None and (latch_active or max_hand_temp_live >= 45.0):
      if self.q3_drive_hand or self.hand_preset != "open":
        self.q3_drive_hand = False
        self.hand_preset = "open"
        self.hand_sliders = list(HAND_SLIDER_PRESETS["open"])
        if latch_active:
          self.safety_guard_alert = "HAND OVERCURRENT LATCHED OPEN -> Tap [X] to auto-clear & resume!"
        else:
          self.safety_guard_alert = (
              f"HAND THERMAL GUARD ({max_hand_temp_live:.1f} C >= 45 C) -> Hand forced OPEN & STANDBY!"
          )
        self.q3_status_msg = self.safety_guard_alert
        if self.audio is not None:
          self.audio.play("boundary")
        if self.webxr is not None:
          self.webxr.send_haptic(1.0, 150)

    if self._q_waypoints and float(np.max(np.abs(self.q_target - self.q_cmd))) < 0.02:
      next_wp = self._q_waypoints.pop(0)
      self._apply_guarded_arm_target(next_wp)
    max_vel = float(np.clip(self.real_arm_max_vel, 0.15, 0.55)) if armed else 5.50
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
      res = self.guard.check_pose(
          q_next, q_hand=self._last_mj_hand_q16, head_pan_tilt=self.head_pan_tilt_rad
      )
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
        if lc.btn_x and not self._xr_prev_btn_x and (now_mono - self._xr_last_btn_ts) > 0.18:
          self._xr_last_btn_ts = now_mono
          if (now_mono - self._xr_last_x_tap_ts) < 0.55:
            # Quick double-tap [X] -> Instant Reset Aero Hand -> OPEN + STANDBY + Clear Latch!
            self._xr_last_x_tap_ts = 0.0
            self._reset_hand_open(reason="Controller [2x X]: ")
          else:
            self._xr_last_x_tap_ts = now_mono
            self._set_hand_live(not self.q3_drive_hand, reason="Controller [X]: ")
            if self.webxr is not None:
              self.webxr.send_haptic(0.55, 50)
        if lc.btn_y and not self._xr_prev_btn_y and (now_mono - self._xr_last_btn_ts) > 0.20:
          self._xr_last_btn_ts = now_mono
          if (now_mono - self._xr_last_y_tap_ts) < 0.50:
            # Double-tap [Y] -> Reset Arm to neutral high Ready hover
            self._xr_last_y_tap_ts = 0.0
            self._go_to_arm_preset(
                "ready",
                status_prefix="Controller [2x Y]: Reset Arm -> Ready Hover",
            )
            if self.webxr is not None:
              self.webxr.send_haptic(0.55, 50)
          else:
            # Single-tap [Y] -> Cycle +X Forward -> +-Y Lateral -> +Z Bottle (with voice cue!)
            self._xr_last_y_tap_ts = now_mono
            self._cycle_stick_axis(reason="Controller [Y]: ")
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
            # Single-click Joystick -> Start / Stop MCAP Action+Proprioception Recording!
            self._xr_last_stick_click_ts = now_mono
            if self.mcap_recorder is not None:
              if self.mcap_recorder.recording:
                saved = self.mcap_recorder.stop()
                if self.audio is not None:
                  self.audio.play("rec_stop")
                if self.webxr is not None:
                  self.webxr.send_haptic(0.45, 45)
                self.q3_status_msg = (
                    f"Controller [Joystick]: Saved {self.mcap_recorder.frame_count}f MCAP -> "
                    f"{saved.name if saved else ''}"
                )
              else:
                path = self.mcap_recorder.start(
                    tag="dragonbot_v03",
                    metadata={"mode": "real" if armed else "sim"},
                )
                if self.audio is not None:
                  self.audio.play("rec_start")
                if self.webxr is not None:
                  self.webxr.send_haptic(0.65, 65)
                self.q3_status_msg = f"Controller [Joystick]: Recording MCAP -> {path.name}"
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

      # 3) Right Bare Hand -> Aero Hand fingers
      #    DEFAULT: Reduced 2-DOF Parallel-Gripper Pinch Control (normalized Thumb-Index distance
      #    captured on [X] entry -> symmetric 4-finger paddle + thumb bend with 74 deg thumb_abd!).
      r_sliders = None
      r_pinch_m: float | None = None
      if has_xr_rh and xr_state is not None:
        r_sliders = xr_state.right_hand.retargeted_sliders
        r_pinch_m = float(xr_state.right_hand.pinch_dist_m)
      elif r_hand_udp is not None and r_hand_udp.active:
        r_sliders = r_hand_udp.retargeted_sliders
        r_pinch_m = float(r_hand_udp.pinch_dist_m)

      if r_pinch_m is not None and math.isfinite(r_pinch_m):
        self._pinch_curr_m = r_pinch_m
        if self.q3_drive_hand and self._pinch_ref_pending:
          self._pinch_open_ref_m = float(np.clip(r_pinch_m, 0.060, 0.160))
          self._pinch_ref_pending = False

      if self.q3_drive_hand and (r_pinch_m is not None or r_sliders is not None):
        if self.hand_control_mode == "pinch_2dof" and r_pinch_m is not None:
          self.hand_preset = "pinch_2dof"
          u_raw, _ = pinch_dist_to_parallel_sliders(r_pinch_m, self._pinch_open_ref_m)
          # Snappy low-latency smoothing on normalized pinch closure (responsive back-and-forth!)
          self._pinch_closure_01 = 0.55 * self._pinch_closure_01 + 0.45 * u_raw
          u_s = float(np.clip(self._pinch_closure_01, 0.0, 1.0))
          # Tactile confirmation pulse in Left Controller when crossing full clamp (>= 85%)
          is_clamped = u_s >= 0.85
          if is_clamped and not self._pinch_prev_clamped and self.webxr is not None:
            self.webxr.send_haptic(0.40, 35)
          self._pinch_prev_clamped = is_clamped
          th_bend = float(np.clip(1.00 * u_s, 0.0, 1.00))
          f4_bend = float(np.clip(0.08 + 0.82 * u_s, 0.0, 0.90))
          raw_sl = np.array(
              [PARALLEL_THUMB_ABD_SLIDER, th_bend, f4_bend, f4_bend, f4_bend, f4_bend],
              dtype=np.float64,
          )
        elif r_sliders is not None:
          self.hand_preset = "quest3"
          raw_sl = np.asarray(r_sliders, dtype=np.float64)
          if self.claw_thumb_lock:
            raw_sl[0] = float(np.clip(max(raw_sl[0], PARALLEL_THUMB_ABD_SLIDER), THUMB_ABD_SLIDER_MIN, PARALLEL_THUMB_ABD_SLIDER))
        else:
          raw_sl = None

        if raw_sl is not None:
          blend = min(1.0, max(0.0, (now_mono - self._q3_hand_ramp_t0) / 0.30))
          if blend < 1.0:
            blended = (1.0 - blend) * self._q3_hand_ramp_from + blend * raw_sl
            self.hand_sliders = _clamp_teleop_hand_sliders(blended).tolist()
          else:
            self.hand_sliders = _clamp_teleop_hand_sliders(raw_sl).tolist()

      # 3b) Built-in Dry-Run Bend Sweep:
      #     0.0 -> 1.0 (2.0s), hold at 1.0 for dry_run_hold_s (default 5s; 2/5/10/20s), then 1.0 -> 0.0 (2.0s)
      if self._dry_run_t0 >= 0.0 and not self.q3_drive_hand:
        t_el = now_mono - self._dry_run_t0
        t_close = 2.0
        t_hold = float(np.clip(self.dry_run_hold_s, 1.0, 30.0))
        t_open = 2.0
        if t_el < t_close:
          u_sw = t_el / t_close
          self._dry_run_phase = "CLOSING 0->1"
        elif t_el < (t_close + t_hold):
          u_sw = 1.0
          rem = (t_close + t_hold) - t_el
          self._dry_run_phase = f"HOLD 1.0 ({rem:.1f}s)"
        elif t_el < (t_close + t_hold + t_open):
          u_sw = max(0.0, 1.0 - (t_el - t_close - t_hold) / t_open)
          self._dry_run_phase = "OPENING 1->0"
        else:
          u_sw = 0.0
          self._dry_run_t0 = -1.0
          self._dry_run_phase = ""
          self.q3_status_msg = f"Dry-Run 0->1->0 (hold {t_hold:.0f}s) complete!"
        self._apply_pinch_u_sliders(u_sw)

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

      arm_allowed = (not armed) or self.send_arm_real
      arm_folded_when_armed = armed and float(self.q_cmd[1]) < 0.45 and float(self.q_cmd[2]) < 0.55
      if clutch_held and armed and (not arm_allowed):
        if not self._q3_prev_clutch:
          self.q3_status_msg = "GRIP ignored: Send Arm Cmd (Real) is OFF (Stage 2 Hand-Only)"
          if self.audio is not None:
            self.audio.play("boundary")
      elif clutch_held and arm_folded_when_armed:
        if not self._q3_prev_clutch:
          self.q3_status_msg = "Arm folded at HOME [0..0] — tap [Y] or click Ready to unfold safely first!"
          if self.audio is not None:
            self.audio.play("boundary")
          if self.webxr is not None:
            self.webxr.send_haptic(0.75, 80)

      # Left Thumbstick smooth Yaw + Pitch trim when in Claw Soft-3D / 4-DOF mode!
      stick_yaw_active = False
      if (
          has_xr_lc
          and xr_state is not None
          and self.q3_rot_mode in ("claw_soft3d", "floor_claw_4dof")
          and arm_allowed
          and (not arm_folded_when_armed)
      ):
        sx = float(xr_state.left_ctrl.stick_x)
        sy = float(xr_state.left_ctrl.stick_y)
        if abs(sx) > 0.22:
          # Push Left = CCW (+yaw), Right = CW (-yaw)
          d_yaw = -sx * 55.0 * dt
          self.claw_yaw_deg = float(np.clip(self.claw_yaw_deg + d_yaw, -120.0, 120.0))
          self._q3_yaw_anchor_deg = float(np.clip(self._q3_yaw_anchor_deg + d_yaw, -120.0, 120.0))
          stick_yaw_active = True
        if abs(sy) > 0.22:
          # Push Up = steeper pitch down (+pitch), Down = flatter (-pitch)
          d_pitch = sy * 25.0 * dt
          self.claw_pitch_deg = float(np.clip(self.claw_pitch_deg + d_pitch, 10.0, 65.0))
          self._q3_pitch_anchor_deg = float(np.clip(self._q3_pitch_anchor_deg + d_pitch, 10.0, 65.0))
          stick_yaw_active = True

      self.q3_clutch_engaged = bool(
          self.q3_drive_arm and arm_allowed and (not arm_folded_when_armed)
          and clutch_held and arm_pos_flu is not None
      )

      # Allow pure in-place Yaw / Pitch trim from Thumbstick even when [GRIP] is NOT held!
      if (not self.q3_clutch_engaged) and stick_yaw_active and (now_mono - self._q3_last_ik_ts) >= (1.0 / 60.0):
        self._q3_last_ik_ts = now_mono
        self._sync_ee_from_q(self.q_cmd)
        r_des = _rpy_deg_to_hand_rot(
            np.array([self.claw_roll_deg, self.claw_pitch_deg, self.claw_yaw_deg], dtype=np.float64)
        )
        self.arm_mode = "cartesian"
        self.ee_rot_base = r_des
        self.ee_rpy_deg = np.array([self.claw_roll_deg, self.claw_pitch_deg, self.claw_yaw_deg], dtype=np.float64)
        q_ik = self._solve_cartesian_ik(
            self.ee_pos_base, self.ee_rpy_deg, self.q_cmd, incremental=True, rot_des=r_des
        )
        self._apply_guarded_arm_target(q_ik)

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
          z_floor_clip = 0.015 if self.finger_floor_clearance_mm <= 2.0 else 0.04
          tgt_pos = np.clip(
              self._q3_ee_anchor_base + delta_flu,
              [0.12, -0.58, z_floor_clip],
              [0.82, 0.58, 0.92],
          )
          if self.q3_rot_mode == "claw_soft3d":
            # Soft-3D Parallel-Claw Mode:
            # - 1:1 world-Z Yaw tracks controller twist cleanly (+ thumbstick yaw)
            # - Gentle 0.35x damped Roll & Pitch micro-tuning (clamped +-25 deg from anchor)
            #   lets you smoothly tilt the wrist continuously without ever flopping sideways!
            r_delta_world = arm_rot_flu @ self._q3_wrist_rot_anchor_flu.T
            r_delta_body = self._q3_yaw_align @ r_delta_world @ self._q3_yaw_align.T
            dpitch_deg = math.degrees(math.asin(float(np.clip(-r_delta_body[2, 0], -1.0, 1.0))))
            droll_deg = math.degrees(math.atan2(float(r_delta_body[2, 1]), float(r_delta_body[2, 2])))
            dyaw_deg = math.degrees(math.atan2(float(r_delta_body[1, 0]), float(r_delta_body[0, 0])))
            droll_soft = float(np.clip(droll_deg * 0.35, -25.0, 25.0))
            dpitch_soft = float(np.clip(dpitch_deg * 0.35, -25.0, 25.0))
            self.claw_roll_deg = float(np.clip(self._q3_roll_anchor_deg + droll_soft, -90.0, 45.0))
            self.claw_pitch_deg = float(np.clip(self._q3_pitch_anchor_deg + dpitch_soft, 10.0, 65.0))
            self.claw_yaw_deg = float(np.clip(self._q3_yaw_anchor_deg + dyaw_deg, -120.0, 120.0))
            r_des = _rpy_deg_to_hand_rot(
                np.array([self.claw_roll_deg, self.claw_pitch_deg, self.claw_yaw_deg], dtype=np.float64)
            )
          elif self.q3_rot_mode == "floor_claw_4dof":
            # 4-DOF Lock: Roll & Pitch frozen solid, ONLY world-Z yaw tracks controller twist!
            r_delta_world = arm_rot_flu @ self._q3_wrist_rot_anchor_flu.T
            r_delta_body = self._q3_yaw_align @ r_delta_world @ self._q3_yaw_align.T
            dyaw_deg = math.degrees(math.atan2(float(r_delta_body[1, 0]), float(r_delta_body[0, 0])))
            self.claw_yaw_deg = float(np.clip(self._q3_yaw_anchor_deg + dyaw_deg, -120.0, 120.0))
            r_des = _rpy_deg_to_hand_rot(
                np.array([self.claw_roll_deg, self.claw_pitch_deg, self.claw_yaw_deg], dtype=np.float64)
            )
          elif self.q3_rot_mode == "free_6dof" and self.q3_drive_rot:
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

    # 3. Snappy slew-rate limit + Per-Jaw Current-Compliant Soft-Clamp for Aero Hand!
    #    - Independent Advance-Freeze for Thumb jaw (act[0..2]) vs 4-Finger jaw (act[3..6]):
    #      when the 4 fingers contact first, the THUMB keeps closing firmly until the thumb
    #      itself reaches opposing clamping force! Opening (step < 0) is ALWAYS instantaneous.
    h_target = np.asarray(self.hand_sliders, dtype=np.float64)
    max_h_step = (2.4 if armed else 10.0) * dt
    step = np.clip(h_target - self.hand_sliders_cmd, -max_h_step, max_h_step)
    if (
        armed
        and telem is not None
        and telem.hand_currents_ma is not None
        and len(telem.hand_currents_ma) == 7
        and 0.0 <= telem.hand_age_s < 1.0
    ):
      cur_abs = np.abs(np.asarray(telem.hand_currents_ma, dtype=np.float64))
      self._hand_curr_hist = (self._hand_curr_hist + [cur_abs])[-3:]
      med_cur = np.median(np.stack(self._hand_curr_hist, axis=0), axis=0)
      lim_ma = max(1200.0, float(telem.max_hand_current_ma))
      thumb_med = float(np.max(med_cur[0:3]))
      f4_med = float(np.max(med_cur[3:7]))
      # Thumb jaw soft-clamp (independent of 4 fingers!)
      if thumb_med >= 0.92 * lim_ma:
        step[1] = min(step[1], -0.35 * dt)
      elif thumb_med >= 0.82 * lim_ma:
        step[1] = min(step[1], 0.0)
      # 4-finger paddle jaw soft-clamp (independent of thumb!)
      if f4_med >= 0.92 * lim_ma:
        step[2:6] = np.minimum(step[2:6], -0.35 * dt)
      elif f4_med >= 0.80 * lim_ma:
        step[2:6] = np.minimum(step[2:6], 0.0)
    self.hand_sliders_cmd = np.clip(self.hand_sliders_cmd + step, 0.0, 1.0)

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

    # Build canonical full-stroke 16-DOF Aero Hand joint targets (rad) directly with
    # 92 deg parallel-opposed thumb abduction + strict coupled act[1] <= 34 deg safety!
    safe_hand_q16 = _sliders_to_safe_real_hand_q16(self.hand_sliders_cmd)

    # Record native MCAP (commanded actions + real proprioception + Quest 3 + safety) at 30 Hz
    if (
        self.mcap_recorder is not None
        and self.mcap_recorder.recording
        and (now - self._q3_last_rec_ts) >= (1.0 / 30.0)
    ):
      self._q3_last_rec_ts = now
      ee_quat = np.zeros(4, dtype=np.float64)
      mujoco.mju_mat2Quat(ee_quat, self.ee_rot_base.ravel())
      has_ra = bool(telem is not None and telem.yam_q is not None and 0.0 <= telem.yam_age_s < 2.0)
      ra_q = list(telem.yam_q) if has_ra and telem and telem.yam_q else [0.0] * 6
      ra_err = float(np.max(np.abs(self.q_cmd - np.asarray(ra_q)))) if has_ra else 0.0
      has_rh = bool(telem is not None and telem.hand_currents_ma is not None and 0.0 <= telem.hand_age_s < 2.0)
      xr_rec = self.webxr.get_state() if self.webxr is not None else None
      t_meta: dict[str, Any] = {
          "source": "webxr" if (xr_rec and (xr_rec.left_ctrl.active or xr_rec.right_hand.active)) else "studio",
          "clutch_engaged": bool(self.q3_clutch_engaged),
          "hand_live": bool(self.q3_drive_hand),
          "arm_scale": round(float(self.q3_arm_scale), 3),
          "filter_preset": str(self.q3_filter_preset),
      }
      if xr_rec is not None and xr_rec.left_ctrl.active:
        lc_q = np.zeros(4, dtype=np.float64)
        mujoco.mju_mat2Quat(lc_q, xr_rec.left_ctrl.rot_flu.ravel())
        t_meta["left_ctrl_pos_flu"] = [round(float(v), 5) for v in xr_rec.left_ctrl.pos_flu]
        t_meta["left_ctrl_quat_wxyz"] = [round(float(v), 5) for v in lc_q]
        t_meta["grip"] = bool(xr_rec.left_ctrl.grip_pressed)
        t_meta["trigger"] = bool(xr_rec.left_ctrl.trigger_pressed)
      if xr_rec is not None and xr_rec.right_hand.active:
        t_meta["right_hand_sliders"] = [round(float(v), 4) for v in xr_rec.right_hand.retargeted_sliders]
      self.mcap_recorder.record_step(
          armed=bool(telem and telem.connected and telem.armed and not telem.estop),
          send_arm_real=self.send_arm_real,
          send_hand_real=self.send_hand_real,
          cmd_arm_q=self.q_cmd.tolist(),
          target_arm_q=self.q_target.tolist(),
          cmd_hand_q16=safe_hand_q16,
          hand_sliders=list(self.hand_sliders),
          hand_preset=self.hand_preset,
          ee_pos_base=self.ee_pos_base.tolist(),
          ee_rpy_deg=self.ee_rpy_deg.tolist(),
          ee_quat_wxyz=ee_quat.tolist(),
          real_arm_vel_cap=self.real_arm_max_vel,
          has_real_arm=has_ra,
          real_arm_q=ra_q,
          max_arm_err_rad=ra_err,
          bridge_latency_ms=float(telem.latency_ms) if telem else 0.0,
          has_real_hand=has_rh,
          real_hand_actuations=telem.hand_actuations if (has_rh and telem) else None,
          real_hand_currents_ma=telem.hand_currents_ma if (has_rh and telem) else None,
          real_hand_temps_c=telem.hand_temps_c if (has_rh and telem) else None,
          hand_latched=bool(telem.hand_latched) if telem else False,
          head_pan_tilt_rad=self.head_pan_tilt_rad.tolist(),
          collision_safe=self.collision_safe,
          min_clearance_mm=self.min_clearance_mm,
          rigid_floor_mm=self.floor_clearance_mm,
          finger_floor_mm=self.finger_floor_clearance_mm,
          collision_msg=self.collision_msg,
          teleop_meta=t_meta,
      )

    # Stream to Robot PC at 30 Hz ONLY when armed, collision-safe, and not in E-STOP,
    # strictly respecting per-subsystem real gates (send_arm_real / send_hand_real / send_base_real).
    max_hand_temp_tx = (
        max(telem.hand_temps_c, default=0.0)
        if (telem is not None and telem.hand_temps_c and 0.0 <= telem.hand_age_s < 2.0)
        else 0.0
    )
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
      tx_arm_q = self.q_cmd.tolist() if self.send_arm_real else None
      tx_hand_q = (
          safe_hand_q16
          if (
              self.send_hand_real
              and (not telem.hand_latched or now < self._hand_latch_clear_grace_until)
              and max_hand_temp_tx < 45.0
          )
          else None
      )
      tx_tlim = (
          [float(min(0.85 * max(1200.0, telem.max_hand_current_ma), 2100.0))] * 7
          if tx_hand_q is not None
          else None
      )
      tx_base_vel = self.base_active_cmd_vel.tolist() if self.send_base_real else None
      if tx_arm_q is not None or tx_hand_q is not None or tx_base_vel is not None:
        self.bridge.send_cmd(
            arm_q=tx_arm_q,
            hand_q=tx_hand_q,
            base_vel=tx_base_vel,
            hand_torque_limit_ma=tx_tlim,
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
      thumb_ma = float(np.max(self._hand_curr_ema[0:3]))
      f4_ma = float(np.max(self._hand_curr_ema[3:7]))
    else:
      max_ma = 0.0
      thumb_ma = 0.0
      f4_ma = 0.0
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
            send_arm_real=self.send_arm_real,
            send_hand_real=self.send_hand_real,
            send_base_real=self.send_base_real,
            real_arm_max_vel=self.real_arm_max_vel,
            safety_guard_alert=self.safety_guard_alert,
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
            finger_floor_clearance_mm=self.finger_floor_clearance_mm,
            hand_preset=self.hand_preset,
            hand_sliders=list(self.hand_sliders),
            hand_control_mode=self.hand_control_mode,
            pinch_open_ref_mm=self._pinch_open_ref_m * 1000.0,
            pinch_curr_mm=self._pinch_curr_m * 1000.0,
            pinch_closure_01=self._pinch_closure_01,
            dry_run_active=self._dry_run_t0 >= 0.0,
            dry_run_hold_s=self.dry_run_hold_s,
            dry_run_phase=self._dry_run_phase,
            has_real_hand=has_real_hand,
            hand_max_current_ma=max_ma,
            hand_thumb_current_ma=thumb_ma,
            hand_f4_current_ma=f4_ma,
            hand_max_temp_c=max_temp,
            hand_latched=bool(telem.hand_latched) if telem else False,
            max_hand_current_ma=float(telem.max_hand_current_ma) if telem else 1500.0,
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
            q3_rot_mode=self.q3_rot_mode,
            claw_stick_axis=self.claw_stick_axis,
            claw_roll_deg=self.claw_roll_deg,
            claw_pitch_deg=self.claw_pitch_deg,
            claw_yaw_deg=self.claw_yaw_deg,
            claw_thumb_lock=self.claw_thumb_lock,
            q3_precision_mode=self.q3_precision_mode,
            q3_arm_scale=self.q3_arm_scale,
            q3_filter_preset=self.q3_filter_preset,
            q3_track_state=q3.track_state if q3 else "WAITING",
            q3_glitches_rejected=int(q3.glitches_rejected) if q3 else 0,
            q3_confidence=float(q3.confidence) if q3 else 0.0,
            q3_pinch_mm=float(q3.pinch_dist_m * 1000.0) if q3 else 100.0,
            q3_has_head=bool(q3.has_head_pose) if q3 else False,
            q3_recording=bool(self.mcap_recorder.recording) if self.mcap_recorder else False,
            q3_rec_frames=int(self.mcap_recorder.frame_count) if self.mcap_recorder else 0,
            q3_rec_path=Path(self.mcap_recorder.active_path).name if (self.mcap_recorder and self.mcap_recorder.active_path) else "",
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

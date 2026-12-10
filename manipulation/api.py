"""Unified Plug-and-Play Sim/Real API contract & shared safety/kinematics helpers.

Matches `docs/SIM2REAL_BENCHMARK_SPEC.md` §2 exactly so any `GraspPolicy` runs
identically on `SimDragonbotEnv` (MuJoCo) and `RealDragonbotEnv` (`:18765` + `:18775`).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import Any, Dict, Literal, Optional, Protocol

import mujoco
import numpy as np

from simulation.dragonbot_digital_twin.collision_guard import (
    DragonbotCollisionGuard,
    YAM_HOME_Q,
    YAM_JOINT_HIGH,
    YAM_JOINT_LOW,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
DRAGONBOT_XML = REPO_ROOT / "simulation" / "dragonbot" / "dragonbot.xml"
DRAGONBOT_V03_XML = REPO_ROOT / "simulation" / "dragonbot" / "dragonbot_v03.xml"
EMPTY_SWEEP_JSON = REPO_ROOT / "logs" / "tier0" / "hand_calib" / "hand_sweep_empty_v2.json"
AERO_HAND_CALIB_JSON = REPO_ROOT / "config" / "aero_hand_calib.json"
_CACHED_HAND_CALIB: Optional[dict[str, Any]] = None


def load_aero_hand_calib(json_path: Path = AERO_HAND_CALIB_JSON) -> Optional[dict[str, Any]]:
  """Loads calibrated Aero Hand tendon/spring & hysteresis JSON if present."""
  global _CACHED_HAND_CALIB
  if _CACHED_HAND_CALIB is not None and json_path == AERO_HAND_CALIB_JSON:
    return _CACHED_HAND_CALIB
  if not json_path.exists():
    return None
  data = json.loads(json_path.read_text(encoding="utf-8"))
  if json_path == AERO_HAND_CALIB_JSON:
    _CACHED_HAND_CALIB = data
  return data

RobotVersion = Literal["v02", "v03"]
HeadMode = Literal["fixed_down", "active"]

# DragonBot V0.3 2-DOF SO-101 Pan-Tilt Head limits & presets (dragonbot_v03.xml)
# Note: 2026-12-09 real hand-eye calibration baked the static downward D455 tilt (~53.4 deg)
# directly into `head_cam` at joint_head_pan=0, joint_head_tilt=0, so `HEAD_FIXED_DOWN_RAD` = [0, 0]!
HEAD_PAN_RANGE_RAD: tuple[float, float] = (-1.5708, 1.5708)
HEAD_TILT_RANGE_RAD: tuple[float, float] = (-0.95, 1.1868)
HEAD_NOMINAL_RAD = np.array([0.0, 0.0], dtype=np.float64)
HEAD_FIXED_DOWN_RAD = np.array([0.0, 0.0], dtype=np.float64)
HEAD_PIVOT_IN_BASE = np.array([0.2421, 0.0, 1.4105], dtype=np.float64)
HEAD_MAX_VEL_RAD_S = 2.0
_HEAD_ZERO_CACHE: Optional[tuple[np.ndarray, float, float]] = None


def _get_v03_head_zero_pose() -> tuple[np.ndarray, float, float]:
  """Reads calibrated V0.3 `head_cam` (pos, yaw_rad, pitch_down_rad) at joint_head=[0, 0]."""
  global _HEAD_ZERO_CACHE
  if _HEAD_ZERO_CACHE is None:
    m = mujoco.MjModel.from_xml_path(str(DRAGONBOT_V03_XML))
    T0 = camera_pose_opencv_in_base(m, ARM_POSES["unfold"], "head_cam", head_pan_tilt_rad=np.zeros(2))
    fwd0 = T0[:3, 2]
    yaw0 = math.atan2(float(fwd0[1]), float(fwd0[0]))
    pitch_down0 = math.asin(float(np.clip(-fwd0[2], -1.0, 1.0)))
    _HEAD_ZERO_CACHE = (T0[:3, 3].copy(), float(yaw0), float(pitch_down0))
  return _HEAD_ZERO_CACHE


def get_dragonbot_xml(robot_version: RobotVersion = "v02") -> Path:
  """Returns canonical MJCF path for DragonBot V0.2 or V0.3."""
  if robot_version == "v03":
    return DRAGONBOT_V03_XML
  if robot_version == "v02":
    return DRAGONBOT_XML
  raise ValueError(f"Unknown robot_version={robot_version!r} (expected 'v02' or 'v03')")


def clamp_head_pan_tilt(pan_tilt_rad: np.ndarray | list[float]) -> np.ndarray:
  """Clamps V0.3 [pan, tilt] radians strictly inside STS3215 mechanical limits."""
  arr = np.asarray(pan_tilt_rad, dtype=np.float64).reshape(2).copy()
  arr[0] = float(np.clip(arr[0], HEAD_PAN_RANGE_RAD[0], HEAD_PAN_RANGE_RAD[1]))
  arr[1] = float(np.clip(arr[1], HEAD_TILT_RANGE_RAD[0], HEAD_TILT_RANGE_RAD[1]))
  return arr


def compute_head_pan_tilt_for_target(target_xyz_base: np.ndarray | list[float]) -> np.ndarray:
  """Computes V0.3 `[pan_rad, tilt_rad]` delta aiming `head_cam` at a 3D point in `base_link`."""
  p = np.asarray(target_xyz_base, dtype=np.float64).reshape(3)
  cam_pos0, yaw0, pitch_down0 = _get_v03_head_zero_pose()
  d = p - cam_pos0
  r_xy = max(1e-4, math.hypot(float(d[0]), float(d[1])))
  des_yaw = math.atan2(float(d[1]), float(d[0]))
  des_pitch_down = math.atan2(float(-d[2]), r_xy)
  pan = (des_yaw - yaw0 + math.pi) % (2.0 * math.pi) - math.pi
  tilt = des_pitch_down - pitch_down0
  return clamp_head_pan_tilt(np.array([pan, tilt], dtype=np.float64))


def find_hand_actuator_ids(model: mujoco.MjModel) -> np.ndarray:
  """Resolves the 7 MuJoCo Aero Hand actuator IDs in [idx, mid, rng, pnk, th_abd, th1, th2] order.

  Works identically across V0.2 (nu=16, ids 9..15) and V0.3 (nu=18, ids 11..17).
  """
  suffixes = (
      "index_A_tendon",
      "middle_A_tendon",
      "ring_A_tendon",
      "pinky_A_tendon",
      "thumb_A_cmc_abd",
      "th1_A_tendon",
      "th2_A_tendon",
  )
  ids: list[int] = []
  for suf in suffixes:
    found = -1
    for i in range(model.nu):
      aname = model.actuator(i).name or ""
      if aname.endswith(suf):
        found = i
        break
    if found < 0:
      # Fallback for legacy models without named hand actuators
      return np.arange(9, 16, dtype=np.int32)
    ids.append(found)
  return np.asarray(ids, dtype=np.int32)


def find_head_actuator_ids(model: mujoco.MjModel) -> Optional[tuple[int, int]]:
  """Returns `(act_head_pan_id, act_head_tilt_id)` on V0.3, or `None` on V0.2."""
  pan_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_head_pan")
  tilt_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_head_tilt")
  if pan_id >= 0 and tilt_id >= 0:
    return int(pan_id), int(tilt_id)
  return None


def find_head_qpos_ids(model: mujoco.MjModel) -> Optional[tuple[int, int]]:
  """Returns `(qpos_adr_pan, qpos_adr_tilt)` on V0.3, or `None` on V0.2."""
  j_pan = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "joint_head_pan")
  j_tilt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "joint_head_tilt")
  if j_pan >= 0 and j_tilt >= 0:
    return int(model.jnt_qposadr[j_pan]), int(model.jnt_qposadr[j_tilt])
  return None

# Exact physical Aero Hand 7-actuator telemetry order (verified from AeroHandConstants)
ACTUATOR_NAMES_7: tuple[str, ...] = (
    "thumb_abd",
    "thumb_cmc",
    "thumb_mcp_ip",
    "index",
    "middle",
    "ring",
    "pinky",
)

# Verified mechanical safety clamps (2026-12-07 empty_v2 sweep):
#   - thumb_abd in [10.5 deg, 74.0 deg] (off 0-deg hard stop & keeps act[1] below 40-deg stop)
#   - thumb_cmc_flex <= 15.0 deg (prevents act[1] >1000 mA mechanical stop jam)
THUMB_ABD_MIN_SLIDER = 0.105   # ~10.5 deg
THUMB_ABD_MAX_SLIDER = 0.740   # ~74.0 deg
THUMB_CMC_MAX_DEG = 15.0
FINGER_MAX_DEG = 85.0

HAND_OPEN_SLIDERS = np.array([THUMB_ABD_MIN_SLIDER, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)

# Curated stationary YAM arm poses (rad) — verified with wrist_d435_col CollisionGuard
ARM_POSES: dict[str, np.ndarray] = {
    "home":     np.array([0.00, 0.00, 0.00,  0.00, 0.00, 0.00], dtype=np.float64),
    "unfold":   np.array([0.00, 0.80, 0.85,  0.00, 0.00, 0.00], dtype=np.float64),
    "ready":    np.array([0.00, 0.85, 1.15, -0.30, 0.00, 0.00], dtype=np.float64),
    "obs":      np.array([0.00, 0.65, 1.05,  0.20, 0.00, 0.00], dtype=np.float64),
    "shoe_obs": np.array([0.00, 1.95, 1.65, -0.85, 0.00, 0.00], dtype=np.float64),
}

# Palm-down neutral rotation matrix in base_link frame:
# +X_palm(thumb)=+Y_base, +Y_palm(dorsal)=+Z_base, +Z_palm(fingers)=+X_base
R_PALM_DOWN = np.array(
    [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float64
)


# ---------------------------------------------------------------------------
# Core Data Contracts (`docs/SIM2REAL_BENCHMARK_SPEC.md` §2.1)
# ---------------------------------------------------------------------------


@dataclass
class CameraFrame:
  """Calibrated RGB-D frame matching both MuJoCo Renderer and :18775 camera_client."""

  rgb: np.ndarray                      # (480, 640, 3) uint8 RGB
  depth_m: Optional[np.ndarray]        # (480, 640) float32 meters (0/NaN=invalid); None for base_cam
  K: np.ndarray                        # (3, 3) float64 intrinsics matching current resolution
  T_base_cam: np.ndarray               # (4, 4) float64 camera pose in base_link (OpenCV optical frame: +Z fwd, +X right, +Y down)
  timestamp_s: float


@dataclass
class Observation:
  """Strictly realistic observation available on BOTH Sim and Real DragonBot (NO oracle object state)."""

  timestamp_s: float
  yam_q: np.ndarray                    # (6,) float64 rad (matches dragonbot.xml signs & J4=-5.50 deg)
  yam_dq: np.ndarray                   # (6,) float64 rad/s
  hand_actuations_deg: np.ndarray      # (7,) float64 deg: [thumb_abd, thumb_cmc, thumb_mcp_ip, index, middle, ring, pinky]
  hand_currents_ma: np.ndarray         # (7,) float64 mA (includes return-spring + contact load)
  hand_temps_c: np.ndarray             # (7,) float64 degC
  hand_latched: bool                   # True if Robot-PC/sim overcurrent latch fired
  cameras: Dict[str, CameraFrame]      # Keys: "head_cam", "wrist_cam", "base_cam" (on-demand or streaming)
  base_pose_world: Optional[np.ndarray] = None  # (3,) [x, y, yaw] from Vive :19877 or sim; None when Base OFF
  task_instruction: str = ""           # Natural-language prompt for VLA / semantic selectors
  head_pan_tilt_rad: Optional[np.ndarray] = None  # (2,) [pan, tilt] rad on V0.3; None on V0.2


@dataclass
class Action:
  """Unified command accepted by both SimDragonbotEnv and RealDragonbotEnv."""

  yam_q_target: Optional[np.ndarray] = None       # (6,) rad; rate-limited <= 0.22 rad/s & CollisionGuard-checked
  hand_sliders: Optional[np.ndarray] = None       # (6,) [thumb_abd, thumb_flex, index, middle, ring, pinky] in [0, 1]
  hand_q16: Optional[np.ndarray] = None           # Optional direct 16-DOF rad override (converted via same thumb_cmc <= 15 deg clamp)
  hand_torque_limit_ma: Optional[np.ndarray] = None  # Optional (7,) per-actuator soft current/torque cap (mA) for compliant grasp
  base_vel_local: Optional[np.ndarray] = None     # (3,) [vx, vy, wz] in base frame (MUST be None in stationary sweet-spot mode)
  request_cameras: tuple[str, ...] = ("head_cam", "wrist_cam", "base_cam")  # Allow skipping unused cams for speed
  head_pan_tilt_target: Optional[np.ndarray] = None  # Optional (2,) [pan, tilt] rad target for V0.3 active head


@dataclass
class StepInfo:
  collision_blocked: bool = False
  min_clearance_m: float = 1.0
  hand_net_contact_ma: np.ndarray = field(default_factory=lambda: np.zeros(7, dtype=np.float64))  # |I_meas| - I_empty(act)
  safety_event: Optional[str] = None
  extra: Dict[str, float] = field(default_factory=dict)


class DragonbotManipEnv(Protocol):
  def reset(self, *, task_instruction: str = "") -> Observation: ...
  def step(self, action: Action, duration_s: float = 0.05) -> tuple[Observation, StepInfo]: ...
  def get_observation(self, cameras: tuple[str, ...] = ("head_cam", "wrist_cam", "base_cam")) -> Observation: ...
  def safe_park(self) -> None: ...
  def close(self) -> None: ...


class GraspPolicy(Protocol):
  """Any strategy (heuristic code, visual-servoing FSM, RL, or tiny VLA) implements this."""

  name: str
  def reset(self, task_instruction: str, env_info: Dict[str, Any]) -> None: ...
  def act(self, obs: Observation) -> tuple[Action, Literal["running", "succeeded", "failed"]]: ...


# ---------------------------------------------------------------------------
# Hand Safety Clamp & Synergy Helpers (Enforced in BOTH Sim & Real)
# ---------------------------------------------------------------------------


def clamp_hand_sliders(sliders: np.ndarray | list[float]) -> np.ndarray:
  """Enforces verified Aero Hand mechanical safety bounds on 6-slider vector."""
  s = np.clip(np.asarray(sliders, dtype=np.float64).reshape(6), 0.0, 1.0).copy()
  s[0] = float(np.clip(s[0], THUMB_ABD_MIN_SLIDER, THUMB_ABD_MAX_SLIDER))
  return s


def sliders_to_hand_q16(sliders: np.ndarray | list[float]) -> np.ndarray:
  """Maps [thumb_abd, thumb_flex, index, middle, ring, pinky] -> 16 safe joint radians.

  Strictly enforces:
    - thumb_abd in [10.5 deg, 74.0 deg]
    - thumb_cmc_flex <= 15.0 deg
    - finger mcp/pip/dip & thumb mcp/ip <= 85.0 deg
  """
  s = clamp_hand_sliders(sliders)
  t_abd = float(s[0]) * 100.0
  t_flx = float(s[1])
  f_idx, f_mid, f_rng, f_pnk = float(s[2]), float(s[3]), float(s[4]), float(s[5])

  deg16 = [
      t_abd,
      t_flx * THUMB_CMC_MAX_DEG,
      t_flx * FINGER_MAX_DEG,
      t_flx * FINGER_MAX_DEG,
      f_idx * FINGER_MAX_DEG, f_idx * FINGER_MAX_DEG, f_idx * FINGER_MAX_DEG,
      f_mid * FINGER_MAX_DEG, f_mid * FINGER_MAX_DEG, f_mid * FINGER_MAX_DEG,
      f_rng * FINGER_MAX_DEG, f_rng * FINGER_MAX_DEG, f_rng * FINGER_MAX_DEG,
      f_pnk * FINGER_MAX_DEG, f_pnk * FINGER_MAX_DEG, f_pnk * FINGER_MAX_DEG,
  ]
  return np.deg2rad(np.asarray(deg16, dtype=np.float64))


def clamp_hand_q16(q16: np.ndarray | list[float]) -> np.ndarray:
  """Applies identical hardware mechanical safety clamps to a direct 16-DOF rad vector."""
  q = np.asarray(q16, dtype=np.float64).reshape(16).copy()
  deg = np.rad2deg(q)
  deg[0] = float(np.clip(deg[0], THUMB_ABD_MIN_SLIDER * 100.0, THUMB_ABD_MAX_SLIDER * 100.0))
  deg[1] = float(np.clip(deg[1], 0.0, THUMB_CMC_MAX_DEG))
  deg[2:16] = np.clip(deg[2:16], 0.0, FINGER_MAX_DEG)
  return np.deg2rad(deg)


def hand_q16_to_sliders(q16: np.ndarray | list[float]) -> np.ndarray:
  """Converts a clamped 16-DOF rad command back into equivalent 6 sliders."""
  deg = np.rad2deg(clamp_hand_q16(q16))
  s0 = float(np.clip(deg[0] / 100.0, THUMB_ABD_MIN_SLIDER, THUMB_ABD_MAX_SLIDER))
  s1 = float(np.clip(0.5 * (deg[2] + deg[3]) / FINGER_MAX_DEG, 0.0, 1.0))
  s2 = float(np.clip(np.mean(deg[4:7]) / FINGER_MAX_DEG, 0.0, 1.0))
  s3 = float(np.clip(np.mean(deg[7:10]) / FINGER_MAX_DEG, 0.0, 1.0))
  s4 = float(np.clip(np.mean(deg[10:13]) / FINGER_MAX_DEG, 0.0, 1.0))
  s5 = float(np.clip(np.mean(deg[13:16]) / FINGER_MAX_DEG, 0.0, 1.0))
  return np.array([s0, s1, s2, s3, s4, s5], dtype=np.float64)


def hand_q16_real_to_mj(q16_real: np.ndarray | list[float]) -> np.ndarray:
  """Reorders ROS2 Aero Hand 16-DOF [th(0..3), idx..pnk(4..15)] -> MuJoCo qpos[9:25] [idx..pnk(0..11), th(12..15)]."""
  q = np.asarray(q16_real, dtype=np.float64).reshape(16)
  return np.concatenate([q[4:16], q[0:4]])


def synergy_sliders(name: str, level: float) -> np.ndarray:
  """Returns safe 6 sliders [thumb_abd, thumb_flex, index, middle, ring, pinky]."""
  lv = float(np.clip(level, 0.0, 1.0))
  if name == "open":
    return HAND_OPEN_SLIDERS.copy()
  if name == "pregrasp":
    return np.array([0.72, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
  if name == "power_wrap":
    return np.array([0.72, 0.90 * lv, lv, lv, lv, 0.95 * lv], dtype=np.float64)
  if name == "pinch_collar":
    return np.array([0.74, 0.92 * lv, lv, 0.90 * lv, 0.35 * lv, 0.20 * lv], dtype=np.float64)
  if name == "j_hook":
    # Deep 4-finger curl with moderate opposing thumb for hooking hollow shoe collar
    return np.array([0.65, 0.55 * lv, lv, lv, 0.95 * lv, 0.85 * lv], dtype=np.float64)
  if name == "cradle_scoop":
    # Flat-entry low thumb + strong 4-finger scoop for lying cylinders/shoes
    return np.array([0.72, 0.85 * lv, lv, lv, lv, 0.95 * lv], dtype=np.float64)
  if name == "tripod":
    return np.array([0.74, 0.90 * lv, lv, lv, 0.20 * lv, 0.10 * lv], dtype=np.float64)
  raise ValueError(f"Unknown synergy: {name}")


HAND_OPEN_16 = sliders_to_hand_q16(HAND_OPEN_SLIDERS)


# ---------------------------------------------------------------------------
# Empirical Return-Spring Current Model (Fitted to hand_sweep_empty_v2.json)
# ---------------------------------------------------------------------------


@dataclass
class EmptyCurrentModel:
  """Monotonic piecewise-linear return-spring baseline I_empty(act_deg, dir) per actuator.

  Supports directional tendon-friction hysteresis (`direction="close"` vs `"open"`),
  calibrated 2026-12-10 on DragonBot V0.3 (`config/aero_hand_calib.json`), where opening
  steady-state holding currents drop 3.5-6.8x due to capstan/pulley friction.
  """

  act_knots_deg: list[np.ndarray]
  ma_knots: list[np.ndarray]
  open_to_close_ratio: np.ndarray = field(
      default_factory=lambda: np.array([1.0, 1.0, 0.15, 0.285, 0.216, 0.146, 0.178], dtype=np.float64)
  )

  def predict_empty_ma(
      self,
      actuations_deg: np.ndarray,
      direction: Literal["close", "open"] = "close",
  ) -> np.ndarray:
    act = np.asarray(actuations_deg, dtype=np.float64).reshape(7)
    out = np.zeros(7, dtype=np.float64)
    for i in range(7):
      out[i] = float(np.interp(act[i], self.act_knots_deg[i], self.ma_knots[i]))
    if direction == "open":
      out = out * self.open_to_close_ratio
    return out

  def net_contact_ma(
      self,
      currents_ma: np.ndarray,
      actuations_deg: np.ndarray,
      direction: Literal["close", "open"] = "close",
  ) -> np.ndarray:
    """Returns estimated net contact current max(0, |I_meas| - I_empty(act, dir)) in mA."""
    cur = np.abs(np.asarray(currents_ma, dtype=np.float64).reshape(7))
    empty = self.predict_empty_ma(actuations_deg, direction=direction)
    return np.maximum(0.0, cur - empty)


_CACHED_EMPTY_MODEL: Optional[EmptyCurrentModel] = None


def load_empty_current_model(json_path: Path = EMPTY_SWEEP_JSON) -> EmptyCurrentModel:
  """Fits a monotonic return-spring current lookup directly from `hand_sweep_empty_v2.json`."""
  global _CACHED_EMPTY_MODEL
  if _CACHED_EMPTY_MODEL is not None and json_path == EMPTY_SWEEP_JSON:
    return _CACHED_EMPTY_MODEL

  # Fallback tables derived from hand_sweep_empty_v2.json in case file is absent
  default_knots_x = [
      np.array([0.0, 10.7, 79.5, 82.2]),
      np.array([0.0, 2.8, 21.9, 31.6]),
      np.array([0.0, 2.8, 21.9, 76.4, 99.1, 122.0, 147.5, 158.7, 181.5, 220.0]),
      np.array([0.0, 0.1, 80.0, 107.0, 147.6, 174.6, 201.7, 228.9, 235.0, 270.0]),
      np.array([0.0, 0.1, 80.1, 90.9, 148.0, 194.7, 201.9, 235.2, 270.0]),
      np.array([0.0, 0.0, 26.5, 43.1, 56.7, 79.9, 147.9, 201.5, 235.1, 270.0]),
      np.array([0.0, 0.0, 16.0, 25.8, 34.0, 75.9, 140.3, 191.6, 223.1, 270.0]),
  ]
  default_knots_y = [
      np.array([45.0, 45.0, 45.0, 45.0]),
      np.array([70.0, 70.0, 72.0, 76.0]),
      np.array([5.0, 5.0, 20.0, 314.0, 384.0, 525.0, 579.0, 585.0, 651.0, 780.0]),
      np.array([15.0, 15.0, 361.0, 405.0, 572.0, 761.0, 785.0, 932.0, 1041.0, 1210.0]),
      np.array([10.0, 10.0, 334.0, 357.0, 455.0, 704.0, 720.0, 912.0, 1080.0]),
      np.array([30.0, 30.0, 181.0, 308.0, 356.0, 438.0, 520.0, 899.0, 1032.0, 1210.0]),
      np.array([15.0, 15.0, 77.0, 191.0, 205.0, 420.0, 514.0, 740.0, 1069.0, 1300.0]),
  ]

  if json_path.exists():
    data = json.loads(json_path.read_text(encoding="utf-8"))
    summary = data.get("summary", [])
    # Use clean steady entries (skip transient open/pregrasp return spikes after 90% close)
    xs_all: list[list[float]] = [[] for _ in range(7)]
    ys_all: list[list[float]] = [[] for _ in range(7)]
    for idx_e, e in enumerate(summary):
      # Skip index 6 (pregrasp immediately returning from 90%) and index 10 (open immediately returning from 85%)
      if idx_e in (6, 10):
        continue
      st = e.get("steady", {})
      acts = st.get("mean_act", [])
      mas = st.get("mean_abs_ma", [])
      if len(acts) == 7 and len(mas) == 7:
        for i in range(7):
          xs_all[i].append(float(acts[i]))
          ys_all[i].append(float(mas[i]))

    knots_x: list[np.ndarray] = []
    knots_y: list[np.ndarray] = []
    for i in range(7):
      if i in (0, 1):
        # Thumb abd & cmc (below 33 deg) have flat low baseline ~45-75 mA
        med = float(np.median(ys_all[i])) if ys_all[i] else float(default_knots_y[i][0])
        knots_x.append(np.array([0.0, 100.0], dtype=np.float64))
        knots_y.append(np.array([med, med], dtype=np.float64))
      else:
        pairs = sorted(zip(xs_all[i], ys_all[i]), key=lambda p: p[0])
        # Group near-identical x values (within 4 deg) and enforce monotonicity
        gx: list[float] = [0.0]
        gy: list[float] = [max(5.0, pairs[0][1]) if pairs else 15.0]
        for xv, yv in pairs:
          if xv - gx[-1] < 4.0:
            gy[-1] = 0.5 * (gy[-1] + yv)
          else:
            gx.append(xv)
            gy.append(max(gy[-1], yv))
        # Extrapolate slope gently to 280 deg
        if len(gx) >= 2:
          slope = max(2.5, (gy[-1] - gy[-2]) / max(gx[-1] - gx[-2], 5.0))
          gx.append(280.0)
          gy.append(gy[-1] + slope * (280.0 - gx[-1]))
        knots_x.append(np.asarray(gx, dtype=np.float64))
        knots_y.append(np.asarray(gy, dtype=np.float64))
    hyst_ratios = np.array([1.0, 1.0, 0.15, 0.285, 0.216, 0.146, 0.178], dtype=np.float64)
    hand_cal = load_aero_hand_calib()
    if hand_cal and isinstance(hand_cal.get("hysteresis_open_vs_close"), dict):
      hm = hand_cal["hysteresis_open_vs_close"]
      for idx_h, key_h in [(2, "thumb_mcp_ip"), (3, "index"), (4, "middle"), (5, "ring"), (6, "pinky")]:
        if key_h in hm and "open_to_close_ratio" in hm[key_h]:
          hyst_ratios[idx_h] = max(0.05, float(hm[key_h]["open_to_close_ratio"]))
    model = EmptyCurrentModel(act_knots_deg=knots_x, ma_knots=knots_y, open_to_close_ratio=hyst_ratios)
  else:
    model = EmptyCurrentModel(act_knots_deg=default_knots_x, ma_knots=default_knots_y)

  if json_path == EMPTY_SWEEP_JSON:
    _CACHED_EMPTY_MODEL = model
  return model


# ---------------------------------------------------------------------------
# Shared Kinematics, Camera Extrinsics & Collision-Guarded IK
# ---------------------------------------------------------------------------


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


def camera_pose_opencv_in_base(
    model: mujoco.MjModel,
    yam_q: np.ndarray | list[float],
    cam_name: str,
    data: Optional[mujoco.MjData] = None,
    head_pan_tilt_rad: Optional[np.ndarray | list[float]] = None,
) -> np.ndarray:
  """Returns 4x4 `T_base_cam` in OpenCV optical frame (+X right, +Y down, +Z forward)."""
  d = data if data is not None else mujoco.MjData(model)
  d.qpos[:] = 0.0
  d.qpos[3:9] = np.asarray(yam_q[:6], dtype=np.float64)
  head_q_ids = find_head_qpos_ids(model)
  if head_q_ids is not None:
    pt = clamp_head_pan_tilt(head_pan_tilt_rad) if head_pan_tilt_rad is not None else HEAD_FIXED_DOWN_RAD
    d.qpos[head_q_ids[0]] = pt[0]
    d.qpos[head_q_ids[1]] = pt[1]
  mujoco.mj_kinematics(model, d)
  mujoco.mj_camlight(model, d)
  cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, cam_name)
  if cam_id < 0:
    raise ValueError(f"Camera '{cam_name}' not found in model")
  T = np.eye(4, dtype=np.float64)
  r_mj = d.cam_xmat[cam_id].reshape(3, 3)
  T[:3, :3] = r_mj @ np.diag([1.0, -1.0, -1.0])
  T[:3, 3] = d.cam_xpos[cam_id]
  return T


def hand_target_rot(
    grasp_type: str,
    yaw_deg: float = 0.0,
    pitch_deg: Optional[float] = None,
    roll_deg: Optional[float] = None,
) -> np.ndarray:
  """Constructs desired `hand_grasp_site` rotation matrix in base_link frame."""
  if grasp_type == "side_bottle":
    r_d = 90.0 if roll_deg is None else roll_deg
    p_d = 8.0 if pitch_deg is None else pitch_deg
  elif grasp_type == "top_shoe":
    r_d = 0.0 if roll_deg is None else roll_deg
    p_d = 40.0 if pitch_deg is None else pitch_deg
  elif grasp_type == "collar_shoe":
    r_d = 0.0 if roll_deg is None else roll_deg
    p_d = 68.0 if pitch_deg is None else pitch_deg
  elif grasp_type == "top_down":
    r_d = 0.0 if roll_deg is None else roll_deg
    p_d = 75.0 if pitch_deg is None else pitch_deg
  elif grasp_type == "scoop_low":
    r_d = 0.0 if roll_deg is None else roll_deg
    p_d = 22.0 if pitch_deg is None else pitch_deg
  else:
    r_d = 0.0 if roll_deg is None else roll_deg
    p_d = 25.0 if pitch_deg is None else pitch_deg

  return _rz(math.radians(yaw_deg)) @ _ry(math.radians(p_d)) @ _rx(math.radians(r_d)) @ R_PALM_DOWN


def solve_yam_ik_guarded(
    model: mujoco.MjModel,
    guard: DragonbotCollisionGuard,
    target_pos: np.ndarray,
    target_mat: np.ndarray,
    q_seeds: list[np.ndarray],
    site_name: str = "hand_grasp_site",
    max_iters: int = 180,
    pos_tol: float = 2.0e-3,
    rot_tol: float = 2.5e-2,
    max_abs_j6: Optional[float] = None,
    q_hand: Optional[np.ndarray] = None,
) -> tuple[Optional[np.ndarray], float, float, str]:
  """Multi-seed damped least-squares 6-DOF IK filtered by DragonbotCollisionGuard."""
  site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
  if site_id < 0:
    raise ValueError(f"Site '{site_name}' not found in model")

  d_ik = mujoco.MjData(model)
  jacp = np.zeros((3, model.nv))
  jacr = np.zeros((3, model.nv))
  j_low = guard.j_low.copy()
  j_high = guard.j_high.copy()
  if max_abs_j6 is not None:
    j_low[5] = max(j_low[5], -abs(max_abs_j6))
    j_high[5] = min(j_high[5], abs(max_abs_j6))

  best_q: Optional[np.ndarray] = None
  best_score = np.inf
  best_pe, best_re = np.inf, np.inf
  last_reason = "No IK seed converged"

  for seed in q_seeds:
    q = np.clip(np.asarray(seed, dtype=np.float64).copy(), j_low, j_high)
    pe, re = np.inf, np.inf
    for _ in range(max_iters):
      d_ik.qpos[:] = 0.0
      d_ik.qpos[3:9] = q
      mujoco.mj_kinematics(model, d_ik)
      mujoco.mj_comPos(model, d_ik)
      e_pos = target_pos - d_ik.site_xpos[site_id]
      e_rot = _rot_err_vec(d_ik.site_xmat[site_id].reshape(3, 3), target_mat)
      pe = float(np.linalg.norm(e_pos))
      re = float(np.linalg.norm(e_rot))
      if pe < pos_tol and re < rot_tol:
        break
      mujoco.mj_jacSite(model, d_ik, jacp, jacr, site_id)
      J = np.vstack([jacp[:, 3:9], 0.5 * jacr[:, 3:9]])
      err = np.concatenate([e_pos, 0.5 * e_rot])
      dq = J.T @ np.linalg.solve(J @ J.T + 1.5e-4 * np.eye(6), err)
      nrm = float(np.linalg.norm(dq))
      if nrm > 0.22:
        dq *= 0.22 / nrm
      q = np.clip(q + dq, j_low, j_high)

    chk = guard.check_pose(q, q_hand=q_hand)
    if not chk.safe:
      last_reason = f"IK collided ({pe*1000:.1f}mm, {math.degrees(re):.1f}deg): {chk.violation}"
      continue
    score = pe * 1000.0 + math.degrees(re) * 0.5
    if score < best_score:
      best_score = score
      best_q = q.copy()
      best_pe, best_re = pe, re
      last_reason = "OK"

  return best_q, best_pe, best_re, last_reason


def needs_unfold_transit(q_from: np.ndarray, q_to: np.ndarray) -> bool:
  """Returns True if transition crosses between folded home [0..0] and elevated arm pose."""
  near_home_from = float(np.linalg.norm(q_from[1:3])) < 0.35
  near_home_to = float(np.linalg.norm(q_to[1:3])) < 0.35
  return near_home_from != near_home_to


def plan_unfold_waypoints(q_from: np.ndarray, q_to: np.ndarray) -> list[np.ndarray]:
  """Inserts mandatory `unfold` waypoint whenever moving to/from `home [0..0]`."""
  if needs_unfold_transit(q_from, q_to):
    return [ARM_POSES["unfold"].copy(), np.asarray(q_to, dtype=np.float64).copy()]
  return [np.asarray(q_to, dtype=np.float64).copy()]

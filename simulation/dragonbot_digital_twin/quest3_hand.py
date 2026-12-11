"""Quest 3 dual-hand receiver, low-latency adaptive 1-Euro filter, occlusion guard,
pinch-clutch gesture detector, calibrated DragonBot V0.3 Aero Hand retargeter,
and cross-embodiment Ego episode recorder/replayer.

Directly consumes streams from ``wengmister/hand-tracking-streamer`` via
``hand_tracking_sdk`` (UDP or TCP server) without requiring ROS2 on macOS.

Supports BOTH hands simultaneously:
  - **Left Hand**: 6-DOF wrist pose + 3 reliable pinch gestures (with hysteresis):
      * Index pinch (<32 mm engage / >48 mm release): HOLD-TO-MOVE Arm EE clutch
      * Middle pinch (<30 mm): edge-triggered toggle (Pause/Resume Right Hand tracking)
      * Ring pinch (<30 mm): edge-triggered toggle (Start/Stop Ego Recording)
  - **Right Hand**: 5-finger retargeting to calibrated V0.3 Aero Hand sliders
      (plus 6-DOF wrist pose when switched to Right-Only control mode).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import socket
import sys
import threading
import time
from typing import Any

import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(_REPO_ROOT))

try:
  from manipulation.api import (
      THUMB_ABD_MAX_SLIDER,
      THUMB_ABD_MIN_SLIDER,
      clamp_hand_sliders,
  )
except ImportError:  # pragma: no cover
  THUMB_ABD_MIN_SLIDER = 0.105
  THUMB_ABD_MAX_SLIDER = 0.740

  def clamp_hand_sliders(sliders: Any) -> np.ndarray:
    arr = np.asarray(sliders, dtype=np.float64).reshape(6).copy()
    arr[0] = float(np.clip(arr[0], THUMB_ABD_MIN_SLIDER, THUMB_ABD_MAX_SLIDER))
    arr[1:] = np.clip(arr[1:], 0.0, 1.0)
    return arr

try:
  from hand_tracking_sdk import (
      HandFilter,
      HandFrame,
      HandSide,
      HeadFrame,
      HTSClient,
      HTSClientConfig,
      StreamOutput,
      TransportMode,
      finger_curl_angles,
      pinch_distance,
      unity_left_to_flu_position,
      unity_left_to_flu_rotation_matrix,
  )
  _HAS_HTS = True
except ImportError:  # pragma: no cover
  _HAS_HTS = False


EGO_DEMOS_DIR = _REPO_ROOT / "logs" / "ego_demos"

# Canonical DragonBot V0.3 calibrated Aero Hand thumb abduction slider limits:
# [0.105, 0.740] -> [10.5 deg, 74.0 deg] matching config/aero_hand_calib.json
THUMB_ABD_SLIDER_MIN = float(THUMB_ABD_MIN_SLIDER)
THUMB_ABD_SLIDER_MAX = float(THUMB_ABD_MAX_SLIDER)

_FINGERTIP_INDICES = (4, 8, 12, 16, 20)  # thumb, index, middle, ring, little tips


@dataclass(frozen=True)
class FilterPreset:
  """Low-latency adaptive 1-Euro filter + occlusion guard + deadband tuning preset."""

  name: str
  pos_min_cutoff_hz: float
  pos_beta: float
  rot_min_cutoff_hz: float
  rot_beta: float
  hand_min_cutoff_hz: float
  hand_beta: float
  d_cutoff_hz: float = 1.5
  pos_deadband_m: float = 0.0020
  rot_deadband_deg: float = 1.0
  hand_deadband: float = 0.012
  max_jump_m: float = 0.10
  max_jump_deg: float = 42.0
  max_vel_mps: float = 1.40
  max_rot_dps: float = 340.0
  reacquire_frames: int = 4
  reacquire_ramp_s: float = 0.30


FILTER_PRESETS: dict[str, FilterPreset] = {
    "light": FilterPreset(
        name="light",
        pos_min_cutoff_hz=3.2,
        pos_beta=3.5,
        rot_min_cutoff_hz=3.2,
        rot_beta=2.2,
        hand_min_cutoff_hz=5.5,
        hand_beta=3.0,
        pos_deadband_m=0.0008,
        rot_deadband_deg=0.5,
        hand_deadband=0.006,
        max_jump_m=0.13,
        max_jump_deg=50.0,
    ),
    "balanced": FilterPreset(
        name="balanced",
        pos_min_cutoff_hz=1.8,
        pos_beta=2.6,
        rot_min_cutoff_hz=2.0,
        rot_beta=1.8,
        hand_min_cutoff_hz=3.5,
        hand_beta=2.5,
        pos_deadband_m=0.0020,
        rot_deadband_deg=1.0,
        hand_deadband=0.012,
        max_jump_m=0.10,
        max_jump_deg=42.0,
    ),
    "heavy": FilterPreset(
        name="heavy",
        pos_min_cutoff_hz=0.85,
        pos_beta=1.0,
        rot_min_cutoff_hz=0.95,
        rot_beta=0.75,
        hand_min_cutoff_hz=1.6,
        hand_beta=1.0,
        pos_deadband_m=0.0040,
        rot_deadband_deg=2.0,
        hand_deadband=0.022,
        max_jump_m=0.08,
        max_jump_deg=34.0,
    ),
}


def get_local_lan_ip() -> str:
  """Best-effort local LAN IPv4 address for instructing Quest 3 streamer."""
  try:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(0.2)
    s.connect(("8.8.8.8", 80))
    ip = s.getsockname()[0]
    s.close()
    return ip
  except OSError:
    return "127.0.0.1"


def _rot_mat_to_quat_wxyz(r: np.ndarray) -> np.ndarray:
  """Converts a 3x3 rotation matrix to unit quaternion [w, x, y, z]."""
  tr = float(r[0, 0] + r[1, 1] + r[2, 2])
  if tr > 0.0:
    s = math.sqrt(tr + 1.0) * 2.0
    w = 0.25 * s
    x = (r[2, 1] - r[1, 2]) / s
    y = (r[0, 2] - r[2, 0]) / s
    z = (r[1, 0] - r[0, 1]) / s
  elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
    s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
    w = (r[2, 1] - r[1, 2]) / s
    x = 0.25 * s
    y = (r[0, 1] + r[1, 0]) / s
    z = (r[0, 2] + r[2, 0]) / s
  elif r[1, 1] > r[2, 2]:
    s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
    w = (r[0, 2] - r[2, 0]) / s
    x = (r[0, 1] + r[1, 0]) / s
    y = 0.25 * s
    z = (r[1, 2] + r[2, 1]) / s
  else:
    s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
    w = (r[1, 0] - r[0, 1]) / s
    x = (r[0, 2] + r[2, 0]) / s
    y = (r[1, 2] + r[2, 1]) / s
    z = 0.25 * s
  q = np.array([w, x, y, z], dtype=np.float64)
  n = float(np.linalg.norm(q))
  return q / n if n > 1e-12 else np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)


def _quat_wxyz_to_rot_mat(q: np.ndarray) -> np.ndarray:
  """Converts unit quaternion [w, x, y, z] to a 3x3 rotation matrix."""
  n = float(np.linalg.norm(q))
  if n < 1e-12:
    return np.eye(3, dtype=np.float64)
  w, x, y, z = (q / n).tolist()
  return np.array(
      [
          [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
          [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
          [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
      ],
      dtype=np.float64,
  )


def _quat_geodesic_angle_rad(q0: np.ndarray, q1: np.ndarray) -> float:
  dot = abs(float(np.dot(q0, q1)))
  return 2.0 * math.acos(min(1.0, max(0.0, dot)))


def _quat_slerp(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
  a = float(np.clip(alpha, 0.0, 1.0))
  q1_use = q1 if float(np.dot(q0, q1)) >= 0.0 else -q1
  dot = float(np.clip(np.dot(q0, q1_use), -1.0, 1.0))
  if dot > 0.9995:
    out = q0 + a * (q1_use - q0)
    return out / max(float(np.linalg.norm(out)), 1e-12)
  theta = math.acos(dot)
  sin_t = math.sin(theta)
  w0 = math.sin((1.0 - a) * theta) / sin_t
  w1 = math.sin(a * theta) / sin_t
  out = w0 * q0 + w1 * q1_use
  return out / max(float(np.linalg.norm(out)), 1e-12)


def _smoothing_alpha(dt: float, cutoff_hz: float) -> float:
  tau = 1.0 / (2.0 * math.pi * max(cutoff_hz, 1e-3))
  return float(dt / (dt + tau))


def compute_horizontal_yaw_align(head_rot_flu: np.ndarray) -> np.ndarray:
  """Returns a pure-Z rotation mapping Quest FLU into user chest/head forward-left-up."""
  # In FLU, column 0 is +X forward and column 2 is +Z up.
  fwd = np.asarray(head_rot_flu[:, 0], dtype=np.float64)
  hx, hy = float(fwd[0]), float(fwd[1])
  if math.hypot(hx, hy) < 0.20:
    # Headset pitched steeply down around neck -> use dorsal +Z projected onto XY
    up = np.asarray(head_rot_flu[:, 2], dtype=np.float64)
    hx, hy = float(up[0]), float(up[1])
  if math.hypot(hx, hy) < 1e-4:
    return np.eye(3, dtype=np.float64)
  yaw = math.atan2(hy, hx)
  c, s = math.cos(-yaw), math.sin(-yaw)
  return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


class VectorOneEuroFilter:
  """Adaptive 1-Euro low-pass filter for N-D vectors with velocity cap & output deadband."""

  def __init__(self, min_cutoff_hz: float, beta: float, d_cutoff_hz: float = 1.5) -> None:
    self.min_cutoff_hz = float(min_cutoff_hz)
    self.beta = float(beta)
    self.d_cutoff_hz = float(d_cutoff_hz)
    self._x_prev: np.ndarray | None = None
    self._x_out: np.ndarray | None = None
    self._dx_prev: np.ndarray | None = None

  def reset(self, x: np.ndarray | None = None) -> None:
    self._x_prev = None if x is None else np.asarray(x, dtype=np.float64).copy()
    self._x_out = None if x is None else np.asarray(x, dtype=np.float64).copy()
    self._dx_prev = None if x is None else np.zeros_like(self._x_prev)

  def filter(
      self,
      x: np.ndarray,
      dt: float,
      *,
      deadband: float = 0.0,
      max_speed: float | None = None,
  ) -> np.ndarray:
    x_arr = np.asarray(x, dtype=np.float64)
    if self._x_prev is None or self._dx_prev is None or self._x_out is None:
      self._x_prev = x_arr.copy()
      self._x_out = x_arr.copy()
      self._dx_prev = np.zeros_like(x_arr)
      return x_arr.copy()

    dt = float(np.clip(dt, 1.0 / 240.0, 0.25))
    dx = (x_arr - self._x_prev) / dt
    a_d = _smoothing_alpha(dt, self.d_cutoff_hz)
    dx_hat = a_d * dx + (1.0 - a_d) * self._dx_prev
    speed = float(np.linalg.norm(dx_hat))
    cutoff = self.min_cutoff_hz + self.beta * speed
    a = _smoothing_alpha(dt, cutoff)
    x_hat = a * x_arr + (1.0 - a) * self._x_prev

    step = x_hat - self._x_prev
    step_norm = float(np.linalg.norm(step))
    if max_speed is not None and step_norm > max_speed * dt:
      x_hat = self._x_prev + step * ((max_speed * dt) / step_norm)

    self._x_prev = x_hat
    self._dx_prev = dx_hat
    if deadband <= 0.0 or float(np.linalg.norm(x_hat - self._x_out)) >= deadband:
      self._x_out = x_hat.copy()
    return self._x_out.copy()


class SO3OneEuroFilter:
  """Adaptive 1-Euro filter on SO(3) unit quaternions using geodesic SLERP."""

  def __init__(self, min_cutoff_hz: float, beta: float, d_cutoff_hz: float = 1.5) -> None:
    self.min_cutoff_hz = float(min_cutoff_hz)
    self.beta = float(beta)
    self.d_cutoff_hz = float(d_cutoff_hz)
    self._q_prev: np.ndarray | None = None
    self._q_out: np.ndarray | None = None
    self._vel_prev: float = 0.0

  def reset(self, q: np.ndarray | None = None) -> None:
    self._q_prev = None if q is None else np.asarray(q, dtype=np.float64).copy()
    self._q_out = None if q is None else np.asarray(q, dtype=np.float64).copy()
    self._vel_prev = 0.0

  def filter(
      self,
      q: np.ndarray,
      dt: float,
      *,
      deadband_rad: float = 0.0,
      max_ang_vel_rps: float | None = None,
  ) -> np.ndarray:
    q_arr = np.asarray(q, dtype=np.float64)
    q_arr = q_arr / max(float(np.linalg.norm(q_arr)), 1e-12)
    if self._q_prev is None or self._q_out is None:
      self._q_prev = q_arr.copy()
      self._q_out = q_arr.copy()
      self._vel_prev = 0.0
      return q_arr.copy()

    dt = float(np.clip(dt, 1.0 / 240.0, 0.25))
    ang = _quat_geodesic_angle_rad(self._q_prev, q_arr)
    ang_vel = ang / dt
    a_d = _smoothing_alpha(dt, self.d_cutoff_hz)
    vel_hat = a_d * ang_vel + (1.0 - a_d) * self._vel_prev
    cutoff = self.min_cutoff_hz + self.beta * vel_hat
    a = _smoothing_alpha(dt, cutoff)
    q_hat = _quat_slerp(self._q_prev, q_arr, a)

    step_ang = _quat_geodesic_angle_rad(self._q_prev, q_hat)
    if max_ang_vel_rps is not None and step_ang > max_ang_vel_rps * dt and step_ang > 1e-9:
      q_hat = _quat_slerp(self._q_prev, q_hat, (max_ang_vel_rps * dt) / step_ang)

    self._q_prev = q_hat
    self._vel_prev = vel_hat
    if deadband_rad <= 0.0 or _quat_geodesic_angle_rad(q_hat, self._q_out) >= deadband_rad:
      self._q_out = q_hat.copy()
    return self._q_out.copy()


class Quest3PoseFilter:
  """Combines anatomical sanity checks, occlusion-teleport rejection, and 1-Euro filtering."""

  def __init__(self, preset_name: str = "balanced") -> None:
    self.preset = FILTER_PRESETS.get(preset_name, FILTER_PRESETS["balanced"])
    self._pos_flt = VectorOneEuroFilter(
        self.preset.pos_min_cutoff_hz, self.preset.pos_beta, self.preset.d_cutoff_hz
    )
    self._rot_flt = SO3OneEuroFilter(
        self.preset.rot_min_cutoff_hz, self.preset.rot_beta, self.preset.d_cutoff_hz
    )
    self._hand_flt = VectorOneEuroFilter(
        self.preset.hand_min_cutoff_hz, self.preset.hand_beta, self.preset.d_cutoff_hz
    )
    self._last_good_pos: np.ndarray | None = None
    self._last_good_quat: np.ndarray | None = None
    self._last_good_sliders: np.ndarray = np.array(
        [THUMB_ABD_SLIDER_MIN, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64
    )
    self._last_ts: float | None = None
    self._reacquire_buf: list[tuple[np.ndarray, np.ndarray]] = []
    self._ramp_until: float = 0.0

    self.glitches_rejected: int = 0
    self.confidence: float = 1.0
    self.track_state: str = "WAITING"

  def set_preset(self, preset_name: str) -> None:
    p = FILTER_PRESETS.get(preset_name, FILTER_PRESETS["balanced"])
    self.preset = p
    self._pos_flt.min_cutoff_hz = p.pos_min_cutoff_hz
    self._pos_flt.beta = p.pos_beta
    self._rot_flt.min_cutoff_hz = p.rot_min_cutoff_hz
    self._rot_flt.beta = p.rot_beta
    self._hand_flt.min_cutoff_hz = p.hand_min_cutoff_hz
    self._hand_flt.beta = p.hand_beta

  def reset(self) -> None:
    self._pos_flt.reset()
    self._rot_flt.reset()
    self._hand_flt.reset()
    self._last_good_pos = None
    self._last_good_quat = None
    self._last_ts = None
    self._reacquire_buf.clear()
    self._ramp_until = 0.0
    self.confidence = 1.0
    self.track_state = "WAITING"

  @staticmethod
  def check_skeleton_sanity(landmarks_local_flu: np.ndarray) -> bool:
    """Rejects NaN, collapsed, or exploded OpenXR hand skeletons caused by occlusion."""
    pts = np.asarray(landmarks_local_flu, dtype=np.float64)
    if pts.shape != (21, 3) or not np.all(np.isfinite(pts)):
      return False
    palm_len = float(np.linalg.norm(pts[9] - pts[0]))
    idx_span = float(np.linalg.norm(pts[8] - pts[0]))
    if not (0.040 <= palm_len <= 0.145):
      return False
    if not (0.025 <= idx_span <= 0.280):
      return False
    return True

  def update(
      self,
      *,
      now: float,
      raw_pos_flu: np.ndarray,
      raw_rot_flu: np.ndarray,
      raw_landmarks_local: np.ndarray,
      raw_sliders: list[float],
  ) -> tuple[bool, np.ndarray, np.ndarray, list[float]]:
    """Processes one raw Quest 3 frame. Returns (accepted, pos, rot, sliders_6)."""
    p = self.preset
    raw_pos = np.asarray(raw_pos_flu, dtype=np.float64)
    raw_rot = np.asarray(raw_rot_flu, dtype=np.float64)
    raw_q = _rot_mat_to_quat_wxyz(raw_rot)
    raw_sl = clamp_hand_sliders(raw_sliders)

    if (
        not np.all(np.isfinite(raw_pos))
        or not np.all(np.isfinite(raw_rot))
        or not self.check_skeleton_sanity(raw_landmarks_local)
    ):
      self.glitches_rejected += 1
      self.confidence = max(0.0, self.confidence - 0.25)
      self.track_state = "GLITCH HOLD"
      return (
          False,
          self._last_good_pos.copy() if self._last_good_pos is not None else np.zeros(3),
          _quat_wxyz_to_rot_mat(self._last_good_quat) if self._last_good_quat is not None else np.eye(3),
          self._last_good_sliders.tolist(),
      )

    if self._last_good_pos is None or self._last_good_quat is None or self._last_ts is None:
      self._last_good_pos = raw_pos.copy()
      self._last_good_quat = raw_q.copy()
      self._last_good_sliders = raw_sl.copy()
      self._last_ts = now
      self._pos_flt.reset(raw_pos)
      self._rot_flt.reset(raw_q)
      self._hand_flt.reset(raw_sl)
      self.confidence = 1.0
      self.track_state = "LOCKED"
      return True, raw_pos.copy(), raw_rot.copy(), raw_sl.tolist()

    dt = max(1.0 / 240.0, now - self._last_ts)

    if dt > 0.35:
      self._ramp_until = now + p.reacquire_ramp_s
      self._reacquire_buf.clear()

    pos_jump = float(np.linalg.norm(raw_pos - self._last_good_pos))
    rot_jump_deg = math.degrees(_quat_geodesic_angle_rad(self._last_good_quat, raw_q))

    if dt <= 0.35 and (pos_jump > p.max_jump_m or rot_jump_deg > p.max_jump_deg):
      if self._reacquire_buf:
        prev_p, prev_q = self._reacquire_buf[-1]
        agree_p = float(np.linalg.norm(raw_pos - prev_p)) < 0.035
        agree_r = math.degrees(_quat_geodesic_angle_rad(prev_q, raw_q)) < 18.0
        if agree_p and agree_r:
          self._reacquire_buf.append((raw_pos.copy(), raw_q.copy()))
        else:
          self._reacquire_buf = [(raw_pos.copy(), raw_q.copy())]
      else:
        self._reacquire_buf = [(raw_pos.copy(), raw_q.copy())]

      if len(self._reacquire_buf) < p.reacquire_frames:
        self.glitches_rejected += 1
        self.confidence = max(0.0, self.confidence - 0.22)
        self.track_state = "GLITCH HOLD"
        return (
            False,
            self._last_good_pos.copy(),
            _quat_wxyz_to_rot_mat(self._last_good_quat),
            self._last_good_sliders.tolist(),
        )
      self._reacquire_buf.clear()
      self._ramp_until = now + p.reacquire_ramp_s
    else:
      if self._reacquire_buf:
        self._ramp_until = max(self._ramp_until, now + p.reacquire_ramp_s)
      self._reacquire_buf.clear()

    ramping = now < self._ramp_until
    max_v = (p.max_vel_mps * 0.35) if ramping else p.max_vel_mps
    max_w = math.radians((p.max_rot_dps * 0.35) if ramping else p.max_rot_dps)

    dt_flt = min(dt, 1.0 / 30.0)
    f_pos = self._pos_flt.filter(
        raw_pos, dt_flt, deadband=p.pos_deadband_m, max_speed=max_v
    )
    f_q = self._rot_flt.filter(
        raw_q, dt_flt, deadband_rad=math.radians(p.rot_deadband_deg), max_ang_vel_rps=max_w
    )
    f_sl = self._hand_flt.filter(
        raw_sl, dt_flt, deadband=p.hand_deadband, max_speed=6.0
    )
    f_sl = clamp_hand_sliders(f_sl)

    self._last_good_pos = f_pos.copy()
    self._last_good_quat = f_q.copy()
    self._last_good_sliders = f_sl.copy()
    self._last_ts = now
    self.confidence = min(1.0, self.confidence + 0.08)
    self.track_state = "REACQUIRING" if ramping else "LOCKED"
    return True, f_pos, _quat_wxyz_to_rot_mat(f_q), f_sl.tolist()


def _clamp01(v: float) -> float:
  return float(max(0.0, min(1.0, v)))


def retarget_hand_to_aero_sliders(
    frame: Any,
    landmarks_flu: np.ndarray,
) -> tuple[list[float], dict[str, float]]:
  """Maps a Quest 3 HandFrame (21 landmarks) to 6 calibrated V0.3 Aero Hand sliders."""
  curls = finger_curl_angles(frame)
  curl_sums: dict[str, float] = {k: float(sum(v)) for k, v in curls.items()}

  def _map_finger(name: str, lo: float = 0.22, hi: float = 3.25) -> float:
    return _clamp01((curl_sums.get(name, 0.0) - lo) / (hi - lo))

  idx_s = _map_finger("index")
  mid_s = _map_finger("middle")
  rng_s = _map_finger("ring")
  pnk_s = _map_finger("little", lo=0.22, hi=3.05)
  th_flex_raw = _clamp01((curl_sums.get("thumb", 0.0) - 0.20) / (1.60 - 0.20))

  pts = np.asarray(landmarks_flu, dtype=np.float64)
  wrist = pts[0]
  th_mcp = pts[2]
  th_tip = pts[4]
  idx_mcp = pts[5]
  mid_mcp = pts[9]
  pnk_mcp = pts[17]

  v_idx = idx_mcp - wrist
  v_mid = mid_mcp - wrist
  v_pnk = pnk_mcp - wrist
  v_th = th_tip - th_mcp

  palm_normal = np.cross(v_idx, v_pnk)
  n_norm = float(np.linalg.norm(palm_normal))
  palm_normal = (palm_normal / n_norm) if n_norm > 1e-6 else np.array([0.0, 0.0, 1.0])

  palm_fwd = v_mid / max(float(np.linalg.norm(v_mid)), 1e-6)
  v_th_n = v_th / max(float(np.linalg.norm(v_th)), 1e-6)

  palmar_align = abs(float(np.dot(v_th_n, palm_normal)))
  fwd_align = float(np.dot(v_th_n, palm_fwd))
  tip_to_idx_dist = float(np.linalg.norm(th_tip - pts[8]))

  pinch_opp = _clamp01((0.095 - tip_to_idx_dist) / 0.065)
  geom_opp = _clamp01((palmar_align * 1.15 + max(0.0, fwd_align - 0.35) * 0.65))
  th_abd_raw = max(pinch_opp, geom_opp)

  th_abd = float(
      THUMB_ABD_SLIDER_MIN + th_abd_raw * (THUMB_ABD_SLIDER_MAX - THUMB_ABD_SLIDER_MIN)
  )

  sliders = clamp_hand_sliders([th_abd, th_flex_raw, idx_s, mid_s, rng_s, pnk_s]).tolist()
  return sliders, curl_sums


@dataclass
class HandStreamState:
  """Per-hand filtered pose, landmarks, retargeting, and pinch gesture state."""

  side: str = "right"
  active: bool = False
  rx_hz: float = 0.0
  frame_count: int = 0
  glitches_rejected: int = 0
  confidence: float = 0.0
  track_state: str = "WAITING"
  last_frame_mono: float = 0.0
  last_source_ts_ns: int | None = None
  last_wall_ts_ns: int | None = None

  wrist_pos_flu: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
  wrist_rot_flu: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
  landmarks_flu: np.ndarray = field(default_factory=lambda: np.zeros((21, 3), dtype=np.float64))
  landmarks_wrist_local: np.ndarray = field(default_factory=lambda: np.zeros((21, 3), dtype=np.float64))

  retargeted_sliders: list[float] = field(
      default_factory=lambda: [THUMB_ABD_SLIDER_MIN, 0.0, 0.0, 0.0, 0.0, 0.0]
  )
  finger_curls_rad: dict[str, float] = field(default_factory=dict)

  # Thumb-to-fingertip distances (m) and hysteretic pinch states
  pinch_dist_m: float = 0.10        # thumb <-> index
  mid_pinch_dist_m: float = 0.10    # thumb <-> middle
  ring_pinch_dist_m: float = 0.10   # thumb <-> ring
  index_pinched: bool = False
  middle_pinched: bool = False
  ring_pinched: bool = False


@dataclass
class Quest3Telemetry:
  """Thread-safe snapshot of BOTH Quest 3 hands + head tracking state."""

  listening: bool = False
  active: bool = False
  transport_mode: str = "udp"
  port: int = 9000
  target_side: str = "right"
  host_ip: str = "127.0.0.1"
  filter_preset: str = "balanced"
  last_error: str = ""

  # Primary (selected) hand convenience mirrors (backward-compatible)
  rx_hz: float = 0.0
  frame_count: int = 0
  glitches_rejected: int = 0
  confidence: float = 0.0
  track_state: str = "WAITING"
  last_frame_mono: float = 0.0
  last_source_ts_ns: int | None = None
  last_wall_ts_ns: int | None = None
  wrist_pos_flu: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
  wrist_rot_flu: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
  landmarks_flu: np.ndarray = field(default_factory=lambda: np.zeros((21, 3), dtype=np.float64))
  landmarks_wrist_local: np.ndarray = field(default_factory=lambda: np.zeros((21, 3), dtype=np.float64))
  retargeted_sliders: list[float] = field(
      default_factory=lambda: [THUMB_ABD_SLIDER_MIN, 0.0, 0.0, 0.0, 0.0, 0.0]
  )
  finger_curls_rad: dict[str, float] = field(default_factory=dict)
  pinch_dist_m: float = 0.10

  # Full independent Left & Right hand streams
  left: HandStreamState = field(default_factory=lambda: HandStreamState(side="left"))
  right: HandStreamState = field(default_factory=lambda: HandStreamState(side="right"))

  # Latest head pose in FLU (when streamed)
  has_head_pose: bool = False
  head_pos_flu: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
  head_rot_flu: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))


def _update_pinch_hysteresis(
    was_pinched: bool, dist_m: float, on_thresh_m: float, off_thresh_m: float
) -> bool:
  if was_pinched:
    return dist_m < off_thresh_m
  return dist_m < on_thresh_m


class Quest3HandReceiver:
  """Background receiver for ``wengmister/hand-tracking-streamer`` tracking BOTH hands."""

  def __init__(
      self,
      *,
      transport_mode: str = "udp",
      host: str = "0.0.0.0",
      port: int = 9000,
      target_side: str = "right",
      filter_preset: str = "balanced",
  ) -> None:
    self._transport_mode = str(transport_mode)
    self._host = str(host)
    self._port = int(port)
    self._target_side = str(target_side).lower()
    self._filter_preset = filter_preset if filter_preset in FILTER_PRESETS else "balanced"

    self._lock = threading.Lock()
    self._stop_event = threading.Event()
    self._thread: threading.Thread | None = None
    self._client: Any = None
    self._host_ip = get_local_lan_ip()

    self._filters: dict[str, Quest3PoseFilter] = {
        "left": Quest3PoseFilter(preset_name=self._filter_preset),
        "right": Quest3PoseFilter(preset_name=self._filter_preset),
    }
    self._hands: dict[str, HandStreamState] = {
        "left": HandStreamState(side="left"),
        "right": HandStreamState(side="right"),
    }
    self._rate_times: dict[str, list[float]] = {"left": [], "right": []}
    self._listening: bool = False
    self._last_error: str = ""
    self._has_head_pose: bool = False
    self._head_pos_flu = np.zeros(3, dtype=np.float64)
    self._head_rot_flu = np.eye(3, dtype=np.float64)

  def start(self) -> None:
    if not _HAS_HTS:
      with self._lock:
        self._last_error = "hand-tracking-sdk not installed in venv"
        self._listening = False
      return
    if self._thread is not None and self._thread.is_alive():
      return
    self._stop_event.clear()
    with self._lock:
      self._listening = True
      self._last_error = ""
    self._thread = threading.Thread(target=self._run, daemon=True, name="quest3-hts-rx")
    self._thread.start()

  def stop(self) -> None:
    self._stop_event.set()
    client = self._client
    self._client = None
    if client is not None:
      for attr in ("close", "stop"):
        fn = getattr(client, attr, None)
        if callable(fn):
          try:
            fn()
          except Exception:
            pass
    th = self._thread
    if th is not None and th.is_alive():
      th.join(timeout=1.2)
    self._thread = None
    with self._lock:
      self._listening = False

  def reconfigure(
      self,
      *,
      transport_mode: str | None = None,
      port: int | None = None,
      target_side: str | None = None,
      filter_preset: str | None = None,
      enable: bool | None = None,
  ) -> None:
    need_restart = False
    if transport_mode is not None and transport_mode != self._transport_mode:
      self._transport_mode = str(transport_mode)
      need_restart = True
    if port is not None and int(port) != self._port:
      self._port = int(port)
      need_restart = True
    if target_side is not None:
      self._target_side = str(target_side).lower()
    if filter_preset is not None and filter_preset in FILTER_PRESETS:
      self._filter_preset = str(filter_preset)
      with self._lock:
        for flt in self._filters.values():
          flt.set_preset(self._filter_preset)

    was_running = self._thread is not None and self._thread.is_alive()
    want_run = was_running if enable is None else bool(enable)
    if not want_run:
      self.stop()
    elif need_restart or not was_running:
      if was_running:
        self.stop()
      self.start()

  def _copy_hand(self, h: HandStreamState, now: float) -> HandStreamState:
    fresh = h.frame_count > 0 and (now - h.last_frame_mono) < 0.55
    t_state = h.track_state
    if h.frame_count > 0 and not fresh:
      t_state = "LOST HOLD"
    elif h.frame_count == 0:
      t_state = "WAITING"
    return HandStreamState(
        side=h.side,
        active=fresh,
        rx_hz=h.rx_hz if fresh else 0.0,
        frame_count=h.frame_count,
        glitches_rejected=h.glitches_rejected,
        confidence=h.confidence if fresh else 0.0,
        track_state=t_state,
        last_frame_mono=h.last_frame_mono,
        last_source_ts_ns=h.last_source_ts_ns,
        last_wall_ts_ns=h.last_wall_ts_ns,
        wrist_pos_flu=h.wrist_pos_flu.copy(),
        wrist_rot_flu=h.wrist_rot_flu.copy(),
        landmarks_flu=h.landmarks_flu.copy(),
        landmarks_wrist_local=h.landmarks_wrist_local.copy(),
        retargeted_sliders=list(h.retargeted_sliders),
        finger_curls_rad=dict(h.finger_curls_rad),
        pinch_dist_m=h.pinch_dist_m,
        mid_pinch_dist_m=h.mid_pinch_dist_m,
        ring_pinch_dist_m=h.ring_pinch_dist_m,
        index_pinched=h.index_pinched if fresh else False,
        middle_pinched=h.middle_pinched if fresh else False,
        ring_pinched=h.ring_pinched if fresh else False,
    )

  def get_state(self) -> Quest3Telemetry:
    now = time.monotonic()
    with self._lock:
      left = self._copy_hand(self._hands["left"], now)
      right = self._copy_hand(self._hands["right"], now)
      primary = right if self._target_side == "right" else left
      any_active = left.active or right.active
      total_glitches = left.glitches_rejected + right.glitches_rejected
      return Quest3Telemetry(
          listening=self._listening,
          active=any_active,
          transport_mode=self._transport_mode,
          port=self._port,
          target_side=self._target_side,
          host_ip=self._host_ip,
          filter_preset=self._filter_preset,
          last_error=self._last_error,
          rx_hz=max(left.rx_hz, right.rx_hz),
          frame_count=left.frame_count + right.frame_count,
          glitches_rejected=total_glitches,
          confidence=primary.confidence if primary.active else max(left.confidence, right.confidence),
          track_state=primary.track_state if primary.active else (left.track_state if left.active else primary.track_state),
          last_frame_mono=max(left.last_frame_mono, right.last_frame_mono),
          last_source_ts_ns=primary.last_source_ts_ns,
          last_wall_ts_ns=primary.last_wall_ts_ns,
          wrist_pos_flu=primary.wrist_pos_flu,
          wrist_rot_flu=primary.wrist_rot_flu,
          landmarks_flu=primary.landmarks_flu,
          landmarks_wrist_local=primary.landmarks_wrist_local,
          retargeted_sliders=primary.retargeted_sliders,
          finger_curls_rad=primary.finger_curls_rad,
          pinch_dist_m=primary.pinch_dist_m,
          left=left,
          right=right,
          has_head_pose=self._has_head_pose,
          head_pos_flu=self._head_pos_flu.copy(),
          head_rot_flu=self._head_rot_flu.copy(),
      )

  def _run(self) -> None:
    while not self._stop_event.is_set():
      try:
        cfg = HTSClientConfig(
            transport_mode=TransportMode(self._transport_mode),
            host=self._host,
            port=self._port,
            timeout_s=0.20,
            reconnect_delay_s=0.25,
            output=StreamOutput.FRAMES,
            hand_filter=HandFilter.BOTH,
            include_wall_time=True,
        )
        client = HTSClient(cfg)
        self._client = client
        with self._lock:
          self._last_error = ""
        for ev in client.iter_events():
          if self._stop_event.is_set():
            return
          self._handle_event(ev)
      except Exception as exc:
        if self._stop_event.is_set():
          return
        with self._lock:
          self._last_error = str(exc)[:120]
        time.sleep(0.35)

  def _handle_event(self, ev: Any) -> None:
    now = time.monotonic()
    if isinstance(ev, HeadFrame):
      h = ev.head
      hp = np.array(unity_left_to_flu_position(h.x, h.y, h.z), dtype=np.float64)
      hr = np.asarray(unity_left_to_flu_rotation_matrix(h.qx, h.qy, h.qz, h.qw), dtype=np.float64)
      with self._lock:
        self._has_head_pose = True
        self._head_pos_flu = hp
        self._head_rot_flu = hr
      return

    if not isinstance(ev, HandFrame):
      return

    side = "right" if ev.side == HandSide.RIGHT else "left"
    w = ev.wrist
    wp_flu = np.array(unity_left_to_flu_position(w.x, w.y, w.z), dtype=np.float64)
    wr_flu = np.asarray(
        unity_left_to_flu_rotation_matrix(w.qx, w.qy, w.qz, w.qw), dtype=np.float64
    )

    raw_pts = ev.landmarks.points
    pts_local_flu = np.array(
        [unity_left_to_flu_position(px, py, pz) for px, py, pz in raw_pts],
        dtype=np.float64,
    )
    if float(np.linalg.norm(pts_local_flu[0])) > 0.05:
      pts_world_flu = pts_local_flu
      pts_local_flu = (pts_world_flu - wp_flu[None, :]) @ wr_flu
    else:
      pts_world_flu = (pts_local_flu @ wr_flu.T) + wp_flu[None, :]

    sliders_raw, curl_sums = retarget_hand_to_aero_sliders(ev, pts_local_flu)
    idx_pinch_d = float(pinch_distance(ev))
    mid_pinch_d = float(np.linalg.norm(pts_local_flu[4] - pts_local_flu[12]))
    rng_pinch_d = float(np.linalg.norm(pts_local_flu[4] - pts_local_flu[16]))

    rt = self._rate_times[side]
    rt.append(now)
    cutoff = now - 1.0
    while rt and rt[0] < cutoff:
      rt.pop(0)
    hz = float(len(rt))

    with self._lock:
      flt = self._filters[side]
      accepted, f_pos, f_rot, f_sliders = flt.update(
          now=now,
          raw_pos_flu=wp_flu,
          raw_rot_flu=wr_flu,
          raw_landmarks_local=pts_local_flu,
          raw_sliders=sliders_raw,
      )
      st = self._hands[side]
      st.rx_hz = hz
      st.frame_count += 1
      st.glitches_rejected = flt.glitches_rejected
      st.confidence = flt.confidence
      st.track_state = flt.track_state
      st.last_frame_mono = now
      st.last_source_ts_ns = ev.source_ts_ns
      st.last_wall_ts_ns = ev.recv_time_unix_ns
      if accepted:
        st.wrist_pos_flu = f_pos
        st.wrist_rot_flu = f_rot
        st.landmarks_flu = pts_world_flu
        st.landmarks_wrist_local = pts_local_flu
        st.retargeted_sliders = f_sliders
        st.finger_curls_rad = curl_sums
        st.pinch_dist_m = idx_pinch_d
        st.mid_pinch_dist_m = mid_pinch_d
        st.ring_pinch_dist_m = rng_pinch_d
        # Hysteretic pinch detection: engage <32 mm (30 mm for mid/ring), release >48 mm
        st.index_pinched = _update_pinch_hysteresis(st.index_pinched, idx_pinch_d, 0.032, 0.048)
        st.middle_pinched = _update_pinch_hysteresis(st.middle_pinched, mid_pinch_d, 0.030, 0.046)
        st.ring_pinched = _update_pinch_hysteresis(st.ring_pinched, rng_pinch_d, 0.030, 0.046)


class EgoTrajectoryRecorder:
  """Records cross-embodiment Quest 3 + DragonBot V0.3 episodes to JSONL."""

  def __init__(self, out_dir: Path | str = EGO_DEMOS_DIR) -> None:
    self.out_dir = Path(out_dir)
    self._fh: Any = None
    self._path: Path | None = None
    self._t0: float = 0.0
    self.frame_count: int = 0
    self.last_saved_path: Path | None = None

  @property
  def recording(self) -> bool:
    return self._fh is not None

  @property
  def active_path(self) -> str:
    if self._path is not None:
      return str(self._path)
    if self.last_saved_path is not None:
      return str(self.last_saved_path)
    return ""

  def start(self, tag: str = "ego_v03") -> Path:
    self.stop()
    self.out_dir.mkdir(parents=True, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    path = self.out_dir / f"{tag}_{ts}.jsonl"
    self._fh = path.open("w", encoding="utf-8")
    self._path = path
    self._t0 = time.monotonic()
    self.frame_count = 0
    return path

  def record_frame(
      self,
      *,
      q3: Quest3Telemetry,
      sim_arm_q: list[float],
      sim_hand_q16: list[float],
      hand_sliders: list[float],
      ee_pos_base: list[float],
      ee_rpy_deg: list[float],
      collision_safe: bool,
      head_pan_tilt: list[float] | None = None,
  ) -> None:
    if self._fh is None:
      return
    t_rel = time.monotonic() - self._t0

    w_quat = _rot_mat_to_quat_wxyz(q3.wrist_rot_flu)
    wrist_pose_flu = [float(v) for v in q3.wrist_pos_flu] + [float(v) for v in w_quat]

    head_pose_flu = None
    wrist_in_head = None
    if q3.has_head_pose:
      h_quat = _rot_mat_to_quat_wxyz(q3.head_rot_flu)
      head_pose_flu = [float(v) for v in q3.head_pos_flu] + [float(v) for v in h_quat]
      p_rel = q3.head_rot_flu.T @ (q3.wrist_pos_flu - q3.head_pos_flu)
      r_rel = q3.head_rot_flu.T @ q3.wrist_rot_flu
      q_rel = _rot_mat_to_quat_wxyz(r_rel)
      wrist_in_head = [float(v) for v in p_rel] + [float(v) for v in q_rel]

    fingertips_local = [
        [round(float(c), 5) for c in q3.landmarks_wrist_local[i]]
        for i in _FINGERTIP_INDICES
    ]

    rec = {
        "schema": "dragonbot_ego_v1",
        "robot_version": "v03",
        "t_rel_s": round(t_rel, 4),
        "wall_ts_ns": q3.last_wall_ts_ns or time.time_ns(),
        "source_ts_ns": q3.last_source_ts_ns,
        "side": q3.target_side,
        "confidence": round(float(q3.confidence), 3),
        "track_state": q3.track_state,
        "wrist_pose_flu": [round(v, 5) for v in wrist_pose_flu],
        "head_pose_flu": [round(v, 5) for v in head_pose_flu] if head_pose_flu else None,
        "wrist_pose_in_head": [round(v, 5) for v in wrist_in_head] if wrist_in_head else None,
        "left_active": bool(q3.left.active),
        "left_clutch_pinched": bool(q3.left.index_pinched),
        "fingertips_wrist_local": fingertips_local,
        "landmarks_wrist_local": [
            [round(float(c), 5) for c in pt] for pt in q3.landmarks_wrist_local
        ],
        "pinch_dist_m": round(float(q3.pinch_dist_m), 5),
        "finger_curls_rad": {k: round(float(v), 4) for k, v in q3.finger_curls_rad.items()},
        "retargeted_hand_sliders": [round(float(v), 4) for v in hand_sliders],
        "sim_hand_q16": [round(float(v), 4) for v in sim_hand_q16],
        "sim_arm_q": [round(float(v), 4) for v in sim_arm_q],
        "head_pan_tilt": [round(float(v), 4) for v in (head_pan_tilt or [0.0, 0.0])],
        "ee_pos_base": [round(float(v), 4) for v in ee_pos_base],
        "ee_rpy_deg": [round(float(v), 2) for v in ee_rpy_deg],
        "collision_safe": bool(collision_safe),
    }
    self._fh.write(json.dumps(rec) + "\n")
    self._fh.flush()
    self.frame_count += 1

  def stop(self) -> Path | None:
    if self._fh is None:
      return None
    try:
      self._fh.flush()
      self._fh.close()
    finally:
      self._fh = None
      self.last_saved_path = self._path
      self._path = None
    return self.last_saved_path


class EgoTrajectoryReplayer:
  """Loads and plays back recorded ``dragonbot_ego_v1`` JSONL episodes."""

  def __init__(self, demos_dir: Path | str = EGO_DEMOS_DIR) -> None:
    self.demos_dir = Path(demos_dir)
    self._frames: list[dict[str, Any]] = []
    self._idx: int = 0
    self._t0: float = 0.0
    self._active: bool = False
    self.loaded_path: str = ""

  @property
  def active(self) -> bool:
    return self._active

  @property
  def progress(self) -> float:
    if not self._frames:
      return 0.0
    return float(min(1.0, self._idx / max(1, len(self._frames) - 1)))

  def find_latest_demo(self) -> Path | None:
    if not self.demos_dir.exists():
      return None
    files = sorted(self.demos_dir.glob("*.jsonl"), key=lambda p: p.stat().st_mtime, reverse=True)
    return files[0] if files else None

  def start(self, path: Path | str | None = None) -> tuple[bool, str]:
    target = Path(path) if path is not None else self.find_latest_demo()
    if target is None or not target.exists():
      return False, "No recorded Ego .jsonl demos found in logs/ego_demos/"
    frames: list[dict[str, Any]] = []
    with target.open("r", encoding="utf-8") as fh:
      for line in fh:
        line = line.strip()
        if line:
          frames.append(json.loads(line))
    if not frames:
      return False, f"Demo file is empty: {target.name}"
    self._frames = frames
    self._idx = 0
    self._t0 = time.monotonic()
    self._active = True
    self.loaded_path = str(target)
    return True, f"Replaying {target.name} ({len(frames)} frames)"

  def stop(self) -> None:
    self._active = False

  def sample(self) -> dict[str, Any] | None:
    if not self._active or not self._frames:
      return None
    elapsed = time.monotonic() - self._t0
    t_start = float(self._frames[0].get("t_rel_s", 0.0))
    while (
        self._idx + 1 < len(self._frames)
        and (float(self._frames[self._idx + 1].get("t_rel_s", 0.0)) - t_start) <= elapsed
    ):
      self._idx += 1
    frame = self._frames[self._idx]
    if self._idx >= len(self._frames) - 1:
      t_end = float(self._frames[-1].get("t_rel_s", 0.0)) - t_start
      if elapsed >= t_end + 0.15:
        self._active = False
    return frame


def build_synthetic_quest3_lines(
    *,
    side: str = "Right",
    wrist_unity: tuple[float, float, float] = (0.15, 1.15, 0.45),
    wrist_quat_unity_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
    curl_4: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0),
    thumb_curl: float = 0.0,
    thumb_opp: float = 0.0,
    pinch_finger: str | None = None,
    include_head: bool = True,
    head_unity: tuple[float, float, float] = (0.0, 1.55, 0.0),
) -> list[str]:
  """Builds valid ``hand-tracking-sdk`` UTF-8 CSV lines in Unity-left coordinates.

  ``pinch_finger`` in ``{"index", "middle", "ring"}`` pulls the thumb tip within
  ~12 mm of that fingertip for deterministic clutch/gesture unit tests.
  """
  sign = 1.0 if side.lower() == "right" else -1.0
  pts: list[tuple[float, float, float]] = [(0.0, 0.0, 0.0)]

  th_seg = (0.032, 0.032, 0.026, 0.022)
  th_dir_x = -0.80 * sign * (1.0 - 0.75 * thumb_opp)
  th_dir_y = -0.65 * thumb_opp
  th_dir_z = 0.55 + 0.35 * thumb_opp
  d0 = np.array([th_dir_x, th_dir_y, th_dir_z], dtype=np.float64)
  d0 /= np.linalg.norm(d0)
  bend_ref = np.array([0.85 * sign, -0.50, -0.15], dtype=np.float64)
  bend_ortho = bend_ref - float(np.dot(bend_ref, d0)) * d0
  bend_ortho /= max(float(np.linalg.norm(bend_ortho)), 1e-6)
  p = np.zeros(3, dtype=np.float64)
  cum_th = 0.0
  for i, seg_len in enumerate(th_seg):
    if i > 0:
      cum_th += thumb_curl * 0.60
    cur_dir = math.cos(cum_th) * d0 + math.sin(cum_th) * bend_ortho
    p = p + cur_dir * seg_len
    pts.append((float(p[0]), float(p[1]), float(p[2])))

  finger_specs = [
      (-0.028 * sign, 0.088, (0.038, 0.026, 0.020), curl_4[0]),
      (-0.008 * sign, 0.092, (0.042, 0.028, 0.021), curl_4[1]),
      (0.012 * sign, 0.088, (0.038, 0.025, 0.020), curl_4[2]),
      (0.032 * sign, 0.078, (0.030, 0.020, 0.017), curl_4[3]),
  ]
  for x_mcp, z_mcp, segs, c in finger_specs:
    p = np.array([x_mcp, 0.0, z_mcp], dtype=np.float64)
    pts.append((float(p[0]), float(p[1]), float(p[2])))
    cum_ang = 0.0
    for seg_len in segs:
      cum_ang += c * 1.10
      dz = math.cos(cum_ang)
      dy = -math.sin(cum_ang)
      p = p + np.array([0.0, dy * seg_len, dz * seg_len], dtype=np.float64)
      pts.append((float(p[0]), float(p[1]), float(p[2])))

  if pinch_finger == "index":
    t = np.array(pts[8])
    pts[4] = (float(t[0]), float(t[1] - 0.010), float(t[2] - 0.005))
  elif pinch_finger == "middle":
    t = np.array(pts[12])
    pts[4] = (float(t[0]), float(t[1] - 0.010), float(t[2] - 0.005))
  elif pinch_finger == "ring":
    t = np.array(pts[16])
    pts[4] = (float(t[0]), float(t[1] - 0.010), float(t[2] - 0.005))

  assert len(pts) == 21
  wx, wy, wz = wrist_unity
  qx, qy, qz, qw = wrist_quat_unity_xyzw
  lines = [
      f"{side} wrist: {wx:.5f},{wy:.5f},{wz:.5f},{qx:.6f},{qy:.6f},{qz:.6f},{qw:.6f}",
      f"{side} landmarks: " + ",".join(f"{x:.5f},{y:.5f},{z:.5f}" for x, y, z in pts),
  ]
  if include_head:
    hx, hy, hz = head_unity
    lines.append(f"Head pose: {hx:.5f},{hy:.5f},{hz:.5f},0.0,0.0,0.0,1.0")
  return lines

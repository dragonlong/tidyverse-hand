"""Real-hardware DragonBot V0.2 adapter (`RealDragonbotEnv`) implementing `DragonbotManipEnv`.

Connects to:
  - Robot-PC control bridge (`127.0.0.1:18765` via `TwinBridgeClient`) with 30 Hz background heartbeat
  - Robot-PC RGB-D camera server (`127.0.0.1:18775` via HTTP DBRG protocol)

Enforces every hardware safety invariant identically to `SimDragonbotEnv`:
  - Base OFF by default (`allow_base=False` rejects non-None `base_vel_local`)
  - `DragonbotCollisionGuard` check BEFORE every YAM motion (`self_margin >= 15 mm`, `floor_margin >= 5 mm`)
  - Mandatory `unfold = [0.0, 0.80, 0.85, 0.0, 0.0, 0.0]` transit to/from `home [0..0]`
  - Rate-limited YAM motion (`<= 0.22 rad/s`)
  - Aero Hand mechanical safety clamp (`thumb_abd in [0.105, 0.74]`, `thumb_cmc_flex <= 15 deg`)
  - Drop-proof `safe_park()` inside `close()` / context manager `__exit__`
"""

from __future__ import annotations

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import io
import json
import math
import signal
import struct
import threading
import time
from typing import Any, Optional
import urllib.request
import zlib

import mujoco
import numpy as np
from PIL import Image

from manipulation.api import (
    ARM_POSES,
    Action,
    CameraFrame,
    EmptyCurrentModel,
    HAND_OPEN_16,
    HAND_OPEN_SLIDERS,
    HEAD_FIXED_DOWN_RAD,
    HEAD_MAX_VEL_RAD_S,
    HeadMode,
    Observation,
    RobotVersion,
    StepInfo,
    camera_pose_opencv_in_base,
    clamp_hand_q16,
    clamp_head_pan_tilt,
    get_dragonbot_xml,
    hand_q16_real_to_mj,
    load_aero_hand_calib,
    load_empty_current_model,
    plan_unfold_waypoints,
    sliders_to_hand_q16,
)
from simulation.dragonbot_digital_twin.collision_guard import DragonbotCollisionGuard
from simulation.dragonbot_digital_twin.twin_client import TwinBridgeClient

MAGIC_FRAME = b"DBRG"


def _load_real_empty_current_model(robot_version: RobotVersion) -> EmptyCurrentModel:
  """Loads empirical empty-hand current model, overlaying V0.3 calibrated close curves if present."""
  base = load_empty_current_model()
  if robot_version != "v03":
    return base
  hand_cal = load_aero_hand_calib()
  if not hand_cal or not isinstance(hand_cal.get("empty_close_curves_v03"), dict):
    return base

  curves = hand_cal["empty_close_curves_v03"]
  knots_x = [arr.copy() for arr in base.act_knots_deg]
  knots_y = [arr.copy() for arr in base.ma_knots]
  hyst = base.open_to_close_ratio.copy()

  for idx, key in (
      (2, "thumb_mcp_ip"),
      (3, "index"),
      (4, "middle"),
      (5, "ring"),
      (6, "pinky"),
  ):
    pts = curves.get(key)
    if not isinstance(pts, list) or not pts:
      continue
    pairs = sorted(
        ((float(p["act_deg"]), float(p["ma"])) for p in pts if "act_deg" in p and "ma" in p),
        key=lambda xy: xy[0],
    )
    if not pairs:
      continue
    gx: list[float] = [0.0]
    gy: list[float] = [float(base.ma_knots[idx][0]) if len(base.ma_knots[idx]) > 0 else 15.0]
    for xv, yv in pairs:
      if xv - gx[-1] < 4.0:
        gy[-1] = max(gy[-1], yv)
      else:
        gx.append(xv)
        gy.append(max(gy[-1], yv))
    if len(gx) >= 2 and gx[-1] < 280.0:
      slope = max(2.5, (gy[-1] - gy[-2]) / max(gx[-1] - gx[-2], 5.0))
      gx.append(280.0)
      gy.append(gy[-1] + slope * (280.0 - gx[-1]))
    knots_x[idx] = np.asarray(gx, dtype=np.float64)
    knots_y[idx] = np.asarray(gy, dtype=np.float64)

  if isinstance(hand_cal.get("hysteresis_open_vs_close"), dict):
    hm = hand_cal["hysteresis_open_vs_close"]
    for idx_h, key_h in ((2, "thumb_mcp_ip"), (3, "index"), (4, "middle"), (5, "ring"), (6, "pinky")):
      if key_h in hm and "open_to_close_ratio" in hm[key_h]:
        hyst[idx_h] = max(0.05, float(hm[key_h]["open_to_close_ratio"]))

  return EmptyCurrentModel(act_knots_deg=knots_x, ma_knots=knots_y, open_to_close_ratio=hyst)


def _fetch_camera_frame_http(
    cam: str,
    model: mujoco.MjModel,
    yam_q: np.ndarray,
    host: str = "127.0.0.1",
    port: int = 18775,
    include_depth: bool = True,
    depth_mode: str = "exact16",
    timeout: float = 5.0,
    head_pan_tilt_rad: Optional[np.ndarray] = None,
) -> CameraFrame:
  """Fetches one calibrated RGB-D frame from Robot-PC `:18775` without requiring cv2."""
  d_flag = 1 if (include_depth and cam != "base_cam") else 0
  url = (
      f"http://{host}:{port}/api/frame/{cam}"
      f"?depth={d_flag}&scale=1.0&rgb_format=jpeg&rgb_quality=85&depth_mode={depth_mode}"
  )
  with urllib.request.urlopen(url, timeout=timeout) as resp:
    buf = resp.read()
  if buf[:4] != MAGIC_FRAME:
    raise ValueError(f"Bad DBRG magic for {cam}: {buf[:4]!r}")
  hdr_len = struct.unpack(">I", buf[4:8])[0]
  hdr_start = 8
  hdr_end = hdr_start + hdr_len
  hdr = json.loads(buf[hdr_start:hdr_end].decode("utf-8"))
  rgb_len = int(hdr["rgb_bytes"])
  depth_len = int(hdr.get("depth_bytes", 0))
  rgb_bytes = buf[hdr_end : hdr_end + rgb_len]
  rgb = np.asarray(Image.open(io.BytesIO(rgb_bytes)).convert("RGB"), dtype=np.uint8)
  h, w = rgb.shape[:2]

  depth_m: Optional[np.ndarray] = None
  if d_flag and hdr.get("has_depth") and depth_len > 0:
    raw_d = zlib.decompress(buf[hdr_end + rgb_len : hdr_end + rgb_len + depth_len])
    d_scale = float(hdr.get("depth_scale") or 0.001)
    d_fmt = hdr.get("depth_format", "zlib_u16_le")
    if d_fmt == "zlib_inv8":
      inv = np.frombuffer(raw_d, dtype=np.uint8).reshape((h, w)).astype(np.float32)
      inv_scale = float(hdr.get("depth_inv8_scale", 38400.0))
      depth_m = np.where(inv > 0, (inv_scale / np.maximum(inv, 1.0)) * 0.001, 0.0).astype(np.float32)
    else:
      depth_u16 = np.frombuffer(raw_d, dtype="<u2").reshape((h, w))
      depth_m = (depth_u16.astype(np.float32) * d_scale).astype(np.float32)

  intr = hdr.get("intrinsics") or {}
  K = np.array(
      [
          [float(intr.get("fx", 500.0)), 0.0, float(intr.get("cx", w * 0.5))],
          [0.0, float(intr.get("fy", 500.0)), float(intr.get("cy", h * 0.5))],
          [0.0, 0.0, 1.0],
      ],
      dtype=np.float64,
  )
  T_base_cam = camera_pose_opencv_in_base(
      model, yam_q, cam, head_pan_tilt_rad=head_pan_tilt_rad
  )
  return CameraFrame(
      rgb=rgb,
      depth_m=depth_m,
      K=K,
      T_base_cam=T_base_cam,
      timestamp_s=float(hdr.get("timestamp", time.time())),
  )


class RealDragonbotEnv:
  """Plug-and-play physical DragonBot V0.2 environment implementing `DragonbotManipEnv`."""

  def __init__(
      self,
      bridge_host: str = "127.0.0.1",
      bridge_port: int = 18765,
      camera_host: str = "127.0.0.1",
      camera_port: int = 18775,
      max_yam_vel: float = 0.20,
      floor_clearance_m: float = 0.008,
      self_margin_m: float = 0.015,
      allow_base: bool = False,
      dry_run: bool = False,
      robot_version: RobotVersion = "v02",
      head_mode: HeadMode = "fixed_down",
  ) -> None:
    self.robot_version: RobotVersion = robot_version
    self.head_mode: HeadMode = head_mode
    self.robot_xml = get_dragonbot_xml(robot_version)
    self.bridge_host = bridge_host
    self.bridge_port = int(bridge_port)
    self.camera_host = camera_host
    self.camera_port = int(camera_port)
    self.max_yam_vel = min(float(max_yam_vel), 0.22)
    self.allow_base = bool(allow_base)
    self.dry_run = bool(dry_run)

    self.model = mujoco.MjModel.from_xml_path(str(self.robot_xml))
    self._fk_data = mujoco.MjData(self.model)
    self.guard = DragonbotCollisionGuard(
        xml_path=self.robot_xml,
        self_margin_m=self_margin_m,
        floor_clearance_m=floor_clearance_m,
    )
    self.empty_model = _load_real_empty_current_model(robot_version)
    self._hb_head_pt: Optional[np.ndarray] = (
        HEAD_FIXED_DOWN_RAD.copy() if robot_version == "v03" else None
    )

    self.bridge: Optional[TwinBridgeClient] = None
    self._lock = threading.Lock()
    self._hb_stop = threading.Event()
    self._hb_thread: Optional[threading.Thread] = None
    self._hb_active = False
    self._hb_q = ARM_POSES["home"].copy()
    self._hb_hand_q = HAND_OPEN_16.copy()
    self._hb_torque_limit_ma: Optional[list[float]] = None

    self._episode_t0: float = time.monotonic()
    self._last_step_dt: float = 0.05
    self._last_step_end_t: Optional[float] = None
    self._cam_pool = ThreadPoolExecutor(max_workers=3, thread_name_prefix="real_cam")
    self._hand_ma_hist: deque[np.ndarray] = deque(maxlen=3)
    self._prev_yam_q: Optional[np.ndarray] = None
    self._prev_obs_t: float = 0.0
    self._task_instruction: str = ""
    self._stop_requested = False

  def __enter__(self) -> "RealDragonbotEnv":
    return self

  def __exit__(self, *_exc: Any) -> None:
    try:
      self.safe_park()
    finally:
      self.close()

  def _connect_and_arm(self) -> None:
    if self.dry_run:
      return
    if self.bridge is None:
      self.bridge = TwinBridgeClient(host=self.bridge_host, port=self.bridge_port)
      self.bridge.request_connect()

    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0:
      tel = self.bridge.get_telemetry()
      if tel.connected and tel.yam_q is not None:
        break
      time.sleep(0.05)

    tel = self.bridge.get_telemetry()
    if not tel.connected or tel.yam_q is None:
      raise RuntimeError(f"Robot-PC bridge not connected on {self.bridge_host}:{self.bridge_port}")
    if tel.estop:
      raise RuntimeError(f"Hardware E-STOP active: {tel.fault}")

    q_cur = np.asarray(tel.yam_q[:6], dtype=np.float64)
    with self._lock:
      self._hb_q = q_cur.copy()
      self._hb_hand_q = HAND_OPEN_16.copy()

    if self._hb_thread is None:
      self._hb_stop.clear()
      self._hb_thread = threading.Thread(target=self._hb_loop, daemon=True)
      self._hb_thread.start()

      def _on_sig(_s: int, _f: Any) -> None:
        self._stop_requested = True

      signal.signal(signal.SIGINT, _on_sig)
      signal.signal(signal.SIGTERM, _on_sig)

    if not tel.armed:
      self.bridge.send_mode("arm", sim_arm_q=q_cur.tolist())
      t_end = time.monotonic() + 2.5
      while time.monotonic() < t_end:
        self._send_cmd_packet(q_cur, HAND_OPEN_16, None)
        time.sleep(0.035)
        if self.bridge.get_telemetry().armed:
          break
      if not self.bridge.get_telemetry().armed:
        raise RuntimeError(f"Bridge refused to arm: {self.bridge.get_telemetry().fault}")

    with self._lock:
      self._hb_active = True

  def _send_cmd_packet(
      self,
      arm_q: np.ndarray,
      hand_q16: np.ndarray,
      torque_limit_ma: Optional[list[float]] = None,
      base_vel: Optional[list[float]] = None,
  ) -> None:
    if self.dry_run or self.bridge is None:
      return
    pkt: dict[str, Any] = {
        "type": "cmd",
        "arm_q": [float(x) for x in arm_q[:6]],
        "hand_q": [float(x) for x in hand_q16[:16]],
    }
    if torque_limit_ma is not None and len(torque_limit_ma) == 7:
      pkt["hand_torque_limit_ma"] = [float(x) for x in torque_limit_ma]
    if base_vel is not None and self.allow_base:
      pkt["base_vel"] = [float(x) for x in base_vel[:3]]
    self.bridge._send_json(pkt)

  def _hb_loop(self) -> None:
    while not self._hb_stop.is_set():
      with self._lock:
        active = self._hb_active
        q = self._hb_q.copy()
        hq = self._hb_hand_q.copy()
        tlim = list(self._hb_torque_limit_ma) if self._hb_torque_limit_ma is not None else None
      if active:
        self._send_cmd_packet(q, hq, torque_limit_ma=tlim, base_vel=None)
      time.sleep(0.033)

  def _smooth_move_arm(self, q_target: np.ndarray) -> tuple[bool, float, Optional[str]]:
    q_end = np.asarray(q_target, dtype=np.float64).reshape(6)
    with self._lock:
      q_start = self._hb_q.copy()
      hq = self._hb_hand_q.copy()
      tlim = list(self._hb_torque_limit_ma) if self._hb_torque_limit_ma is not None else None

    if not self.dry_run and self.bridge is not None:
      tel = self.bridge.get_telemetry()
      if tel.yam_q is not None:
        q_start = np.asarray(tel.yam_q[:6], dtype=np.float64)

    waypoints = plan_unfold_waypoints(q_start, q_end)
    min_clear = 1.0
    cur = q_start.copy()
    for wp in waypoints:
      chk = self.guard.check_path(cur, wp, q_hand=hand_q16_real_to_mj(hq))
      min_clear = min(min_clear, chk.min_clearance_m)
      if not chk.safe:
        return True, chk.min_clearance_m, f"CollisionGuard blocked: {chk.violation}"
      cur = wp

    cur = q_start.copy()
    for wp in waypoints:
      dist = float(np.max(np.abs(wp - cur)))
      if dist < 1e-4:
        continue
      dur = max(0.05, dist / self.max_yam_vel)
      steps = max(2, int(math.ceil(dur * 30.0)))
      for k in range(1, steps + 1):
        if self._stop_requested:
          return False, min_clear, "stop_requested"
        alpha = 0.5 * (1.0 - math.cos(math.pi * k / steps))
        qk = cur + alpha * (wp - cur)
        with self._lock:
          self._hb_q = qk.copy()
        if not self.dry_run:
          time.sleep(dur / steps)
      cur = wp.copy()

    return False, min_clear, None

  def reset(self, *, task_instruction: str = "") -> Observation:
    self._task_instruction = task_instruction
    self._stop_requested = False
    self._prev_yam_q = None
    self._prev_obs_t = 0.0
    self._hand_ma_hist.clear()
    self._connect_and_arm()
    with self._lock:
      self._hb_hand_q = HAND_OPEN_16.copy()
      self._hb_torque_limit_ma = None
    # Safely unfold from home if starting folded
    blocked, _, msg = self._smooth_move_arm(ARM_POSES["unfold"])
    if blocked:
      raise RuntimeError(f"RealDragonbotEnv.reset failed: {msg}")
    self._episode_t0 = time.monotonic()
    self._last_step_dt = 0.05
    self._last_step_end_t = time.monotonic()
    return self.get_observation()

  def step(self, action: Action, duration_s: float = 0.05) -> tuple[Observation, StepInfo]:
    t_step_start = time.monotonic()
    # Exclude stationary policy think pauses (e.g., VLM gate calls > 0.5 s) from episode clock
    # so Gate-2/3/4 retry windows reflect actual physical execution time like SimDragonbotEnv.
    if not self.dry_run and self._last_step_end_t is not None:
      idle_gap = t_step_start - self._last_step_end_t
      if idle_gap > 0.5:
        self._episode_t0 += idle_gap

    info = StepInfo()
    if action.base_vel_local is not None and not self.allow_base:
      info.safety_event = "base_vel_local rejected (Base OFF stationary mode)"

    # 1. Hand command (strict safety clamps)
    if action.hand_q16 is not None:
      hq = clamp_hand_q16(action.hand_q16)
      with self._lock:
        self._hb_hand_q = hq
    elif action.hand_sliders is not None:
      hq = sliders_to_hand_q16(action.hand_sliders)
      with self._lock:
        self._hb_hand_q = hq

    if action.hand_torque_limit_ma is not None:
      tlim = np.clip(np.asarray(action.hand_torque_limit_ma, dtype=np.float64).reshape(7), 300.0, 2500.0)
      with self._lock:
        self._hb_torque_limit_ma = tlim.tolist()

    # Scale per-step velocity budget by actual step loop period (clamped <= 0.18 s for normal
    # 20 Hz steps, while honoring larger explicit duration_s) so HTTP camera fetches do not
    # throttle the arm to 0.04 rad/s and cause skill timeouts mid-descent.
    dt_eff = max(float(duration_s), min(self._last_step_dt, 0.18), 0.02)

    # 1b. V0.3 Head Pan-Tilt (rate-limited when active; locked at HEAD_FIXED_DOWN_RAD in fixed_down)
    if self._hb_head_pt is not None:
      if self.head_mode == "fixed_down":
        self._hb_head_pt = HEAD_FIXED_DOWN_RAD.copy()
      elif action.head_pan_tilt_target is not None:
        pt_tgt = clamp_head_pan_tilt(action.head_pan_tilt_target)
        max_h_step = HEAD_MAX_VEL_RAD_S * dt_eff
        dh = pt_tgt - self._hb_head_pt
        max_dh = float(np.max(np.abs(dh)))
        self._hb_head_pt = (
            self._hb_head_pt + dh * (max_h_step / max_dh) if max_dh > max_h_step else pt_tgt.copy()
        )

    # 2. YAM arm command (rate-limited & CollisionGuard-gated)
    if action.yam_q_target is not None:
      with self._lock:
        q_cur = self._hb_q.copy()
        hq_cur = self._hb_hand_q.copy()
      q_tgt = np.asarray(action.yam_q_target, dtype=np.float64).reshape(6)
      max_step = self.max_yam_vel * dt_eff
      delta = q_tgt - q_cur
      max_d = float(np.max(np.abs(delta)))
      if max_d > max_step:
        q_next = q_cur + delta * (max_step / max_d)
      else:
        q_next = q_tgt.copy()

      chk = self.guard.check_path(q_cur, q_next, q_hand=hand_q16_real_to_mj(hq_cur))
      info.min_clearance_m = chk.min_clearance_m
      if not chk.safe:
        info.collision_blocked = True
        info.safety_event = chk.violation
      else:
        with self._lock:
          self._hb_q = q_next.copy()

    # Fetch requested cameras while heartbeat streams q_next, then sleep only remaining dt.
    obs = self.get_observation(cameras=action.request_cameras)
    if not self.dry_run:
      rem = float(duration_s) - (time.monotonic() - t_step_start)
      if rem > 0.002:
        time.sleep(rem)
      t_step_end = time.monotonic()
      self._last_step_dt = max(float(duration_s), t_step_end - t_step_start)
      self._last_step_end_t = t_step_end

    info.hand_net_contact_ma = self.empty_model.net_contact_ma(obs.hand_currents_ma, obs.hand_actuations_deg)
    if obs.hand_latched:
      info.safety_event = "hand_overcurrent_latched"
    return obs, info

  def get_observation(self, cameras: tuple[str, ...] = ("head_cam", "wrist_cam", "base_cam")) -> Observation:
    now = time.monotonic()
    elapsed_s = max(0.0, now - self._episode_t0)
    if self.dry_run or self.bridge is None:
      with self._lock:
        yam_q = self._hb_q.copy()
      yam_dq = np.zeros(6, dtype=np.float64)
      hand_act = np.zeros(7, dtype=np.float64)
      hand_ma = np.zeros(7, dtype=np.float64)
      hand_tmp = np.full(7, 28.0, dtype=np.float64)
      latched = False
      cam_dict: dict[str, CameraFrame] = {}
      return Observation(
          timestamp_s=elapsed_s,
          yam_q=yam_q,
          yam_dq=yam_dq,
          hand_actuations_deg=hand_act,
          hand_currents_ma=hand_ma,
          hand_temps_c=hand_tmp,
          hand_latched=latched,
          cameras=cam_dict,
          base_pose_world=None,
          task_instruction=self._task_instruction,
          head_pan_tilt_rad=self._hb_head_pt.copy() if self._hb_head_pt is not None else None,
      )

    tel = self.bridge.get_telemetry()
    yam_q = np.asarray(tel.yam_q[:6], dtype=np.float64) if tel.yam_q is not None else self._hb_q.copy()
    if self._prev_yam_q is not None and (now - self._prev_obs_t) > 1e-4:
      yam_dq = (yam_q - self._prev_yam_q) / (now - self._prev_obs_t)
    else:
      yam_dq = np.zeros(6, dtype=np.float64)
    self._prev_yam_q = yam_q.copy()
    self._prev_obs_t = now

    hand_act = np.asarray(tel.hand_actuations[:7], dtype=np.float64) if tel.hand_actuations else np.zeros(7)
    hand_ma_raw = np.asarray(tel.hand_currents_ma[:7], dtype=np.float64) if tel.hand_currents_ma else np.zeros(7)
    # 3-sample median rejects single-frame 20-40 ms Feetech acceleration inrush spikes so
    # admittance does not snap fingers open mid-grasp (Robot-PC bridge still enforces raw HW latch).
    self._hand_ma_hist.append(hand_ma_raw)
    if len(self._hand_ma_hist) >= 3:
      hand_ma = np.median(np.stack(list(self._hand_ma_hist), axis=0), axis=0)
    else:
      hand_ma = hand_ma_raw
    hand_tmp = np.asarray(tel.hand_temps_c[:7], dtype=np.float64) if tel.hand_temps_c else np.full(7, 28.0)
    latched = bool(
        tel.hand_latched
        or (tel.fault and ("overcurrent" in tel.fault.lower() or "overtemp" in tel.fault.lower()))
    )

    cam_dict = {}
    if len(cameras) == 1:
      cam = cameras[0]
      cam_dict[cam] = _fetch_camera_frame_http(
          cam=cam,
          model=self.model,
          yam_q=yam_q,
          host=self.camera_host,
          port=self.camera_port,
          head_pan_tilt_rad=self._hb_head_pt,
      )
    elif len(cameras) > 1:
      futs = {
          cam: self._cam_pool.submit(
              _fetch_camera_frame_http,
              cam=cam,
              model=self.model,
              yam_q=yam_q,
              host=self.camera_host,
              port=self.camera_port,
              head_pan_tilt_rad=self._hb_head_pt,
          )
          for cam in cameras
      }
      for cam, fut in futs.items():
        cam_dict[cam] = fut.result()

    return Observation(
        timestamp_s=elapsed_s,
        yam_q=yam_q,
        yam_dq=yam_dq,
        hand_actuations_deg=hand_act,
        hand_currents_ma=hand_ma,
        hand_temps_c=hand_tmp,
        hand_latched=latched,
        cameras=cam_dict,
        base_pose_world=None,
        task_instruction=self._task_instruction,
        head_pan_tilt_rad=self._hb_head_pt.copy() if self._hb_head_pt is not None else None,
    )

  def get_env_info(self) -> dict[str, Any]:
    """Returns bridge-derived `env_info` dict passed to `GraspPolicy.reset()`."""
    i_latch = 1500.0
    if not self.dry_run and self.bridge is not None:
      tel = self.bridge.get_telemetry()
      if tel.connected and tel.max_hand_current_ma > 0:
        i_latch = float(tel.max_hand_current_ma)
    return {
        "regime": "real_2300" if i_latch >= 2000.0 else "real_1500",
        "i_latch_ma": i_latch,
        # Stock aero_hand_node does not enforce /right/torque_limit in firmware yet; keep
        # software anti-windup proportional admittance active to prevent sustained >2300 mA latches.
        "allow_torque_limit": False,
        "max_yam_vel": self.max_yam_vel,
        "robot_version": self.robot_version,
        "head_mode": self.head_mode,
    }

  def safe_park(self) -> None:
    """Drop-proof safe park: open hand -> transit via unfold -> park to home [0..0]."""
    with self._lock:
      self._hb_hand_q = HAND_OPEN_16.copy()
      self._hb_torque_limit_ma = None
    if not self.dry_run:
      time.sleep(0.4)
    self.guard.set_margins(floor_clearance_m=0.015)
    self._smooth_move_arm(ARM_POSES["unfold"])
    self._smooth_move_arm(ARM_POSES["home"])

  def close(self) -> None:
    with self._lock:
      self._hb_active = False
    self._hb_stop.set()
    if self._hb_thread is not None:
      self._hb_thread.join(timeout=1.5)
      self._hb_thread = None
    if self.bridge is not None:
      self.bridge.send_mode("disarm")
      time.sleep(0.1)
      self.bridge.close()
      self.bridge = None
    self._cam_pool.shutdown(wait=False)

"""Simulation-side MuJoCo Studio plugin for the true 2-car Garage Digital Twin (v4)."""

from __future__ import annotations

from collections import deque
import json
import math
from pathlib import Path
import socket
import sys
import threading
import time
from typing import Any

import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin

_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _DIR.parents[1]
_HW_DIR = _REPO_ROOT / "scripts" / "hardware"
for _p in (str(_DIR), str(_HW_DIR)):
  if _p not in sys.path:
    sys.path.insert(0, _p)

from garage_layout import (
    ARENA_CENTER_XY,
    DESK_DEPTH,
    DESK_LEN,
    DESK_X,
    DESK_Y,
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
from vive_tracker_reader import (
    DEFAULT_CALIB_PATH,
    GarageFrameCalibration,
    MockTrackerReader,
    SurviveTrackerReader,
    fuse_dual_tracker_base_pose,
    pair_watchman_dongles,
    quat_from_z_yaw,
    quat_to_euler_deg,
    rotate_vec_z,
)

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

  south_layout: int = 1
  server_tier: int = 2
  show_bmw: bool = True
  show_zones: bool = True
  show_vive_fov: bool = True
  show_towel: bool = False
  smooth_transition: bool = True

  current_stage: int = 0
  target_stage: int = 0
  transition_t: float = 1.0
  tour_running: bool = False
  tour_hold_timer: float = 0.0

  calib_running: bool = False
  calib_t: float = 0.0
  calib_phase: str = "DOCKED BY GREY DESK"
  manual_vx: float = 0.0
  manual_vy: float = 0.0
  manual_wz: float = 0.0
  base_cmd_x: float = 1.66
  base_cmd_y: float = 0.40
  base_cmd_th: float = math.pi * 0.5

  mocap_ids: dict[str, int] | None = None
  from_layout: dict[str, Pose6D] | None = None
  to_layout: dict[str, Pose6D] | None = None
  from_robot: tuple[float, float, float] = (1.66, 0.40, math.pi * 0.5)
  to_robot: tuple[float, float, float] = (1.66, 0.40, math.pi * 0.5)
  qpos_base_ids: tuple[int, int, int] = (0, 1, 2)
  act_base_ids: tuple[int, int, int] = (0, 1, 2)
  act_arm_ids: tuple[int, ...] = ()
  qpos_arm_ids: tuple[int, ...] = ()
  needs_robot_snap: bool = True
  last_sim_time: float = 0.0

  # Live HTC Vive tracking state (class-level defaults for Studio --hot_reload)
  vive_source: str = "direct_usb"
  vive_active_source: str = ""
  vive_drive_robot_base: bool = True
  vive_show_trail: bool = True
  vive_show_lh: bool = True
  vive_reader: Any = None
  vive_udp_sock: socket.socket | None = None
  vive_mirror_sock: socket.socket | None = None
  vive_calib: GarageFrameCalibration | None = None
  vive_calib_mtime: float = 0.0
  vive_last_raw_snap: dict[str, Any] | None = None
  vive_last_udp_wall: float = 0.0
  vive_last_tel_wall: float = 0.0
  vive_last_mirror_wall: float = 0.0
  vive_last_file_wall: float = 0.0
  vive_calib_msg: str = ""
  vive_mocap_trackers: tuple[int, ...] = ()
  vive_mocap_lh: tuple[int, ...] = ()
  vive_mocap_trail: tuple[int, ...] = ()
  vive_mocap_fused: int = -1
  vive_trail_pts: Any = None
  vive_last_trail_pt: tuple[float, float, float] | None = None
  vive_pairing_active: bool = False

  def _ensure_vive_calib(self) -> GarageFrameCalibration:
    try:
      mtime = DEFAULT_CALIB_PATH.stat().st_mtime if DEFAULT_CALIB_PATH.exists() else 0.0
    except OSError:
      mtime = 0.0
    if self.vive_calib is None or (mtime > 0.0 and mtime != self.vive_calib_mtime):
      self.vive_calib = GarageFrameCalibration.load(DEFAULT_CALIB_PATH)
      self.vive_calib_mtime = mtime
    return self.vive_calib

  def _wood_desk_anchor_pos(self) -> tuple[float, float, float]:
    """Current wooden command desk surface point beside the laptop (matching IMG_8149)."""
    layout = self._layout_for(self.target_stage)
    wd = layout["wood_desk"]
    off = rotate_vec_z((0.06, -0.06, 0.785), math.radians(wd.yaw))
    return (wd.x + off[0], wd.y + off[1], wd.z + off[2])

  def _stop_vive_backend(self) -> None:
    if self.vive_reader is not None:
      try:
        self.vive_reader.stop()
      except Exception:
        pass
      self.vive_reader = None
    if self.vive_udp_sock is not None:
      try:
        self.vive_udp_sock.close()
      except Exception:
        pass
      self.vive_udp_sock = None
    self.vive_active_source = ""

  def _ensure_vive_backend(self) -> None:
    if self.vive_source == self.vive_active_source:
      return
    self._stop_vive_backend()
    self.vive_last_raw_snap = None
    src = self.vive_source
    if src == "off":
      self.vive_active_source = "off"
      return
    if src == "direct_usb":
      try:
        reader = SurviveTrackerReader()
        reader.start()
        self.vive_reader = reader
        self.vive_active_source = "direct_usb"
      except Exception as exc:
        self.vive_last_raw_snap = {
            "timestamp": time.time(),
            "status": f"USB INIT ERROR: {exc}",
            "trackers": [],
            "lighthouses": [],
        }
        self.vive_active_source = "direct_usb"
    elif src == "udp":
      try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", 19876))
        sock.setblocking(False)
        self.vive_udp_sock = sock
        self.vive_active_source = "udp"
      except Exception as exc:
        self.vive_last_raw_snap = {
            "timestamp": time.time(),
            "status": f"UDP BIND ERROR (:19876): {exc}",
            "trackers": [],
            "lighthouses": [],
        }
        self.vive_active_source = "udp"
    elif src in ("mock_desk", "mock_dual"):
      reader = MockTrackerReader(dual_mode=(src == "mock_dual"))
      reader.start()
      self.vive_reader = reader
      self.vive_active_source = src
      # Auto-anchor mock cleanly to wood desk (single) or arena center (dual)
      calib = self._ensure_vive_calib()
      if src == "mock_desk":
        dp = self._wood_desk_anchor_pos()
        calib.tx, calib.ty, calib.tz = dp[0], dp[1], dp[2]
        calib.yaw_offset_deg = 0.0
        calib.anchor_name = "mock_wood_desk"
      else:
        acx, acy, _, _ = arena_bounds_for_layout(self.south_layout)
        calib.tx, calib.ty, calib.tz = acx, acy, 0.0
        calib.yaw_offset_deg = 0.0
        calib.anchor_name = "mock_arena_2x"

  def _poll_vive_snapshot(self) -> dict[str, Any]:
    self._ensure_vive_backend()
    if self.vive_source == "off":
      return {"timestamp": time.time(), "status": "OFF", "trackers": [], "lighthouses": []}
    if self.vive_reader is not None:
      snap = self.vive_reader.get_snapshot()
      self.vive_last_raw_snap = snap
      return snap
    if self.vive_udp_sock is not None:
      latest_bytes = None
      while True:
        try:
          pkt, _ = self.vive_udp_sock.recvfrom(65535)
          latest_bytes = pkt
        except BlockingIOError:
          break
        except OSError:
          break
      if latest_bytes is not None:
        try:
          raw = json.loads(latest_bytes.decode("utf-8"))
          self.vive_last_udp_wall = time.time()
          self.vive_last_raw_snap = {
              "timestamp": float(raw.get("timestamp", self.vive_last_udp_wall)),
              "status": str(raw.get("status", "UDP STREAM")),
              "trackers": list(raw.get("trackers_raw", [])),
              "lighthouses": list(raw.get("lighthouses_raw", [])),
          }
        except Exception:
          pass
      if self.vive_last_raw_snap is not None and (time.time() - self.vive_last_udp_wall) < 2.0:
        return self.vive_last_raw_snap
      return {
          "timestamp": time.time(),
          "status": "UDP WAITING on 127.0.0.1:19876 (run vive_tracker_reader.py)",
          "trackers": [],
          "lighthouses": [],
      }
    return self.vive_last_raw_snap or {
        "timestamp": time.time(),
        "status": "NO BACKEND",
        "trackers": [],
        "lighthouses": [],
    }

  def _update_live_vive_scene(self, data: mujoco.MjData) -> tuple[dict[str, Any], list[dict[str, Any]], Any]:
    snap = self._poll_vive_snapshot()
    calib = self._ensure_vive_calib()
    raw_trackers = snap.get("trackers", [])
    raw_lhs = snap.get("lighthouses", [])

    # Auto-anchor Tracker 0 onto wooden desk on very first optical lock if uncalibrated
    first_valid = next((t for t in raw_trackers if t.get("tracking_valid")), None)
    if first_valid is not None and calib.anchor_name == "uncalibrated":
      dp = self._wood_desk_anchor_pos()
      calib.anchor_tracker_to_garage_pose(
          tuple(first_valid["pos"]),
          tuple(first_valid["quat"]),
          target_pos_g=dp,
          target_yaw_deg=None,
          anchor_name="auto_wood_desk",
      )

    trackers_g: list[dict[str, Any]] = []
    for t in raw_trackers:
      tg = dict(t)
      if t.get("tracking_valid"):
        pg, qg = calib.transform_pose(tuple(t["pos"]), tuple(t["quat"]))
        tg["pos"] = list(pg)
        tg["quat"] = list(qg)
        tg["euler_deg"] = list(quat_to_euler_deg(qg))
      else:
        dp = self._wood_desk_anchor_pos()
        tg["pos"] = list(dp)
        tg["quat"] = [1.0, 0.0, 0.0, 0.0]
        tg["euler_deg"] = [0.0, 0.0, 0.0]
      trackers_g.append(tg)

    # Update live tracker mocap bodies (up to 4): show all LOCKED trackers on slots 0..3;
    # if none are locked yet, show a single desk preview puck on slot 0.
    valid_trackers_g = [t for t in trackers_g if t.get("tracking_valid")]
    for idx, mid in enumerate(self.vive_mocap_trackers):
      if idx < len(valid_trackers_g):
        data.mocap_pos[mid] = valid_trackers_g[idx]["pos"]
        data.mocap_quat[mid] = valid_trackers_g[idx]["quat"]
      elif idx == 0 and not valid_trackers_g and trackers_g:
        data.mocap_pos[mid] = trackers_g[0]["pos"]
        data.mocap_quat[mid] = trackers_g[0]["quat"]
      else:
        data.mocap_pos[mid] = [0.0, 0.0, -5.0]
        data.mocap_quat[mid] = [1.0, 0.0, 0.0, 0.0]

    # Update 3D motion trail behind primary locked tracker
    if self.vive_trail_pts is None:
      self.vive_trail_pts = deque(maxlen=max(1, len(self.vive_mocap_trail)))
    if self.vive_show_trail and valid_trackers_g:
      p0 = tuple(valid_trackers_g[0]["pos"])
      if self.vive_last_trail_pt is None or math.dist(p0, self.vive_last_trail_pt) >= 0.025:
        self.vive_trail_pts.append(p0)
        self.vive_last_trail_pt = p0
    for idx, mid in enumerate(self.vive_mocap_trail):
      if self.vive_show_trail and idx < len(self.vive_trail_pts):
        data.mocap_pos[mid] = list(self.vive_trail_pts[idx])
      else:
        data.mocap_pos[mid] = [0.0, 0.0, -5.0]

    # Update detected Base Station 2.0 markers
    valid_lhs = [lh for lh in raw_lhs if lh.get("tracking_valid")]
    for idx, mid in enumerate(self.vive_mocap_lh):
      if self.vive_show_lh and idx < len(valid_lhs):
        pg, qg = calib.transform_pose(tuple(valid_lhs[idx]["pos"]), tuple(valid_lhs[idx]["quat"]))
        data.mocap_pos[mid] = list(pg)
        data.mocap_quat[mid] = list(qg)
      else:
        data.mocap_pos[mid] = [0.0, 0.0, -5.0]
        data.mocap_quat[mid] = [1.0, 0.0, 0.0, 0.0]

    base_est = fuse_dual_tracker_base_pose(trackers_g, calib)
    if self.vive_mocap_fused >= 0:
      if base_est.valid and base_est.mode == "DUAL_TRACKER" and len(valid_trackers_g) >= 2:
        pa, pb = valid_trackers_g[0]["pos"], valid_trackers_g[1]["pos"]
        mid_z = 0.5 * (pa[2] + pb[2])
        data.mocap_pos[self.vive_mocap_fused] = [0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1]), mid_z]
        data.mocap_quat[self.vive_mocap_fused] = list(quat_from_z_yaw(base_est.yaw_rad))
      else:
        data.mocap_pos[self.vive_mocap_fused] = [0.0, 0.0, -5.0]
        data.mocap_quat[self.vive_mocap_fused] = [1.0, 0.0, 0.0, 0.0]
    return snap, trackers_g, base_est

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

    def _collect_mocap(prefix: str, count: int) -> tuple[int, ...]:
      ids = []
      for i in range(count):
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{prefix}{i}")
        if bid >= 0 and model.body_mocapid[bid] >= 0:
          ids.append(int(model.body_mocapid[bid]))
      return tuple(ids)

    self.vive_mocap_trackers = _collect_mocap("live_vive_tracker_", 4)
    self.vive_mocap_lh = _collect_mocap("live_vive_lh_", 4)
    self.vive_mocap_trail = _collect_mocap("live_vive_trail_", 12)
    bid_fused = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "live_vive_fused_pose")
    self.vive_mocap_fused = int(model.body_mocapid[bid_fused]) if (bid_fused >= 0 and model.body_mocapid[bid_fused] >= 0) else -1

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

  @messages.handler
  def on_vive_source(self, snapshot: user_messages.ViveSourceSnapshot) -> None:
    self.vive_source = str(snapshot.source)
    self.vive_drive_robot_base = bool(snapshot.drive_robot_base)
    self.vive_show_trail = bool(snapshot.show_live_trail)
    self.vive_show_lh = bool(snapshot.show_live_lh)
    calib = self._ensure_vive_calib()
    if abs(calib.yaw_offset_deg - float(snapshot.yaw_offset_deg)) > 1e-4:
      # Rotate around Tracker 0's current position if locked so the anchor stays pinned!
      raw = self.vive_last_raw_snap or {}
      first_valid = next((t for t in raw.get("trackers", []) if t.get("tracking_valid")), None)
      if first_valid is not None:
        cur_pg, _ = calib.transform_pose(tuple(first_valid["pos"]), tuple(first_valid["quat"]))
        calib.yaw_offset_deg = float(snapshot.yaw_offset_deg)
        calib.anchor_tracker_to_garage_pose(
            tuple(first_valid["pos"]),
            tuple(first_valid["quat"]),
            target_pos_g=cur_pg,
            target_yaw_deg=None,
            anchor_name=calib.anchor_name,
        )
      else:
        calib.yaw_offset_deg = float(snapshot.yaw_offset_deg)
    self._ensure_vive_backend()

  @messages.handler
  def on_vive_anchor(self, event: user_messages.ViveAnchorEvent) -> None:
    action = str(event.action)
    calib = self._ensure_vive_calib()
    if action == "clear_trail":
      if self.vive_trail_pts is not None:
        self.vive_trail_pts.clear()
      self.vive_last_trail_pt = None
      return
    if action == "pair_dongles":
      if self.vive_pairing_active:
        return
      self.vive_pairing_active = True
      prev_src = self.vive_source if self.vive_source != "off" else "direct_usb"
      self.vive_source = "off"
      self._stop_vive_backend()
      self.vive_calib_msg = "Pairing idle dongle (12s) — hold Tracker button 2s until BLINKING BLUE!"

      def _run_pair() -> None:
        try:
          rc = pair_watchman_dongles(timeout_s=12.0, idle_only=True)
          if rc == 0:
            self.vive_calib_msg = "Paired OK! Reconnecting Direct USB..."
          else:
            self.vive_calib_msg = "Pair timeout — hold Tracker button 2s (blinking blue) and retry."
        except Exception as exc:
          self.vive_calib_msg = f"Pair error: {exc}"
        finally:
          self.vive_source = prev_src
          self.vive_active_source = ""
          self.vive_pairing_active = False

      threading.Thread(target=_run_pair, daemon=True).start()
      return
    if action == "resolve_lh":
      try:
        cfg_p = Path.home() / ".config" / "libsurvive" / "config.json"
        if cfg_p.exists():
          cfg_p.unlink()
        self._stop_vive_backend()
        self.vive_active_source = ""
        self.vive_calib_msg = "Cleared libsurvive cache — re-solving Base Stations (~15s)..."
      except Exception as exc:
        self.vive_calib_msg = f"Re-solve error: {exc}"
      return
    if action == "save_calib":
      try:
        calib.save(DEFAULT_CALIB_PATH)
        self.vive_calib_mtime = DEFAULT_CALIB_PATH.stat().st_mtime
        self.vive_calib_msg = f"Saved -> {DEFAULT_CALIB_PATH.name}"
      except Exception as exc:
        self.vive_calib_msg = f"Save failed: {exc}"
      return
    if action == "reset":
      calib.tx = calib.ty = calib.tz = 0.0
      calib.yaw_offset_deg = 0.0
      calib.anchor_name = "raw_survive"
      self.vive_calib_msg = "Reset to raw libsurvive frame"
      if self.vive_trail_pts is not None:
        self.vive_trail_pts.clear()
      return

    raw = self.vive_last_raw_snap or {}
    first_valid = next((t for t in raw.get("trackers", []) if t.get("tracking_valid")), None)
    if first_valid is None:
      self.vive_calib_msg = "Wait for tracker LOCK before zeroing"
      return

    p_s = tuple(first_valid["pos"])
    q_s = tuple(first_valid["quat"])
    if action == "wood_desk":
      dp = self._wood_desk_anchor_pos()
      calib.anchor_tracker_to_garage_pose(p_s, q_s, dp, target_yaw_deg=None, anchor_name="wood_desk")
      self.vive_calib_msg = f"Anchored to Wood Desk ({dp[0]:+.2f}, {dp[1]:+.2f}, {dp[2]:.2f}m)"
    elif action == "arena_center":
      acx, acy, _, _ = arena_bounds_for_layout(self.south_layout)
      calib.anchor_tracker_to_garage_pose(p_s, q_s, (acx, acy, 0.03), target_yaw_deg=0.0, anchor_name="arena_center")
      self.vive_calib_msg = f"Anchored to Arena ({acx:+.2f}, {acy:+.2f}, 0.03m)"
    elif action == "dragonbot_base":
      target = (self.base_cmd_x, self.base_cmd_y, 0.36)
      calib.anchor_tracker_to_garage_pose(p_s, q_s, target, target_yaw_deg=math.degrees(self.base_cmd_th), anchor_name="dragonbot_base")
      self.vive_calib_msg = f"Anchored to DragonBot ({target[0]:+.2f}, {target[1]:+.2f}m)"
    elif action == "desk_edge_2pt":
      valid_raw = [t for t in raw.get("trackers", []) if t.get("tracking_valid")]
      if len(valid_raw) < 2:
        self.vive_calib_msg = "Need BOTH trackers LOCKED on opposite ends of the 199.5cm desk edge"
        return
      p1 = tuple(valid_raw[0]["pos"])
      p2 = tuple(valid_raw[1]["pos"])
      dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
      dist_m = math.sqrt(dx * dx + dy * dy + dz * dz)
      horiz_m = math.hypot(dx, dy)
      if horiz_m < 0.20:
        self.vive_calib_msg = f"Trackers too close ({dist_m*100:.1f}cm) for desk-edge alignment"
        return
      # Align vector (p1 -> p2) along Garage +Y (North, +90 deg) along standing desk front edge,
      # and auto-disambiguate the 180-deg sign flip so solved Base Stations lie inside the garage (West of East desk).
      vec_yaw = math.atan2(dy, dx)
      yaw_off_rad = math.atan2(math.sin(math.pi * 0.5 - vec_yaw), math.cos(math.pi * 0.5 - vec_yaw))
      mid_s = (0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1]), 0.5 * (p1[2] + p2[2]))
      front_x = DESK_X - DESK_DEPTH * 0.5 + 0.035  # ~3.5cm in from front edge (x ≈ +2.015m)
      valid_lhs = [lh for lh in raw.get("lighthouses", []) if lh.get("tracking_valid")]
      if valid_lhs:
        rmid_a = rotate_vec_z(mid_s, yaw_off_rad)
        tx_a = front_x - rmid_a[0]
        mean_lh_x = sum(rotate_vec_z(tuple(lh["pos"]), yaw_off_rad)[0] + tx_a for lh in valid_lhs) / len(valid_lhs)
        if mean_lh_x > front_x:
          yaw_off_rad = math.atan2(math.sin(yaw_off_rad + math.pi), math.cos(yaw_off_rad + math.pi))
      calib.yaw_offset_deg = math.degrees(yaw_off_rad)
      rmid = rotate_vec_z(mid_s, yaw_off_rad)
      layout = self._layout_for(self.target_stage)
      desk_z = layout["desk_top"].z + 0.018 + 0.022  # exact tabletop surface + puck center
      calib.tx = front_x - rmid[0]
      calib.ty = DESK_Y - rmid[1]
      calib.tz = desk_z - rmid[2]
      calib.anchor_name = "desk_199.5cm_edge"
      err_mm = (dist_m - DESK_LEN) * 1000.0
      dz_mm = abs(dz) * 1000.0
      self.vive_calib_msg = (
          f"Desk 2-pt aligned! Measured={dist_m*100:.2f}cm vs {DESK_LEN*100:.1f}cm "
          f"(err {err_mm:+.1f}mm, dZ={dz_mm:.1f}mm, yaw={calib.yaw_offset_deg:+.1f}deg)"
      )

    if self.vive_trail_pts is not None:
      self.vive_trail_pts.clear()
    self.vive_last_trail_pt = None

  @messages.handler
  def on_exit(self, event: messages.ExitEvent) -> None:
    del event
    self._stop_vive_backend()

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

    # Update live HTC Vive trackers, base stations, and 3D motion trail
    vive_snap, vive_trackers_g, vive_base_est = self._update_live_vive_scene(data)

    arm_cmd = _ARM_READY if self.target_stage >= 4 else _ARM_STOWED
    if self.vive_drive_robot_base and vive_base_est.valid:
      self.calib_running = False
      self.tour_running = False
      # Gentle room bounds only so real Vive trajectory is faithfully mirrored
      self.base_cmd_x = max(-2.75, min(2.35, float(vive_base_est.x)))
      self.base_cmd_y = max(-2.75, min(2.75, float(vive_base_est.y)))
      self.base_cmd_th = float(vive_base_est.yaw_rad)
      self.calib_phase = f"LIVE VIVE ({vive_base_est.mode})"
    elif self.calib_running and self.transition_t >= 1.0 and self.target_stage >= NUM_STAGES - 1:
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
      self.calib_phase = "DOCKED BY GREY DESK" if self.target_stage <= 3 else (
          "PARKING DOCK" if self.target_stage == 4 else "READY IN VIVE ARENA"
      )

    ax, ay, ath = self.act_base_ids
    data.ctrl[ax], data.ctrl[ay], data.ctrl[ath] = self.base_cmd_x, self.base_cmd_y, self.base_cmd_th
    for idx, qval in enumerate(arm_cmd):
      if idx < len(self.act_arm_ids):
        data.ctrl[self.act_arm_ids[idx]] = qval
    if model.nu >= 16:
      data.ctrl[9:16] = _HAND_OPEN

    # Mirror live Vive + fused base telemetry at ~100 Hz over UDP :19877 & 10 Hz /tmp file
    # so external calibration/verification scripts share the exact live Studio feed.
    now_wall = time.time()
    if now_wall - self.vive_last_mirror_wall >= 0.01:
      self.vive_last_mirror_wall = now_wall
      calib = self._ensure_vive_calib()
      mirror_payload = {
          "wall_time": now_wall,
          "status": str(vive_snap.get("status", "")),
          "anchor_name": calib.anchor_name,
          "yaw_offset_deg": calib.yaw_offset_deg,
          "drive_robot_base": self.vive_drive_robot_base,
          "base_mount_a": list(calib.base_mount_a),
          "base_mount_b": list(calib.base_mount_b),
          "tracker_roles": dict(calib.tracker_roles),
          "trackers_garage": vive_trackers_g,
          "trackers_raw": vive_snap.get("trackers", []),
          "num_lighthouses": sum(1 for lh in vive_snap.get("lighthouses", []) if lh.get("tracking_valid")),
          "base_est": {
              "valid": bool(vive_base_est.valid),
              "mode": str(vive_base_est.mode),
              "x": float(vive_base_est.x),
              "y": float(vive_base_est.y),
              "z": float(vive_base_est.z),
              "yaw_rad": float(vive_base_est.yaw_rad),
              "yaw_deg": float(vive_base_est.yaw_deg),
              "baseline_measured_m": float(vive_base_est.baseline_measured_m),
              "baseline_expected_m": float(vive_base_est.baseline_expected_m),
              "baseline_err_mm": float(vive_base_est.baseline_err_mm),
              "tracker_a_id": str(vive_base_est.tracker_a_id),
              "tracker_b_id": str(vive_base_est.tracker_b_id),
          },
      }
      try:
        if self.vive_mirror_sock is None:
          self.vive_mirror_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        raw_bytes = json.dumps(mirror_payload).encode("utf-8")
        self.vive_mirror_sock.sendto(raw_bytes, ("127.0.0.1", 19877))
        if now_wall - self.vive_last_file_wall >= 0.10:
          self.vive_last_file_wall = now_wall
          tmp_p = Path("/tmp/dragonbot_vive_live.json.tmp")
          dst_p = Path("/tmp/dragonbot_vive_live.json")
          tmp_p.write_bytes(raw_bytes)
          tmp_p.replace(dst_p)
      except Exception:
        pass

    # Publish live Vive telemetry snapshot to viewer at ~20 Hz
    if now_wall - self.vive_last_tel_wall >= 0.05:
      self.vive_last_tel_wall = now_wall
      calib = self._ensure_vive_calib()
      t_items = tuple(
          user_messages.ViveTrackerTelemetry(
              name=str(t["name"]),
              serial=str(t.get("serial", "")),
              tracking_valid=bool(t.get("tracking_valid", False)),
              x=float(t["pos"][0]),
              y=float(t["pos"][1]),
              z=float(t["pos"][2]),
              roll_deg=float(t["euler_deg"][0]),
              pitch_deg=float(t["euler_deg"][1]),
              yaw_deg=float(t["euler_deg"][2]),
              hz=float(t.get("hz", 0.0)),
              battery_pct=int(t.get("battery_pct", 0)),
              charging=bool(t.get("charging", False)),
          )
          for t in vive_trackers_g[:4]
      )
      n_lh = sum(1 for lh in vive_snap.get("lighthouses", []) if lh.get("tracking_valid"))
      self.handle.send_to_viewer(
          user_messages.ViveTelemetrySnapshot(
              source=self.vive_source,
              status=str(vive_snap.get("status", "")),
              anchor_name=calib.anchor_name,
              yaw_offset_deg=calib.yaw_offset_deg,
              drive_robot_base=self.vive_drive_robot_base,
              num_lighthouses=n_lh,
              trackers=t_items,
              base_valid=bool(vive_base_est.valid),
              base_mode=str(vive_base_est.mode),
              base_x=float(vive_base_est.x),
              base_y=float(vive_base_est.y),
              base_yaw_deg=float(vive_base_est.yaw_deg),
              baseline_measured_cm=float(vive_base_est.baseline_measured_m * 100.0),
              baseline_err_mm=float(vive_base_est.baseline_err_mm),
              calib_saved_msg=self.vive_calib_msg,
          )
      )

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

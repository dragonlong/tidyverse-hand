#!/usr/bin/env python3
"""Collision-guarded, settle-gated automated hand-eye RGB-D sweep for DragonBot V0.2.

Runs in the MacBook Studio venv (`PY_MJ`, with `mujoco` + `DragonbotCollisionGuard`),
owns the single `:18765` Robot-PC bridge connection with a continuous 20 Hz heartbeat,
and captures lossless PNG + exact16 (1 mm) aligned depth directly from `:18775`.

Outputs standard `session.json` + `rgb_XXX.png` + `depth_XXX.npy` compatible with
`scripts/calibration/calibrate_hand_eye.py solve` and `verify-overlay`.

Safety guarantees:
  - Mobile base is NEVER commanded (`base_vel=None`); run Robot-PC WITHOUT `--with-base`.
  - Every waypoint & pairwise transition is pre-validated by `DragonbotCollisionGuard`.
  - Smooth cosine-ramped joint interpolation (`<= 0.22 rad/s`).
  - Background 20 Hz bridge heartbeat stays alive throughout HTTP PNG+depth fetches.
  - `try / except / finally` + `SIGINT`/`SIGTERM` ALWAYS parks YAM smoothly to `[0..0]`.

Usage:
  # Offline collision & FOV dry-run (zero hardware):
  $PY_MJ scripts/calibration/sweep_hand_eye.py --mode head_cam --dry-run
  $PY_MJ scripts/calibration/sweep_hand_eye.py --mode wrist_cam --dry-run

  # Live automated capture:
  $PY_MJ scripts/calibration/sweep_hand_eye.py --mode head_cam --out-dir logs/hand_eye/head_cam
  $PY_MJ scripts/calibration/sweep_hand_eye.py --mode wrist_cam --out-dir logs/hand_eye/wrist_cam
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import signal
import struct
import sys
import threading
import time
from typing import Any
import urllib.request
import zlib

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

DRAGONBOT_XML = REPO_ROOT / "simulation" / "dragonbot" / "dragonbot.xml"
UNFOLD_Q = [0.0, 0.80, 0.85, 0.0, 0.0, 0.0]
HAND_OPEN_16 = [0.18] + [0.0] * 15
MAGIC_FRAME = b"DBRG"

# ---------------------------------------------------------------------------
# Curated 3D Diverse Waypoints (J1..J6 in radians)
# ---------------------------------------------------------------------------

# 20 diverse poses for `head_cam` eye-to-hand (Board B on dorsal Aero Hand facing the
# V0.3 DragonCrane v2.1 forward overhead boom at ~[+0.15..+0.30, -0.05..0.0, +1.25..+1.40] m).
# Keeps Board B centered inside 640x480 head_cam FOV across near/far (0.50-0.85 m),
# left/right, high/low, and strong J1/J4/J5/J6 3D rotation diversity (|J6| <= 0.60 rad).
HEAD_CAM_WAYPOINTS: list[list[float]] = [
    [ 0.00, 1.50, 1.05, +0.90,  0.00,  0.00],  # 01: center-mid facing forward boom
    [ 0.25, 1.50, 1.05, +0.90, -0.35, +0.35],  # 02: left-mid, yaw+roll
    [-0.25, 1.50, 1.05, +0.90, +0.35, -0.35],  # 03: right-mid, yaw+roll
    [ 0.00, 1.65, 1.15, +0.85,  0.00, +0.55],  # 04: mid-forward, roll +32 deg
    [ 0.00, 1.65, 1.15, +0.85,  0.00, -0.55],  # 05: mid-forward, roll -32 deg
    [ 0.36, 1.55, 1.10, +0.90, -0.45, +0.45],  # 06: far-left-mid, yaw+roll
    [-0.36, 1.55, 1.10, +0.90, +0.45, -0.45],  # 07: far-right-mid, yaw+roll
    [ 0.16, 1.95, 1.50, +0.95, +0.35, +0.50],  # 08: far-forward-left, roll+
    [-0.16, 1.95, 1.50, +0.95, -0.35, -0.50],  # 09: far-forward-right, roll-
    [ 0.00, 1.35, 1.20, +0.65, +0.50, +0.40],  # 10: near-high, strong J5 +
    [ 0.00, 1.35, 1.20, +0.65, -0.50, -0.40],  # 11: near-high, strong J5 -
    [ 0.28, 1.35, 1.15, +0.70, +0.45, -0.45],  # 12: high-left, cross yaw/roll
    [-0.28, 1.35, 1.15, +0.70, -0.45, +0.45],  # 13: high-right, cross yaw/roll
    [ 0.20, 1.85, 1.10, +1.20, -0.30, +0.55],  # 14: low-forward-left, pitch+roll
    [-0.20, 1.85, 1.10, +1.20, +0.30, -0.55],  # 15: low-forward-right, pitch+roll
    [ 0.44, 1.70, 1.30, +0.90, -0.25, -0.45],  # 16: wide-left-forward
    [-0.44, 1.70, 1.30, +0.90, +0.25, +0.45],  # 17: wide-right-forward
    [ 0.14, 1.55, 1.45, +0.60, -0.55, +0.35],  # 18: high-forward-left, strong J5 -
    [-0.14, 1.55, 1.45, +0.60, +0.55, -0.35],  # 19: high-forward-right, strong J5 +
    [ 0.00, 2.25, 1.80, +0.95,  0.00,  0.00],  # 20: extended far-forward center
]

# 20 diverse poses for `wrist_cam` eye-in-hand looking down/forward at Board A flat on the floor
# (~0.55-0.75 m ahead of base_link center). Keeps palm at z=0.40-0.70 m (above D435 minZ 0.28 m)
# while sweeping strong J1/J4/J5/J6 3D orientation & translation diversity.
WRIST_CAM_WAYPOINTS: list[list[float]] = [
    [ 0.00, 1.30, 1.35, -1.15,  0.00,  0.00],  # 01: center-high looking down-forward
    [ 0.00, 1.60, 1.45, -0.95,  0.00, +0.65],  # 02: center-mid, roll +37 deg
    [ 0.00, 1.60, 1.45, -0.95,  0.00, -0.65],  # 03: center-mid, roll -37 deg
    [ 0.22, 1.50, 1.40, -1.00, +0.30, +0.45],  # 04: left-mid looking inward-down
    [-0.22, 1.50, 1.40, -1.00, -0.30, -0.45],  # 05: right-mid looking inward-down
    [ 0.00, 1.85, 1.45, -0.75,  0.00, +1.00],  # 06: center-low, strong roll +57 deg
    [ 0.00, 1.85, 1.45, -0.75,  0.00, -1.00],  # 07: center-low, strong roll -57 deg
    [ 0.32, 1.65, 1.45, -0.85, +0.45, -0.50],  # 08: far-left looking back-right-down
    [-0.32, 1.65, 1.45, -0.85, -0.45, +0.50],  # 09: far-right looking back-left-down
    [ 0.14, 1.15, 1.25, -1.25, +0.20, +0.85],  # 10: high-near-left, roll +
    [-0.14, 1.15, 1.25, -1.25, -0.20, -0.85],  # 11: high-near-right, roll -
    [ 0.00, 1.45, 1.10, -0.75, +0.25, +0.35],  # 12: forward-mid-low, J5+
    [ 0.00, 1.45, 1.10, -0.75, -0.25, -0.35],  # 13: forward-mid-low, J5-
    [ 0.26, 1.80, 1.55, -0.90, +0.35, +0.75],  # 14: low-left-extended
    [-0.26, 1.80, 1.55, -0.90, -0.35, -0.75],  # 15: low-right-extended
    [ 0.18, 1.35, 1.55, -1.35, +0.25, -0.40],  # 16: high-steep-left
    [-0.18, 1.35, 1.55, -1.35, -0.25, +0.40],  # 17: high-steep-right
    [ 0.08, 1.75, 1.25, -0.60, +0.15, -0.85],  # 18: extended-low-shallow-left
    [-0.08, 1.75, 1.25, -0.60, -0.15, +0.85],  # 19: extended-low-shallow-right
    [ 0.00, 1.95, 1.65, -0.85,  0.00,  0.00],  # 20: forward-center straight down
]

# 16 cable-free (|J6| <= 0.45 rad), high-oblique-tilt (4 deg to 38 deg) poses for `wrist_cam`
# aimed directly at Board A on the floor (~[0.65, -0.04, 0.016]). Prevents stiff USB-C cable push!
WRIST_CAM_V2_WAYPOINTS: list[list[float]] = [
    [ 0.00, 0.85, 1.05, -1.05,  0.00,  0.00],  # 01: near-high oblique forward (36 deg)
    [ 0.18, 0.90, 1.05, -1.00, +0.25, +0.35],  # 02: near-high-left oblique
    [-0.18, 0.90, 1.05, -1.00, -0.25, -0.35],  # 03: near-high-right oblique
    [ 0.00, 1.30, 1.35, -1.15,  0.00, +0.45],  # 04: mid-center, roll +26
    [ 0.00, 1.30, 1.35, -1.15,  0.00, -0.45],  # 05: mid-center, roll -26
    [ 0.30, 1.40, 1.35, -1.05, +0.45, +0.25],  # 06: wide-left looking right-down
    [-0.30, 1.40, 1.35, -1.05, -0.45, -0.25],  # 07: wide-right looking left-down
    [ 0.00, 1.75, 1.35, -0.75,  0.00, +0.35],  # 08: low-mid, roll +20
    [ 0.00, 1.75, 1.35, -0.75,  0.00, -0.35],  # 09: low-mid, roll -20
    [ 0.00, 2.05, 1.65, -0.85,  0.00,  0.00],  # 10: over-board straight down (13 deg)
    [ 0.22, 2.00, 1.65, -0.90, +0.35, +0.40],  # 11: over-board left-tilted
    [-0.22, 2.00, 1.65, -0.90, -0.35, -0.40],  # 12: over-board right-tilted
    [ 0.00, 2.20, 1.80, -0.85,  0.00, +0.30],  # 13: far-over near-vertical +
    [ 0.00, 2.20, 1.80, -0.85,  0.00, -0.30],  # 14: far-over near-vertical -
    [ 0.14, 1.25, 0.85, -0.60, +0.20, -0.30],  # 15: low-near oblique left (29 deg)
    [-0.14, 1.25, 0.85, -0.60, -0.20, +0.30],  # 16: low-near oblique right (29 deg)
]

# 12 cable-safe (|J6| <= 1.0 rad) poses pointing dorsal Board B back toward `base_cam`
# at x ~ 0.65-0.72 m, z ~ 0.47-0.65 m (min Board B floor Z = 36.7 cm).
BASE_CAM_WAYPOINTS: list[list[float]] = [
    [ 0.00, 2.75, 2.15, +1.40, +1.20, +0.85],
    [ 0.18, 2.85, 2.25, +1.45, +1.25, +0.95],
    [ 0.00, 2.95, 2.35, +1.35, +1.15, +0.65],
    [ 0.25, 2.65, 2.00, +1.45, +1.10, +0.90],
    [ 0.10, 2.80, 1.90, +1.45, +1.25, +1.00],
    [ 0.00, 2.55, 2.05, +1.45, +1.25, +0.95],
    [ 0.00, 2.55, 2.05, +1.45, -1.25, -0.95],
    [-0.10, 2.80, 1.90, +1.45, -1.25, -1.00],
    [-0.25, 2.65, 2.00, +1.45, -1.10, -0.90],
    [ 0.00, 2.95, 2.35, +1.35, -1.15, -0.65],
    [-0.18, 2.85, 2.25, +1.45, -1.25, -0.95],
    [ 0.00, 2.75, 2.15, +1.40, -1.20, -0.85],
]


# ---------------------------------------------------------------------------
# Pure-Stdlib DBRG Lossless PNG + Exact16 Depth Fetcher (No cv2 needed!)
# ---------------------------------------------------------------------------


def fetch_raw_rgbd(
    cam: str,
    host: str = "127.0.0.1",
    port: int = 18775,
    include_depth: bool = True,
    timeout: float = 8.0,
) -> tuple[bytes, np.ndarray | None, dict[str, Any]]:
  """Fetches lossless PNG bytes + optional exact16 uint16 depth from `:18775`."""
  d_flag = 1 if include_depth else 0
  url = f"http://{host}:{port}/api/frame/{cam}?depth={d_flag}&scale=1.0&rgb_format=png&depth_mode=exact16"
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
  png_bytes = buf[hdr_end : hdr_end + rgb_len]

  depth_u16 = None
  if include_depth and hdr.get("has_depth") and depth_len > 0:
    raw_d = zlib.decompress(buf[hdr_end + rgb_len : hdr_end + rgb_len + depth_len])
    w, h = int(hdr["width"]), int(hdr["height"])
    depth_u16 = np.frombuffer(raw_d, dtype="<u2").reshape((h, w)).copy()
  return png_bytes, depth_u16, hdr


# ---------------------------------------------------------------------------
# Heartbeat Holder (Keeps 20 Hz bridge alive during blocking HTTP PNG fetches)
# ---------------------------------------------------------------------------


class BridgeHeartbeat:
  def __init__(self, bridge: Any, q_init: list[float]) -> None:
    self._bridge = bridge
    self._lock = threading.Lock()
    self._q = list(q_init)
    self._active = False
    self._stop = threading.Event()
    self._thread = threading.Thread(target=self._run, daemon=True)
    self._thread.start()

  def set_target(self, q: list[float], active: bool = True) -> None:
    with self._lock:
      self._q = [float(x) for x in q[:6]]
      self._active = active

  def pause(self) -> None:
    with self._lock:
      self._active = False

  def stop(self) -> None:
    self._stop.set()
    self._thread.join(timeout=1.0)

  def _run(self) -> None:
    while not self._stop.is_set():
      with self._lock:
        active = self._active
        q = list(self._q)
      if active:
        self._bridge.send_cmd(q, HAND_OPEN_16)
      time.sleep(0.033)


# ---------------------------------------------------------------------------
# Offline Dry-Run Verification (CollisionGuard + Viewing Geometry)
# ---------------------------------------------------------------------------


def run_dry_run(
    mode: str,
    floor_board_pos: np.ndarray,
    xml_path: Path = DRAGONBOT_XML,
    head_cam_pos: np.ndarray | None = None,
) -> None:
  from simulation.dragonbot_digital_twin.collision_guard import DragonbotCollisionGuard

  m = mujoco.MjModel.from_xml_path(str(xml_path))
  d = mujoco.MjData(m)
  guard = DragonbotCollisionGuard(xml_path=xml_path, self_margin_m=0.015, floor_clearance_m=0.06)
  palm_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "hand_palm")
  hcam_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "head_cam")
  wcam_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "wrist_cam")

  if mode == "head_cam":
    wps = HEAD_CAM_WAYPOINTS
  elif mode == "wrist_cam":
    wps = WRIST_CAM_WAYPOINTS
  elif mode == "wrist_cam_v2":
    wps = WRIST_CAM_V2_WAYPOINTS
  else:
    wps = BASE_CAM_WAYPOINTS

  d.qpos[:] = 0.0
  mujoco.mj_forward(m, d)
  if head_cam_pos is not None:
    p_head_approx = head_cam_pos
  elif hcam_id >= 0:
    p_head_approx = d.cam_xpos[hcam_id].copy()
  else:
    p_head_approx = np.array([0.15, -0.05, 1.25], dtype=np.float64)

  print(f"=== Dry-Run Validation: {mode} ({len(wps)} waypoints, xml={xml_path.name}) ===")
  q_prev = np.zeros(6, dtype=np.float64)
  all_safe = True
  for i, wp in enumerate(wps, 1):
    q = np.array(wp, dtype=np.float64)
    chk = guard.check_path(q_prev, q)
    d.qpos[:] = 0.0
    d.qpos[3:9] = q
    mujoco.mj_forward(m, d)
    p = d.xpos[palm_id]
    R = d.xmat[palm_id].reshape(3, 3)
    if mode == "head_cam":
      dorsal = R[:, 1]
      p_brd = p + R @ np.array([0.0, 0.025, 0.055])
      vec = p_head_approx - p_brd
      dist = float(np.linalg.norm(vec))
      ang = math.degrees(math.acos(np.clip(float(np.dot(dorsal, vec / max(dist, 1e-6))), -1.0, 1.0)))
      geom_str = f"dist_head={dist:.2f}m ang={ang:4.1f}deg"
    elif mode == "base_cam":
      dorsal = R[:, 1]
      vec = np.array([0.218, -0.036, 0.313]) - p
      dist = float(np.linalg.norm(vec))
      ang = math.degrees(math.acos(np.clip(float(np.dot(dorsal, vec / max(dist, 1e-6))), -1.0, 1.0)))
      geom_str = f"dist_base={dist:.2f}m ang={ang:4.1f}deg"
    else:
      if wcam_id >= 0:
        p_cam = d.cam_xpos[wcam_id]
        look = -d.cam_xmat[wcam_id].reshape(3, 3)[:, 2]
      else:
        p_cam = p
        look = R[:, 2] - 0.15 * R[:, 1]
      look = look / np.linalg.norm(look)
      vec = floor_board_pos - p_cam
      dist = float(np.linalg.norm(vec))
      ang = math.degrees(math.acos(np.clip(float(np.dot(look, vec / max(dist, 1e-6))), -1.0, 1.0)))
      if look[2] < -0.1:
        t_hit = (floor_board_pos[2] - p_cam[2]) / look[2]
        hit = p_cam + t_hit * look
        hit_str = f"hit=[{hit[0]:+.2f},{hit[1]:+.2f}]"
      else:
        hit_str = "hit=UP!"
      geom_str = f"dist_brd={dist:.2f}m ang={ang:4.1f}deg {hit_str}"
    viol = chk.violation or ""
    print(f"  WP{i:02d}: safe={str(chk.safe):5s} clr={chk.min_clearance_m*1000:4.1f}mm palm=[{p[0]:+.2f},{p[1]:+.2f},{p[2]:+.2f}] {geom_str} {viol}")
    if chk.safe:
      q_prev = q
    else:
      all_safe = False

  chk_park = guard.check_path(q_prev, np.zeros(6))
  print(f"  PARK: safe={chk_park.safe} clr={chk_park.min_clearance_m*1000:.1f}mm {chk_park.violation or ''}")
  print(f"=== ALL SAFE: {all_safe and chk_park.safe} ===")
  if not (all_safe and chk_park.safe):
    sys.exit(1)


# ---------------------------------------------------------------------------
# Live Collision-Guarded Automated Sweep
# ---------------------------------------------------------------------------


def run_live_sweep(args: argparse.Namespace) -> None:
  from simulation.dragonbot_digital_twin.collision_guard import DragonbotCollisionGuard
  from simulation.dragonbot_digital_twin.twin_client import TwinBridgeClient

  if args.mode == "head_cam":
    wps = HEAD_CAM_WAYPOINTS
    primary_cam = "head_cam"
    board_name = "board_B"
    include_depth = True
  elif args.mode == "wrist_cam":
    wps = WRIST_CAM_WAYPOINTS
    primary_cam = "wrist_cam"
    board_name = "board_A"
    include_depth = True
  elif args.mode == "wrist_cam_v2":
    wps = WRIST_CAM_V2_WAYPOINTS
    primary_cam = "wrist_cam"
    board_name = "board_A"
    include_depth = True
  else:  # base_cam
    wps = BASE_CAM_WAYPOINTS
    primary_cam = "base_cam"
    board_name = "board_B"
    include_depth = False
  extra_cams = ["base_cam"] if (args.mode == "head_cam" and args.also_base_cam) else []

  out_dir = Path(args.out_dir)
  out_dir.mkdir(parents=True, exist_ok=True)
  extra_dirs = {}
  for ec in extra_cams:
    ed = out_dir.parent / f"{ec}_e2h"
    ed.mkdir(parents=True, exist_ok=True)
    extra_dirs[ec] = ed

  guard = DragonbotCollisionGuard(xml_path=args.xml, self_margin_m=0.015, floor_clearance_m=0.06)

  bridge = TwinBridgeClient(port=args.bridge_port)
  bridge.request_connect()
  print(f"Connecting to Robot-PC bridge on 127.0.0.1:{args.bridge_port}...", flush=True)
  t0 = time.monotonic()
  while time.monotonic() - t0 < 5.0:
    tel = bridge.get_telemetry()
    if tel.connected and tel.yam_q is not None:
      break
    time.sleep(0.1)
  tel = bridge.get_telemetry()
  if not tel.connected or tel.yam_q is None:
    raise RuntimeError("Robot-PC bridge not connected on :18765 (start launch_all.sh without --with-base + SSH -L 18765).")
  print(f"[OK] Bridge connected: q={[round(x, 3) for x in tel.yam_q]} armed={tel.armed} estop={tel.estop}", flush=True)

  # Pre-validate ALL waypoints & transitions (via mandatory unfold transit) before arming!
  q_cur = np.array(tel.yam_q[:6], dtype=np.float64)
  chk_unfold = guard.check_path(q_cur, np.array(UNFOLD_Q, dtype=np.float64))
  if not chk_unfold.safe:
    raise RuntimeError(f"Unfold transit failed CollisionGuard: {chk_unfold.violation}")
  q_cur = np.array(UNFOLD_Q, dtype=np.float64)
  valid_wps: list[list[float]] = []
  for wp in wps:
    chk = guard.check_path(q_cur, np.array(wp, dtype=np.float64))
    if chk.safe:
      valid_wps.append(wp)
      q_cur = np.array(wp, dtype=np.float64)
    else:
      print(f"  [SKIP WP] CollisionGuard rejected {wp}: {chk.violation}", flush=True)
  chk_unfold_back = guard.check_path(q_cur, np.array(UNFOLD_Q, dtype=np.float64))
  chk_home = guard.check_path(np.array(UNFOLD_Q, dtype=np.float64), np.zeros(6))
  if not (chk_unfold_back.safe and chk_home.safe):
    raise RuntimeError(f"Return-to-park path failed CollisionGuard: {chk_unfold_back.violation or chk_home.violation}")
  print(f"[OK] CollisionGuard validated unfold + {len(valid_wps)} waypoints + safe park path.", flush=True)

  stop_requested = False

  def _on_sig(_sig: int, _frame: Any) -> None:
    nonlocal stop_requested
    stop_requested = True

  prev_sigint = signal.signal(signal.SIGINT, _on_sig)
  prev_sigterm = signal.signal(signal.SIGTERM, _on_sig)

  hb = BridgeHeartbeat(bridge, list(tel.yam_q[:6]))
  armed_by_us = False

  def smooth_move(q_target: list[float], max_vel: float) -> None:
    hb.pause()
    tel_now = bridge.get_telemetry()
    if tel_now.yam_q is None or tel_now.estop:
      raise RuntimeError("Lost YAM telemetry or E-STOP active!")
    q_start = np.array(tel_now.yam_q[:6], dtype=np.float64)
    q_end = np.array(q_target, dtype=np.float64)
    chk = guard.check_path(q_start, q_end)
    if not chk.safe:
      raise RuntimeError(f"CollisionGuard blocked path: {chk.violation}")

    dist = float(np.max(np.abs(q_end - q_start)))
    if dist < 0.004:
      hb.set_target(q_end.tolist(), active=True)
      return
    dur = max(1.0, (dist / max_vel) * 1.65)
    steps = max(16, int(dur * 30.0))
    for k in range(1, steps + 1):
      if stop_requested:
        return
      s = 0.5 * (1.0 - math.cos(math.pi * k / steps))
      q_cmd = (1.0 - s) * q_start + s * q_end
      bridge.send_cmd(q_cmd.tolist(), HAND_OPEN_16)
      time.sleep(dur / steps)
    # Keep 20 Hz heartbeat holding target while settling & capturing!
    hb.set_target(q_end.tolist(), active=True)

  def wait_settle_and_avg_q(settle_s: float = 0.75, sample_s: float = 0.30) -> tuple[list[float], float]:
    # Wait for arm to stop ringing (max joint span <= 0.04 deg over 0.25 s, up to 2.5 s)
    t_min = time.monotonic() + settle_s
    t_max = time.monotonic() + 2.5
    q_hist: list[np.ndarray] = []
    while time.monotonic() < t_max:
      tel_s = bridge.get_telemetry()
      if tel_s.yam_q is not None:
        q_hist.append(np.array(tel_s.yam_q[:6], dtype=np.float64))
        if len(q_hist) > 8:
          q_hist.pop(0)
      if time.monotonic() >= t_min and len(q_hist) >= 6:
        span_deg = float(np.degrees(np.max(np.ptp(np.vstack(q_hist), axis=0))))
        if span_deg <= 0.06:
          break
      time.sleep(0.04)
    # Average YAM joints over sample_s
    qs = []
    t_end = time.monotonic() + sample_s
    while time.monotonic() < t_end:
      tel_s = bridge.get_telemetry()
      if tel_s.yam_q is not None:
        qs.append(np.array(tel_s.yam_q[:6], dtype=np.float64))
      time.sleep(0.025)
    arr = np.vstack(qs)
    q_mean = np.mean(arr, axis=0).tolist()
    q_std_deg = float(np.degrees(np.max(np.std(arr, axis=0))))
    return q_mean, q_std_deg

  frames_primary: list[dict[str, Any]] = []
  frames_extra: dict[str, list[dict[str, Any]]] = {ec: [] for ec in extra_cams}

  try:
    def ensure_armed(reason: str = "") -> None:
      nonlocal armed_by_us
      t_now = bridge.get_telemetry()
      if t_now.estop:
        raise RuntimeError("Hardware E-STOP active!")
      if t_now.armed:
        return
      if t_now.yam_q is None:
        raise RuntimeError("No YAM joint feedback to arm!")
      q_cur_arm = list(t_now.yam_q[:6])
      print(f"Arming YAM bridge at current pose{(' (' + reason + ')') if reason else ''} (mobile base OFF)...", flush=True)
      bridge.send_mode("arm", sim_arm_q=q_cur_arm)
      t_arm = time.monotonic() + 2.5
      while time.monotonic() < t_arm:
        bridge.send_cmd(q_cur_arm, HAND_OPEN_16)
        time.sleep(0.04)
        if bridge.get_telemetry().armed:
          break
      t_chk = bridge.get_telemetry()
      if not t_chk.armed:
        raise RuntimeError(f"Bridge refused to arm: fault='{t_chk.fault}' estop={t_chk.estop}")
      armed_by_us = True
      hb.set_target(q_cur_arm, active=True)

    ensure_armed("startup")
    print(f"[00/{len(valid_wps):02d}] Unfolding via {UNFOLD_Q}...", flush=True)
    smooth_move(UNFOLD_Q, max_vel=min(args.max_vel, 0.22))
    q_unf, _ = wait_settle_and_avg_q(settle_s=0.4, sample_s=0.15)
    unf_err = float(np.max(np.abs(np.array(q_unf) - np.array(UNFOLD_Q))))
    if unf_err > 0.15:
      raise RuntimeError(f"Robot-PC clamped unfold move (max |q - unfold| = {unf_err:.3f} rad, q={[round(x, 3) for x in q_unf]})")

    for idx, wp in enumerate(valid_wps):
      if stop_requested:
        print("[STOP] Interrupt received — parking safely.", flush=True)
        break
      tel_loop = bridge.get_telemetry()
      if tel_loop.estop:
        print(f"[STOP] Hardware E-STOP active (fault='{tel_loop.fault}') — aborting.", flush=True)
        break
      if not tel_loop.armed:
        if "heartbeat" in (tel_loop.fault or "").lower():
          print(f"  [RECOVER] Brief WiFi heartbeat timeout ('{tel_loop.fault}') — re-arming smoothly at current pose.", flush=True)
          ensure_armed("heartbeat recovery")
        else:
          print(f"[STOP] Bridge disarmed (fault='{tel_loop.fault}') — aborting.", flush=True)
          break

      print(f"[{idx+1:02d}/{len(valid_wps):02d}] Moving smoothly to {[round(x, 2) for x in wp]}...", flush=True)
      smooth_move(wp, max_vel=min(args.max_vel, 0.22))
      if stop_requested:
        break

      q_before, q_std = wait_settle_and_avg_q()
      track_err = float(np.max(np.abs(np.array(q_before) - np.array(wp))))
      if track_err > 0.18:
        print(f"       [WARN] Tracking error {track_err:.3f} rad > 0.18 rad (q={[round(x, 3) for x in q_before]}) — Robot-PC guard may have clamped!", flush=True)
        if idx == 0:
          raise RuntimeError("First waypoint did not track target; aborting sweep to avoid duplicate frames.")
      # Fetch lossless PNG + exact16 depth while background heartbeat keeps YAM rock-steady!
      t_cap = time.time()
      png_bytes, depth_u16, hdr = fetch_raw_rgbd(
          primary_cam, port=args.camera_port, include_depth=include_depth, timeout=10.0
      )
      q_after_tel = bridge.get_telemetry()
      q_final = q_before
      if q_after_tel.yam_q is not None:
        drift_deg = float(np.degrees(np.max(np.abs(np.array(q_after_tel.yam_q[:6]) - np.array(q_before)))))
        q_final = (0.5 * (np.array(q_before) + np.array(q_after_tel.yam_q[:6]))).tolist()
      else:
        drift_deg = 0.0

      fid = f"{len(frames_primary):03d}"
      rgb_name = f"rgb_{fid}.png"
      (out_dir / rgb_name).write_bytes(png_bytes)
      depth_name = None
      valid_pct = 0.0
      if depth_u16 is not None:
        depth_name = f"depth_{fid}.npy"
        np.save(out_dir / depth_name, depth_u16)
        valid_pct = 100.0 * float(np.mean(depth_u16 > 0))
      frames_primary.append({
          "id": fid,
          "rgb": rgb_name,
          "depth": depth_name,
          "depth_scale": hdr.get("depth_scale"),
          "timestamp": t_cap,
          "yam_q": [float(x) for x in q_final],
          "yam_q_cmd": [float(x) for x in wp],
          "q_std_deg": round(q_std, 4),
          "q_cap_drift_deg": round(drift_deg, 4),
      })
      print(
          f"       [OK] {primary_cam} frame {fid} ({len(png_bytes)/1024:.0f} KB PNG, "
          f"depth={valid_pct:.1f}%, q_std={q_std:.3f}deg, drift={drift_deg:.3f}deg)",
          flush=True,
      )

      for ec in extra_cams:
        ec_png, ec_d, ec_hdr = fetch_raw_rgbd(ec, port=args.camera_port, include_depth=False, timeout=8.0)
        efid = f"{len(frames_extra[ec]):03d}"
        ergb = f"rgb_{efid}.png"
        (extra_dirs[ec] / ergb).write_bytes(ec_png)
        frames_extra[ec].append({
            "id": efid,
            "rgb": ergb,
            "depth": None,
            "timestamp": time.time(),
            "yam_q": [float(x) for x in q_final],
            "yam_q_cmd": [float(x) for x in wp],
        })

    # Write session.json
    session = {
        "camera": primary_cam,
        "board": board_name,
        "xml": str(args.xml),
        "created_unix": time.time(),
        "frames": frames_primary,
    }
    (out_dir / "session.json").write_text(json.dumps(session, indent=2) + "\n", encoding="utf-8")
    print(f"\n[OK] Saved {len(frames_primary)} synchronized frames to {out_dir / 'session.json'}", flush=True)

    for ec in extra_cams:
      esess = {
          "camera": ec,
          "board": board_name,
          "created_unix": time.time(),
          "frames": frames_extra[ec],
      }
      (extra_dirs[ec] / "session.json").write_text(json.dumps(esess, indent=2) + "\n", encoding="utf-8")
      print(f"[OK] Saved {len(frames_extra[ec])} simultaneous frames to {extra_dirs[ec] / 'session.json'}", flush=True)

  finally:
    # DROP-PROOF PARK TO [0..0] BEFORE DISARMING (even after a WiFi heartbeat disarm)!
    try:
      stop_requested = False
      tel_end = bridge.get_telemetry()
      if tel_end.connected and tel_end.yam_q is not None and not tel_end.estop:
        if float(np.max(np.abs(tel_end.yam_q[:6]))) > 0.03:
          if not tel_end.armed:
            print("Re-arming at current pose to park YAM smoothly to [0..0]...", flush=True)
            q_park_start = list(tel_end.yam_q[:6])
            bridge.send_mode("arm", sim_arm_q=q_park_start)
            t_arm = time.monotonic() + 2.5
            while time.monotonic() < t_arm:
              bridge.send_cmd(q_park_start, HAND_OPEN_16)
              time.sleep(0.04)
              if bridge.get_telemetry().armed:
                break
          if bridge.get_telemetry().armed:
            print("Parking YAM smoothly to [0..0] via unfold...", flush=True)
            smooth_move(UNFOLD_Q, max_vel=0.18)
            smooth_move([0.0] * 6, max_vel=0.18)
            time.sleep(0.5)
      hb.pause()
      if armed_by_us or bridge.get_telemetry().armed:
        bridge.send_mode("disarm")
        time.sleep(0.2)
    except Exception as exc:
      print(f"[WARN] Safe park exception: {exc}", flush=True)
    finally:
      hb.stop()
      signal.signal(signal.SIGINT, prev_sigint)
      signal.signal(signal.SIGTERM, prev_sigterm)
      print("[DONE] YAM parked safely and bridge released.", flush=True)


def main() -> None:
  p = argparse.ArgumentParser(description="Collision-guarded automated RGB-D hand-eye sweep.")
  p.add_argument("--mode", choices=("head_cam", "wrist_cam", "wrist_cam_v2", "base_cam"), required=True)
  p.add_argument("--xml", type=Path, default=DRAGONBOT_XML, help="Robot MJCF XML for CollisionGuard & dry-run")
  p.add_argument("--out-dir", type=Path, default=None)
  p.add_argument("--dry-run", action="store_true")
  p.add_argument("--max-vel", type=float, default=0.20)
  p.add_argument("--bridge-port", type=int, default=18765)
  p.add_argument("--camera-port", type=int, default=18775)
  p.add_argument("--also-base-cam", action="store_true", help="Also capture base_cam during head_cam sweep")
  p.add_argument("--board-a-pos", type=float, nargs=3, default=[0.65, 0.0, 0.016])
  p.add_argument("--head-cam-pos", type=float, nargs=3, default=None, help="Optional approximate head_cam pos for dry-run geometry")
  args = p.parse_args()

  if args.dry_run:
    hpos = np.array(args.head_cam_pos, dtype=np.float64) if args.head_cam_pos is not None else None
    run_dry_run(args.mode, np.array(args.board_a_pos, dtype=np.float64), xml_path=args.xml, head_cam_pos=hpos)
    return

  if args.out_dir is None:
    args.out_dir = REPO_ROOT / "logs" / "hand_eye" / args.mode
  run_live_sweep(args)


if __name__ == "__main__":
  main()

#!/usr/bin/env python3
"""Standalone HTC Vive Tracker (3.0 / 2.0) 6-DOF reader & 2-tracker mobile-base estimator.

Uses native libsurvive via ctypes (macOS Apple Silicon IOKit HIDAPI or Linux libusb)
with zero SteamVR dependency. Supports 1, 2, or N Vive Trackers simultaneously
(Watchman Dongles and/or direct USB-C trackers), streams live poses over UDP JSON
to the Garage MuJoCo Studio Digital Twin, and fuses 2 rigidly-mounted base trackers
into a drift-free closed-loop (x, y, yaw) mobile-base pose with baseline residual check.

Quick usage:
  # Live terminal readout + UDP stream to MuJoCo Studio (127.0.0.1:19876):
  python scripts/hardware/vive_tracker_reader.py

  # Record 6-DOF poses to CSV for TidyBot2 base drift calibration:
  python scripts/hardware/vive_tracker_reader.py --csv logs/vive_run.csv

  # Offline smoke test with synthetic 2-tracker motion:
  python scripts/hardware/vive_tracker_reader.py --mock --duration 5
"""

from __future__ import annotations

import argparse
import csv
import ctypes
from dataclasses import asdict, dataclass, field
import json
import math
import os
from pathlib import Path
import signal
import socket
import sys
import threading
import time
from typing import Any

# ---------------------------------------------------------------------------
# Quaternion & Rigid Transform Math (pure stdlib, [w, x, y, z] MuJoCo order)
# ---------------------------------------------------------------------------


def quat_normalize(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
  w, x, y, z = q
  n = math.sqrt(w * w + x * x + y * y + z * z)
  if n < 1e-12:
    return (1.0, 0.0, 0.0, 0.0)
  return (w / n, x / n, y / n, z / n)


def quat_mul(
    q1: tuple[float, float, float, float],
    q2: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
  w1, x1, y1, z1 = q1
  w2, x2, y2, z2 = q2
  return (
      w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
      w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
      w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
      w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
  )


def quat_from_z_yaw(yaw_rad: float) -> tuple[float, float, float, float]:
  h = 0.5 * yaw_rad
  return (math.cos(h), 0.0, 0.0, math.sin(h))


def quat_to_euler_deg(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
  """Intrinsic ZYX (roll, pitch, yaw) in degrees from [w, x, y, z]."""
  w, x, y, z = quat_normalize(q)
  sinr_cosp = 2.0 * (w * x + y * z)
  cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
  roll = math.atan2(sinr_cosp, cosr_cosp)

  sinp = 2.0 * (w * y - z * x)
  if abs(sinp) >= 1.0:
    pitch = math.copysign(math.pi * 0.5, sinp)
  else:
    pitch = math.asin(sinp)

  siny_cosp = 2.0 * (w * z + x * y)
  cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
  yaw = math.atan2(siny_cosp, cosy_cosp)
  return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def rotate_vec_z(v: tuple[float, float, float], yaw_rad: float) -> tuple[float, float, float]:
  c, s = math.cos(yaw_rad), math.sin(yaw_rad)
  return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])


def wrap_angle_rad(a: float) -> float:
  return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------
# Calibration & Dual-Tracker Mobile Base Closed-Loop Fusion
# ---------------------------------------------------------------------------

DEFAULT_CALIB_PATH = (
    Path(__file__).resolve().parents[2] / "config" / "vive_calibration.json"
)


@dataclass
class GarageFrameCalibration:
  """Gravity-aligned 4-DOF rigid transform from libsurvive world -> Garage frame.

  p_garage = R_z(yaw_offset_rad) @ p_survive + [tx, ty, tz]
  q_garage = q_z(yaw_offset_rad) * q_survive

  Keeping the transform 4-DOF (Z-up) preserves libsurvive's gravity alignment
  while allowing instant 1-click anchoring to the wooden desk or garage arena.
  """

  tx: float = 0.0
  ty: float = 0.0
  tz: float = 0.0
  yaw_offset_deg: float = 0.0
  anchor_name: str = "uncalibrated"
  # Maps tracker serial (or name like WM0) -> role ("desktop", "base_a", "base_b", "wrist")
  tracker_roles: dict[str, str] = field(default_factory=dict)
  # Rigid mount positions of the 2 base trackers in DragonBot base_link frame (meters)
  # Recommended diagonal mounting across the 0.44m x 0.44m TidyBot2 deck for max yaw lever arm (~0.48m):
  base_mount_a: tuple[float, float, float] = (0.17, 0.17, 0.36)
  base_mount_b: tuple[float, float, float] = (-0.17, -0.17, 0.36)

  def transform_pose(
      self,
      pos_s: tuple[float, float, float],
      quat_s: tuple[float, float, float, float],
  ) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    yaw_rad = math.radians(self.yaw_offset_deg)
    rx, ry, rz = rotate_vec_z(pos_s, yaw_rad)
    pos_g = (rx + self.tx, ry + self.ty, rz + self.tz)
    q_g = quat_normalize(quat_mul(quat_from_z_yaw(yaw_rad), quat_s))
    return pos_g, q_g

  def anchor_tracker_to_garage_pose(
      self,
      tracker_pos_s: tuple[float, float, float],
      tracker_quat_s: tuple[float, float, float, float],
      target_pos_g: tuple[float, float, float],
      target_yaw_deg: float | None = None,
      anchor_name: str = "custom",
  ) -> None:
    """Computes (tx, ty, tz, yaw_offset_deg) so tracker maps exactly to target_pos_g."""
    if target_yaw_deg is not None:
      _, _, cur_yaw_deg = quat_to_euler_deg(tracker_quat_s)
      self.yaw_offset_deg = math.degrees(
          wrap_angle_rad(math.radians(target_yaw_deg - cur_yaw_deg))
      )
    yaw_rad = math.radians(self.yaw_offset_deg)
    rx, ry, rz = rotate_vec_z(tracker_pos_s, yaw_rad)
    self.tx = float(target_pos_g[0] - rx)
    self.ty = float(target_pos_g[1] - ry)
    self.tz = float(target_pos_g[2] - rz)
    self.anchor_name = anchor_name

  def save(self, path: Path = DEFAULT_CALIB_PATH) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    data = asdict(self)
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")

  @classmethod
  def load(cls, path: Path = DEFAULT_CALIB_PATH) -> "GarageFrameCalibration":
    if not path.exists():
      return cls()
    raw = json.loads(path.read_text(encoding="utf-8"))
    return cls(
        tx=float(raw.get("tx", 0.0)),
        ty=float(raw.get("ty", 0.0)),
        tz=float(raw.get("tz", 0.0)),
        yaw_offset_deg=float(raw.get("yaw_offset_deg", 0.0)),
        anchor_name=str(raw.get("anchor_name", "loaded")),
        tracker_roles=dict(raw.get("tracker_roles", {})),
        base_mount_a=tuple(raw.get("base_mount_a", (0.17, 0.17, 0.36))),
        base_mount_b=tuple(raw.get("base_mount_b", (-0.17, -0.17, 0.36))),
    )


@dataclass
class BasePoseEstimate:
  """Fused DragonBot mobile base pose from 2 (or 1 fallback) Vive trackers."""

  valid: bool = False
  mode: str = "NONE"  # "DUAL_TRACKER", "SINGLE_FALLBACK", or "NONE"
  x: float = 0.0
  y: float = 0.0
  z: float = 0.0
  yaw_rad: float = 0.0
  yaw_deg: float = 0.0
  baseline_measured_m: float = 0.0
  baseline_expected_m: float = 0.0
  baseline_err_mm: float = 0.0
  tracker_a_id: str = ""
  tracker_b_id: str = ""


def fuse_dual_tracker_base_pose(
    trackers_garage: list[dict[str, Any]],
    calib: GarageFrameCalibration,
) -> BasePoseEstimate:
  """Computes drift-free 2D/3D DragonBot mobile base pose from 2 mounted trackers.

  When 2 valid trackers (A & B) are available, base yaw is computed directly from
  the 2D vector (p_B - p_A) compared against the known rigid mount baseline
  (mount_B - mount_A), eliminating single-tracker orientation jitter and providing
  an online millimeter-level baseline-length health check.
  """
  valid_trackers = [t for t in trackers_garage if t.get("tracking_valid")]
  if not valid_trackers:
    return BasePoseEstimate()

  # Resolve explicit roles if configured, else use first two active trackers
  t_a = None
  t_b = None
  for t in valid_trackers:
    role = calib.tracker_roles.get(t["serial"]) or calib.tracker_roles.get(t["name"])
    if role == "base_a" and t_a is None:
      t_a = t
    elif role == "base_b" and t_b is None:
      t_b = t

  if t_a is None and valid_trackers:
    t_a = valid_trackers[0]
  if t_b is None and len(valid_trackers) >= 2:
    for t in valid_trackers:
      if t is not t_a:
        t_b = t
        break

  ma = calib.base_mount_a
  mb = calib.base_mount_b

  if t_a is not None and t_b is not None:
    pa = t_a["pos"]
    pb = t_b["pos"]
    dx_w, dy_w = pb[0] - pa[0], pb[1] - pa[1]
    dx_m, dy_m = mb[0] - ma[0], mb[1] - ma[1]
    meas_dist = math.hypot(dx_w, dy_w)
    exp_dist = math.hypot(dx_m, dy_m)
    if meas_dist > 0.03 and exp_dist > 0.03:
      yaw_rad = wrap_angle_rad(math.atan2(dy_w, dx_w) - math.atan2(dy_m, dx_m))
      # Back-project base center from both A and B and average
      ra = rotate_vec_z(ma, yaw_rad)
      rb = rotate_vec_z(mb, yaw_rad)
      cx = 0.5 * ((pa[0] - ra[0]) + (pb[0] - rb[0]))
      cy = 0.5 * ((pa[1] - ra[1]) + (pb[1] - rb[1]))
      cz = 0.5 * ((pa[2] - ma[2]) + (pb[2] - mb[2]))
      return BasePoseEstimate(
          valid=True,
          mode="DUAL_TRACKER",
          x=cx,
          y=cy,
          z=cz,
          yaw_rad=yaw_rad,
          yaw_deg=math.degrees(yaw_rad),
          baseline_measured_m=meas_dist,
          baseline_expected_m=exp_dist,
          baseline_err_mm=abs(meas_dist - exp_dist) * 1000.0,
          tracker_a_id=t_a["serial"] or t_a["name"],
          tracker_b_id=t_b["serial"] or t_b["name"],
      )

  # Single-tracker fallback
  if t_a is not None:
    pa = t_a["pos"]
    _, _, yaw_deg = quat_to_euler_deg(tuple(t_a["quat"]))
    yaw_rad = math.radians(yaw_deg)
    ra = rotate_vec_z(ma, yaw_rad)
    return BasePoseEstimate(
        valid=True,
        mode="SINGLE_FALLBACK",
        x=pa[0] - ra[0],
        y=pa[1] - ra[1],
        z=pa[2] - ma[2],
        yaw_rad=yaw_rad,
        yaw_deg=yaw_deg,
        tracker_a_id=t_a["serial"] or t_a["name"],
    )

  return BasePoseEstimate()


# ---------------------------------------------------------------------------
# libsurvive Ctypes Bindings (macOS Apple Silicon + Linux)
# ---------------------------------------------------------------------------

OBJ_TYPE_UNKNOWN = 0
OBJ_TYPE_LIGHTHOUSE = 1
OBJ_TYPE_HMD = 2
OBJ_TYPE_OBJECT = 3
OBJ_TYPE_EXTERNAL = 4

OBJ_TYPE_NAMES = {
    OBJ_TYPE_UNKNOWN: "UNKNOWN",
    OBJ_TYPE_LIGHTHOUSE: "LIGHTHOUSE",
    OBJ_TYPE_HMD: "HMD",
    OBJ_TYPE_OBJECT: "TRACKER",
    OBJ_TYPE_EXTERNAL: "EXTERNAL",
}


class _SurvivePose(ctypes.Structure):
  _fields_ = [
      ("Pos", ctypes.c_double * 3),
      ("Rot", ctypes.c_double * 4),  # [w, x, y, z]
  ]


class _SurviveVelocity(ctypes.Structure):
  _fields_ = [
      ("Pos", ctypes.c_double * 3),
      ("AxisAngleRot", ctypes.c_double * 3),
  ]


def find_libsurvive_library() -> Path:
  """Finds libsurvive shared library on macOS or Linux."""
  env_path = os.environ.get("LIBSURVIVE_PATH")
  if env_path and Path(env_path).exists():
    return Path(env_path)

  ext = "dylib" if sys.platform == "darwin" else "so"
  candidates = [
      Path.home() / ".local" / "libsurvive" / "lib" / f"libsurvive.{ext}",
      Path("/opt/homebrew/lib") / f"libsurvive.{ext}",
      Path("/usr/local/lib") / f"libsurvive.{ext}",
      Path("/usr/lib") / f"libsurvive.{ext}",
  ]
  for c in candidates:
    if c.exists():
      return c
  raise FileNotFoundError(
      f"Could not find libsurvive.{ext}. Checked: {[str(c) for c in candidates]}. "
      "Set LIBSURVIVE_PATH or build libsurvive into ~/.local/libsurvive."
  )


class SurviveTrackerReader:
  """Thread-safe live HTC Vive Tracker / Lighthouse reader backed by libsurvive."""

  def __init__(self, extra_args: list[str] | None = None) -> None:
    self._extra_args = list(extra_args or [])
    self._lib: ctypes.CDLL | None = None
    self._ctx: ctypes.c_void_p | None = None
    self._lock = threading.Lock()
    self._running = False
    self._poll_thread: threading.Thread | None = None
    self._start_wall = 0.0
    self._last_pose_ts: dict[str, float] = {}
    self._update_counts: dict[str, int] = {}
    self._hz_window_start: dict[str, float] = {}
    self._hz_estimate: dict[str, float] = {}
    self._latest_trackers: dict[str, dict[str, Any]] = {}
    self._latest_lighthouses: dict[str, dict[str, Any]] = {}
    self._status_msg: str = "IDLE"
    self._error_msg: str = ""

  def _bind_api(self, lib: ctypes.CDLL) -> None:
    c_vp = ctypes.c_void_p
    c_d = ctypes.c_double

    lib.survive_simple_init.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_char_p)]
    lib.survive_simple_init.restype = c_vp
    lib.survive_simple_close.argtypes = [c_vp]
    lib.survive_simple_close.restype = None
    lib.survive_simple_start_thread.argtypes = [c_vp]
    lib.survive_simple_start_thread.restype = None
    lib.survive_simple_is_running.argtypes = [c_vp]
    lib.survive_simple_is_running.restype = ctypes.c_bool
    lib.survive_simple_get_first_object.argtypes = [c_vp]
    lib.survive_simple_get_first_object.restype = c_vp
    lib.survive_simple_get_next_object.argtypes = [c_vp, c_vp]
    lib.survive_simple_get_next_object.restype = c_vp
    lib.survive_simple_object_name.argtypes = [c_vp]
    lib.survive_simple_object_name.restype = ctypes.c_char_p
    lib.survive_simple_serial_number.argtypes = [c_vp]
    lib.survive_simple_serial_number.restype = ctypes.c_char_p
    lib.survive_simple_object_get_type.argtypes = [c_vp]
    lib.survive_simple_object_get_type.restype = ctypes.c_int
    lib.survive_simple_object_get_latest_pose.argtypes = [c_vp, ctypes.POINTER(_SurvivePose)]
    lib.survive_simple_object_get_latest_pose.restype = c_d
    lib.survive_simple_object_get_latest_velocity.argtypes = [c_vp, ctypes.POINTER(_SurviveVelocity)]
    lib.survive_simple_object_get_latest_velocity.restype = c_d
    lib.survive_simple_object_charging.argtypes = [c_vp]
    lib.survive_simple_object_charging.restype = ctypes.c_bool
    lib.survive_simple_object_charge_percent.argtypes = [c_vp]
    lib.survive_simple_object_charge_percent.restype = ctypes.c_uint8
    lib.survive_simple_run_time.argtypes = [c_vp]
    lib.survive_simple_run_time.restype = c_d

  def start(self) -> None:
    if self._running:
      return
    (Path.home() / ".config" / "libsurvive").mkdir(parents=True, exist_ok=True)
    lib_path = find_libsurvive_library()
    # Preload libhidapi if present beside libsurvive
    hid_lib = lib_path.parent / ("libhidapi.dylib" if sys.platform == "darwin" else "libhidapi.so")
    if hid_lib.exists():
      ctypes.CDLL(str(hid_lib), mode=ctypes.RTLD_GLOBAL)
    self._lib = ctypes.CDLL(str(lib_path))
    self._bind_api(self._lib)

    argv_list = [b"vive_tracker_reader"] + [a.encode("utf-8") for a in self._extra_args]
    argv_arr = (ctypes.c_char_p * len(argv_list))(*argv_list)
    self._ctx = self._lib.survive_simple_init(len(argv_list), argv_arr)
    if not self._ctx:
      self._error_msg = "survive_simple_init returned NULL"
      raise RuntimeError(self._error_msg)

    self._lib.survive_simple_start_thread(self._ctx)
    self._running = True
    self._start_wall = time.time()
    self._status_msg = "CONNECTED (waiting for tracker lock)"
    self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
    self._poll_thread.start()

  def stop(self) -> None:
    self._running = False
    if self._poll_thread is not None:
      self._poll_thread.join(timeout=1.0)
      self._poll_thread = None
    if self._lib is not None and self._ctx is not None:
      try:
        self._lib.survive_simple_close(self._ctx)
      except Exception:
        pass
      self._ctx = None
    self._status_msg = "STOPPED"

  def _poll_loop(self) -> None:
    assert self._lib is not None and self._ctx is not None
    pose = _SurvivePose()
    vel = _SurviveVelocity()

    while self._running and self._lib.survive_simple_is_running(self._ctx):
      now_wall = time.time()
      sim_t = float(self._lib.survive_simple_run_time(self._ctx))
      trackers: dict[str, dict[str, Any]] = {}
      lighthouses: dict[str, dict[str, Any]] = {}

      obj = self._lib.survive_simple_get_first_object(self._ctx)
      while obj:
        raw_name = self._lib.survive_simple_object_name(obj)
        raw_serial = self._lib.survive_simple_serial_number(obj)
        name = raw_name.decode("utf-8", errors="ignore") if raw_name else "UNKNOWN"
        serial = raw_serial.decode("utf-8", errors="ignore") if raw_serial else ""
        obj_type = int(self._lib.survive_simple_object_get_type(obj))

        pose_ts = float(self._lib.survive_simple_object_get_latest_pose(obj, ctypes.byref(pose)))
        self._lib.survive_simple_object_get_latest_velocity(obj, ctypes.byref(vel))
        px, py, pz = float(pose.Pos[0]), float(pose.Pos[1]), float(pose.Pos[2])
        qw, qx, qy, qz = float(pose.Rot[0]), float(pose.Rot[1]), float(pose.Rot[2]), float(pose.Rot[3])
        vx, vy, vz = float(vel.Pos[0]), float(vel.Pos[1]), float(vel.Pos[2])
        wx, wy, wz = float(vel.AxisAngleRot[0]), float(vel.AxisAngleRot[1]), float(vel.AxisAngleRot[2])

        # Compute live update Hz per device
        key = serial or name
        prev_ts = self._last_pose_ts.get(key, -1.0)
        if pose_ts > 0.0 and pose_ts != prev_ts:
          self._last_pose_ts[key] = pose_ts
          self._update_counts[key] = self._update_counts.get(key, 0) + 1
        win_start = self._hz_window_start.setdefault(key, now_wall)
        if now_wall - win_start >= 1.0:
          self._hz_estimate[key] = self._update_counts.get(key, 0) / max(1e-3, now_wall - win_start)
          self._update_counts[key] = 0
          self._hz_window_start[key] = now_wall

        q_norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
        pos_nonzero = (abs(px) + abs(py) + abs(pz)) > 1e-6
        age_s = max(0.0, sim_t - pose_ts) if pose_ts > 0.0 else 999.0
        tracking_valid = bool(pose_ts > 0.0 and q_norm > 0.5 and pos_nonzero and age_s < 1.5)
        q_unit = quat_normalize((qw, qx, qy, qz)) if q_norm > 0.5 else (1.0, 0.0, 0.0, 0.0)
        euler_deg = quat_to_euler_deg(q_unit)

        rec = {
            "name": name,
            "serial": serial,
            "type": OBJ_TYPE_NAMES.get(obj_type, "UNKNOWN"),
            "pos": [px, py, pz],
            "quat": list(q_unit),
            "euler_deg": list(euler_deg),
            "vel_lin": [vx, vy, vz],
            "vel_ang": [wx, wy, wz],
            "pose_ts": pose_ts,
            "age_s": round(age_s, 3),
            "hz": round(self._hz_estimate.get(key, 0.0), 1),
            "tracking_valid": tracking_valid,
            "charging": bool(self._lib.survive_simple_object_charging(obj)),
            "battery_pct": int(self._lib.survive_simple_object_charge_percent(obj)),
        }

        if obj_type == OBJ_TYPE_LIGHTHOUSE:
          lighthouses[name] = rec
        elif obj_type in (OBJ_TYPE_OBJECT, OBJ_TYPE_HMD):
          trackers[name] = rec

        obj = self._lib.survive_simple_get_next_object(self._ctx, obj)

      n_valid = sum(1 for t in trackers.values() if t["tracking_valid"])
      n_lh = sum(1 for lh in lighthouses.values() if lh["tracking_valid"])
      if n_valid > 0:
        status = f"TRACKING {n_valid}/{len(trackers)} tracker(s) | {n_lh} Base Station(s)"
      elif trackers:
        names = ",".join(sorted(trackers.keys()))
        status = f"DONGLE READY ({names}) — wake/pair tracker (solid green LED)"
      else:
        status = "NO WATCHMAN DONGLE / TRACKER FOUND ON USB"

      with self._lock:
        self._latest_trackers = trackers
        self._latest_lighthouses = lighthouses
        self._status_msg = status

      time.sleep(0.008)  # ~125 Hz polling

  def get_snapshot(self) -> dict[str, Any]:
    with self._lock:
      return {
          "timestamp": time.time(),
          "status": self._status_msg,
          "error": self._error_msg,
          "trackers": [dict(v) for _, v in sorted(self._latest_trackers.items())],
          "lighthouses": [dict(v) for _, v in sorted(self._latest_lighthouses.items())],
      }


class MockTrackerReader:
  """Synthetic 2-tracker + 2-Base-Station generator for offline testing."""

  def __init__(self, dual_mode: bool = False) -> None:
    self._t0 = time.time()
    self._dual_mode = dual_mode

  def start(self) -> None:
    self._t0 = time.time()

  def stop(self) -> None:
    pass

  def get_snapshot(self) -> dict[str, Any]:
    t = time.time() - self._t0
    if self._dual_mode:
      # Simulate DragonBot smoothly orbiting a 0.35m circle inside the Garage Arena
      bx = 0.30 * math.cos(0.45 * t)
      by = 0.25 * math.sin(0.45 * t)
      yaw = 0.5 * math.sin(0.35 * t)
      q = quat_from_z_yaw(yaw)
      ma = rotate_vec_z((0.17, 0.17, 0.36), yaw)
      mb = rotate_vec_z((-0.17, -0.17, 0.36), yaw)
      trackers = [
          {
              "name": "WM0",
              "serial": "MOCK-BASE-A",
              "type": "TRACKER",
              "pos": [bx + ma[0], by + ma[1], ma[2]],
              "quat": list(q),
              "euler_deg": list(quat_to_euler_deg(q)),
              "vel_lin": [0.0, 0.0, 0.0],
              "vel_ang": [0.0, 0.0, 0.0],
              "pose_ts": t,
              "age_s": 0.0,
              "hz": 120.0,
              "tracking_valid": True,
              "charging": False,
              "battery_pct": 92,
          },
          {
              "name": "WM1",
              "serial": "MOCK-BASE-B",
              "type": "TRACKER",
              "pos": [bx + mb[0], by + mb[1], mb[2]],
              "quat": list(q),
              "euler_deg": list(quat_to_euler_deg(q)),
              "vel_lin": [0.0, 0.0, 0.0],
              "vel_ang": [0.0, 0.0, 0.0],
              "pose_ts": t,
              "age_s": 0.0,
              "hz": 120.0,
              "tracking_valid": True,
              "charging": False,
              "battery_pct": 89,
          },
      ]
    else:
      # Single desktop tracker moving gently in a figure-8 above desk surface
      px = 0.18 * math.sin(0.8 * t)
      py = 0.10 * math.sin(1.6 * t)
      pz = 0.04 + 0.04 * math.sin(1.2 * t)
      yaw = 0.45 * math.sin(0.6 * t)
      q = quat_from_z_yaw(yaw)
      trackers = [
          {
              "name": "WM0",
              "serial": "MOCK-DESK-0",
              "type": "TRACKER",
              "pos": [px, py, pz],
              "quat": list(q),
              "euler_deg": list(quat_to_euler_deg(q)),
              "vel_lin": [0.0, 0.0, 0.0],
              "vel_ang": [0.0, 0.0, 0.0],
              "pose_ts": t,
              "age_s": 0.0,
              "hz": 120.0,
              "tracking_valid": True,
              "charging": False,
              "battery_pct": 95,
          }
      ]

    lighthouses = [
        {
            "name": "LH0",
            "serial": "MOCK-BS2-NE",
            "type": "LIGHTHOUSE",
            "pos": [0.60, 2.20, 0.90],
            "quat": [1.0, 0.0, 0.0, 0.0],
            "euler_deg": [0.0, 0.0, 0.0],
            "pose_ts": t,
            "age_s": 0.0,
            "hz": 50.0,
            "tracking_valid": True,
        },
        {
            "name": "LH1",
            "serial": "MOCK-BS2-SE",
            "type": "LIGHTHOUSE",
            "pos": [0.60, -0.50, 0.90],
            "quat": [1.0, 0.0, 0.0, 0.0],
            "euler_deg": [0.0, 0.0, 0.0],
            "pose_ts": t,
            "age_s": 0.0,
            "hz": 50.0,
            "tracking_valid": True,
        },
    ]
    return {
        "timestamp": time.time(),
        "status": f"MOCK TRACKING {len(trackers)} tracker(s) | 2 Base Station(s)",
        "error": "",
        "trackers": trackers,
        "lighthouses": lighthouses,
    }


# ---------------------------------------------------------------------------
# CLI Entrypoint
# ---------------------------------------------------------------------------


def parse_args() -> argparse.Namespace:
  p = argparse.ArgumentParser(
      description="HTC Vive Tracker 3.0 live 6-DOF reader & UDP streamer for DragonBot."
  )
  p.add_argument(
      "--udp",
      default="127.0.0.1:19876",
      help="UDP host:port to stream JSON poses to MuJoCo Studio (default: 127.0.0.1:19876).",
  )
  p.add_argument("--no-udp", action="store_true", help="Disable UDP streaming.")
  p.add_argument("--rate", type=float, default=60.0, help="UDP broadcast rate in Hz (default: 60).")
  p.add_argument("--print-hz", type=float, default=5.0, help="Terminal print rate in Hz (default: 5).")
  p.add_argument("--calib", type=Path, default=DEFAULT_CALIB_PATH, help="Calibration JSON path.")
  p.add_argument("--csv", type=Path, default=None, help="Optional CSV output path for pose logging.")
  p.add_argument("--mock", action="store_true", help="Use synthetic tracker motion (no USB required).")
  p.add_argument("--mock-dual", action="store_true", help="With --mock, simulate 2 base trackers.")
  p.add_argument("--pair", action="store_true", help="Put all Watchman dongles into pairing mode for 15s (hold tracker button 2s until blinking blue).")
  p.add_argument("--duration", type=float, default=0.0, help="Run for N seconds then exit (0=forever).")
  return p.parse_args()


def pair_watchman_dongles(timeout_s: float = 15.0, idle_only: bool = True) -> int:
  """Sends Valve Watchman VIVE_COMMAND_PAIR (0xad) to idle (unpaired) Watchman dongles."""
  import hid  # local import so normal runtime does not require python hidapi

  dongles = list(hid.enumerate(0x28DE, 0x2101))
  if not dongles:
    print("[VivePair] No Watchman Dongle (28de:2101) found on USB.")
    return 1

  opened: list[tuple[str, Any]] = []
  for info in dongles:
    sn = str(info.get("serial_number", "?"))
    try:
      d = hid.device()
      d.open_path(info["path"])
      d.set_nonblocking(True)
      opened.append((sn, d))
    except Exception as exc:
      print(f"[VivePair] Could not open dongle {sn}: {exc}")

  if not opened:
    return 1

  # Detect which dongles already have an active RF tracker so we don't disturb them
  target_devs: list[tuple[str, Any]] = []
  try:
    if idle_only:
      t_chk = time.time()
      active_sns: set[str] = set()
      while time.time() - t_chk < 0.35:
        for sn, d in opened:
          if d.read(64):
            active_sns.add(sn)
        time.sleep(0.01)
      for sn, d in opened:
        if sn in active_sns:
          print(f"[VivePair] Skipping already-connected dongle {sn}.")
        else:
          target_devs.append((sn, d))
      if not target_devs:
        print("[VivePair] All connected Watchman dongles are already receiving live tracker data!")
        return 0
    else:
      target_devs = list(opened)

    pair_pkt = [0xFF, 0xAD, 0x03, 0x01, 0x10, 0x27] + [0x00] * 58
    sns_str = ", ".join(sn for sn, _ in target_devs)
    print(f"[VivePair] Putting idle dongle(s) [{sns_str}] into pairing mode ({timeout_s:.0f}s). Hold Vive Tracker button 2s until LED blinks BLUE...")

    t0 = time.time()
    last_send = 0.0
    while time.time() - t0 < timeout_s:
      now = time.time()
      if now - last_send >= 1.0:
        last_send = now
        for sn, d in target_devs:
          try:
            d.send_feature_report(pair_pkt)
          except Exception as exc:
            print(f"[VivePair] Dongle {sn} send error: {exc}")
      for sn, d in target_devs:
        pkt = d.read(64)
        if pkt:
          print(f"[VivePair] SUCCESS! Dongle {sn} paired and receiving live tracker RF packets (len={len(pkt)})!")
          return 0
      time.sleep(0.05)
    print("[VivePair] Timed out waiting for blinking-blue tracker. Make sure USB power is unplugged and LED is blinking blue.")
    return 2
  finally:
    for _, d in opened:
      d.close()


def main() -> int:
  args = parse_args()
  if args.pair:
    return pair_watchman_dongles()
  calib = GarageFrameCalibration.load(args.calib)

  reader: SurviveTrackerReader | MockTrackerReader
  if args.mock:
    reader = MockTrackerReader(dual_mode=args.mock_dual)
  else:
    reader = SurviveTrackerReader()

  sock: socket.socket | None = None
  udp_addr: tuple[str, int] | None = None
  if not args.no_udp:
    host, port_s = args.udp.rsplit(":", 1)
    udp_addr = (host, int(port_s))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

  csv_file = None
  csv_writer = None
  if args.csv is not None:
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    csv_file = args.csv.open("w", newline="", encoding="utf-8")
    csv_writer = csv.writer(csv_file)
    csv_writer.writerow([
        "wall_time", "name", "serial", "tracking_valid",
        "x", "y", "z", "qw", "qx", "qy", "qz",
        "roll_deg", "pitch_deg", "yaw_deg", "hz",
        "base_mode", "base_x", "base_y", "base_yaw_deg", "baseline_err_mm",
    ])

  stop_flag = False

  def _handle_sig(signum: int, frame: Any) -> None:
    nonlocal stop_flag
    del signum, frame
    stop_flag = True

  signal.signal(signal.SIGINT, _handle_sig)
  signal.signal(signal.SIGTERM, _handle_sig)

  print(f"[ViveReader] Starting ({'MOCK' if args.mock else 'libsurvive native HID'})...")
  if udp_addr:
    print(f"[ViveReader] Streaming UDP JSON -> {udp_addr[0]}:{udp_addr[1]} @ {args.rate:.0f} Hz")
  reader.start()

  t_start = time.time()
  last_print = 0.0
  dt_step = 1.0 / max(1.0, args.rate)
  print_period = 1.0 / max(0.2, args.print_hz)

  try:
    while not stop_flag:
      loop_t = time.time()
      if args.duration > 0.0 and (loop_t - t_start) >= args.duration:
        break

      snap = reader.get_snapshot()

      # Apply Garage calibration transform for dual-tracker base fusion preview
      trackers_g = []
      for t in snap["trackers"]:
        pg, qg = calib.transform_pose(tuple(t["pos"]), tuple(t["quat"]))
        tg = dict(t)
        tg["pos"] = list(pg)
        tg["quat"] = list(qg)
        tg["euler_deg"] = list(quat_to_euler_deg(qg))
        trackers_g.append(tg)

      base_est = fuse_dual_tracker_base_pose(trackers_g, calib)
      payload = {
          "timestamp": snap["timestamp"],
          "status": snap["status"],
          "trackers_raw": snap["trackers"],
          "lighthouses_raw": snap["lighthouses"],
          "base_estimate": asdict(base_est),
      }

      if sock is not None and udp_addr is not None:
        try:
          sock.sendto(json.dumps(payload).encode("utf-8"), udp_addr)
        except OSError:
          pass

      if csv_writer is not None:
        for t in snap["trackers"]:
          csv_writer.writerow([
              f"{snap['timestamp']:.4f}", t["name"], t["serial"], int(t["tracking_valid"]),
              f"{t['pos'][0]:.5f}", f"{t['pos'][1]:.5f}", f"{t['pos'][2]:.5f}",
              f"{t['quat'][0]:.5f}", f"{t['quat'][1]:.5f}", f"{t['quat'][2]:.5f}", f"{t['quat'][3]:.5f}",
              f"{t['euler_deg'][0]:.2f}", f"{t['euler_deg'][1]:.2f}", f"{t['euler_deg'][2]:.2f}",
              f"{t['hz']:.1f}",
              base_est.mode, f"{base_est.x:.5f}", f"{base_est.y:.5f}",
              f"{base_est.yaw_deg:.2f}", f"{base_est.baseline_err_mm:.2f}",
          ])

      if loop_t - last_print >= print_period:
        last_print = loop_t
        lines = [f"[Vive] {snap['status']}"]
        for t in snap["trackers"]:
          lock = "LOCK" if t["tracking_valid"] else "WAIT"
          p = t["pos"]
          e = t["euler_deg"]
          lines.append(
              f"  {t['name']} ({t['serial'] or 'pairing...'}) [{lock}] "
              f"pos=({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f})m "
              f"rpy=({e[0]:+6.1f}, {e[1]:+6.1f}, {e[2]:+6.1f})deg "
              f"{t['hz']:5.1f}Hz bat={t['battery_pct']}%"
          )
        for lh in snap["lighthouses"]:
          if lh["tracking_valid"]:
            p = lh["pos"]
            lines.append(
                f"  {lh['name']} ({lh['serial']}) [BASE STATION] "
                f"pos=({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f})m"
            )
        if base_est.valid:
          lines.append(
              f"  [Base Fusion: {base_est.mode}] "
              f"x={base_est.x:+.3f}m y={base_est.y:+.3f}m yaw={base_est.yaw_deg:+.1f}deg "
              f"baseline_err={base_est.baseline_err_mm:.1f}mm"
          )
        print("\n".join(lines), flush=True)

      sleep_s = dt_step - (time.time() - loop_t)
      if sleep_s > 0.0:
        time.sleep(sleep_s)
  finally:
    reader.stop()
    if sock is not None:
      sock.close()
    if csv_file is not None:
      csv_file.close()

  return 0


if __name__ == "__main__":
  raise SystemExit(main())

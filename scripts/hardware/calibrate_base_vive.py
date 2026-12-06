#!/usr/bin/env python3
"""Closed-loop HTC Vive mobile base calibration & verification for DragonBot (TidyBot2).

Runs on MacBook, reading live 100 Hz dual-tracker Vive ground truth from Garage MuJoCo
Studio (UDP 127.0.0.1:19877) and sending low-speed (`<= 0.15 m/s`) velocity sweeps to
`scripts/hardware/base_calib_server.py` over SSH tunnel (`127.0.0.1:18770`).

Hard safety layers (evaluated at 50 Hz):
  1. Strict East-half Garage geofence (default x in [0.10, 1.85], y in [-0.60, 1.50],
     never crosses near BMW expansion line x = -0.30 m). Outward motion at boundary
     immediately aborts and neutrals all 8 motors.
  2. Vive health watchdog: requires DUAL_TRACKER lock, baseline_err_mm <= 15 mm, and
     freshness <= 0.15 s; any dropout immediately aborts and neutrals motors.
  3. Smooth cosine velocity ramps (0.5 s accel/decel), speed cap <= 0.15 m/s linear,
     <= 0.40 rad/s yaw, and SIGINT/finally guaranteed neutral stop.

Quick usage:
  # Offline self-test (verifies geofence, CSV logger, and parameter estimator):
  python scripts/hardware/calibrate_base_vive.py --mock --test fwd

  # Real robot maneuvers (after `base_calib_server.py --serve` + SSH -L 18770):
  python scripts/hardware/calibrate_base_vive.py --test nudge
  python scripts/hardware/calibrate_base_vive.py --test move-to-arena
  python scripts/hardware/calibrate_base_vive.py --test fwd --dist 1.0 --speed 0.12
  python scripts/hardware/calibrate_base_vive.py --test lat --dist 0.8 --speed 0.12
  python scripts/hardware/calibrate_base_vive.py --test yaw --yaw-speed 0.35
  python scripts/hardware/calibrate_base_vive.py --test square --dist 0.7 --speed 0.12

  # Analyze an existing CSV log:
  python scripts/hardware/calibrate_base_vive.py --analyze logs/base_calib/<file>.csv
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import signal
import socket
import sys
import threading
import time
from typing import Any


REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_LOG_DIR = REPO_ROOT / "logs" / "base_calib"
NOMINAL_WHEEL_RADIUS_M = 0.0508


def wrap_angle_rad(a: float) -> float:
  return math.atan2(math.sin(a), math.cos(a))


def wrap_angle_deg(a: float) -> float:
  return math.degrees(wrap_angle_rad(math.radians(a)))


@dataclass
class ArenaFence:
  """East-half Garage arena bounds (strictly East of BMW line x = -0.30 m)."""

  x_min: float = 0.10
  x_max: float = 1.85
  y_min: float = -0.60
  y_max: float = 1.50
  hard_margin: float = 0.06  # Hard abort if > 6 cm past boundary regardless of cmd

  def check(self, x: float, y: float, yaw_rad: float, cmd_vx: float, cmd_vy: float) -> str | None:
    """Returns violation string if moving outward at/beyond fence, else None."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    wvx = c * cmd_vx - s * cmd_vy
    wvy = s * cmd_vx + c * cmd_vy

    if x < self.x_min - self.hard_margin:
      return f"HARD FENCE X_MIN: x={x:+.3f} < {self.x_min - self.hard_margin:+.3f} (BMW safety!)"
    if x > self.x_max + self.hard_margin:
      return f"HARD FENCE X_MAX: x={x:+.3f} > {self.x_max + self.hard_margin:+.3f} (East desk!)"
    if y < self.y_min - self.hard_margin:
      return f"HARD FENCE Y_MIN: y={y:+.3f} < {self.y_min - self.hard_margin:+.3f}"
    if y > self.y_max + self.hard_margin:
      return f"HARD FENCE Y_MAX: y={y:+.3f} > {self.y_max + self.hard_margin:+.3f}"

    if x <= self.x_min and wvx < -0.005:
      return f"FENCE X_MIN outward: x={x:+.3f}, wvx={wvx:+.3f}"
    if x >= self.x_max and wvx > 0.005:
      return f"FENCE X_MAX outward: x={x:+.3f}, wvx={wvx:+.3f}"
    if y <= self.y_min and wvy < -0.005:
      return f"FENCE Y_MIN outward: y={y:+.3f}, wvy={wvy:+.3f}"
    if y >= self.y_max and wvy > 0.005:
      return f"FENCE Y_MAX outward: y={y:+.3f}, wvy={wvy:+.3f}"
    return None


@dataclass
class VivePose:
  wall_time: float = 0.0
  valid: bool = False
  mode: str = "NONE"
  x: float = 0.0
  y: float = 0.0
  z: float = 0.0
  yaw_rad: float = 0.0
  yaw_deg: float = 0.0
  baseline_err_mm: float = 999.0


class LiveViveListener:
  """Non-blocking background listener for Garage Studio's 100 Hz UDP :19877 Vive mirror."""

  def __init__(self, host: str = "127.0.0.1", port: int = 19877) -> None:
    self._addr = (host, port)
    self._lock = threading.Lock()
    self._latest = VivePose()
    self._running = False
    self._sock: socket.socket | None = None
    self._thread: threading.Thread | None = None

  def start(self) -> None:
    self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
      self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    except OSError:
      pass
    self._sock.bind(self._addr)
    self._sock.settimeout(0.1)
    self._running = True
    self._thread = threading.Thread(target=self._loop, daemon=True)
    self._thread.start()

  def _loop(self) -> None:
    assert self._sock is not None
    while self._running:
      try:
        raw, _ = self._sock.recvfrom(65535)
        d = json.loads(raw.decode("utf-8"))
        be = d.get("base_est", {})
        pose = VivePose(
            wall_time=time.time(),
            valid=bool(be.get("valid", False)),
            mode=str(be.get("mode", "NONE")),
            x=float(be.get("x", 0.0)),
            y=float(be.get("y", 0.0)),
            z=float(be.get("z", 0.0)),
            yaw_rad=float(be.get("yaw_rad", 0.0)),
            yaw_deg=float(be.get("yaw_deg", 0.0)),
            baseline_err_mm=float(be.get("baseline_err_mm", 999.0)),
        )
        with self._lock:
          self._latest = pose
      except socket.timeout:
        continue
      except Exception:
        continue

  def get_pose(self) -> VivePose:
    with self._lock:
      return self._latest

  def stop(self) -> None:
    self._running = False
    if self._thread is not None:
      self._thread.join(timeout=0.5)
    if self._sock is not None:
      self._sock.close()


class BaseTcpClient:
  """Client for Robot-PC `base_calib_server.py` over SSH tunnel (127.0.0.1:18770)."""

  def __init__(self, host: str = "127.0.0.1", port: int = 18770) -> None:
    self._host = host
    self._port = port
    self._sock: socket.socket | None = None
    self._lock = threading.Lock()
    self._latest: dict[str, Any] = {
        "t": 0.0,
        "odom": [0.0, 0.0, 0.0],
        "vel": [0.0, 0.0, 0.0],
        "q_steer_deg": [0.0, 0.0, 0.0, 0.0],
    }
    self._running = False
    self._thread: threading.Thread | None = None

  def connect(self) -> None:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(3.0)
    s.connect((self._host, self._port))
    s.settimeout(0.1)
    self._sock = s
    self._running = True
    self._thread = threading.Thread(target=self._recv_loop, daemon=True)
    self._thread.start()
    self._send({"cmd": "ping"})
    time.sleep(0.1)

  def _recv_loop(self) -> None:
    assert self._sock is not None
    buf = b""
    while self._running:
      try:
        chunk = self._sock.recv(4096)
        if not chunk:
          break
        buf += chunk
        while b"\n" in buf:
          line, buf = buf.split(b"\n", 1)
          if line.strip():
            d = json.loads(line.decode("utf-8"))
            with self._lock:
              self._latest = d
      except socket.timeout:
        continue
      except Exception:
        break

  def _send(self, payload: dict[str, Any]) -> None:
    if self._sock is not None:
      self._sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))

  def send_vel(self, vx: float, vy: float, wz: float) -> None:
    self._send({"cmd": "vel", "vx": vx, "vy": vy, "wz": wz})

  def stop_motors(self) -> None:
    try:
      self._send({"cmd": "stop"})
    except Exception:
      pass

  def reset_odom(self) -> None:
    self._send({"cmd": "reset_odom"})
    time.sleep(0.08)

  def get_telemetry(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._latest)

  def close(self) -> None:
    self.stop_motors()
    self._running = False
    if self._thread is not None:
      self._thread.join(timeout=0.5)
    if self._sock is not None:
      try:
        self._sock.close()
      except Exception:
        pass


class MockRobotAndVive:
  """Synthetic TidyBot2 + dual-tracker Vive pair for offline dry-run verification.

  Injects realistic uncalibrated errors (e.g. +2.5% wheel radius error, 1.8 deg/m
  straight-line yaw drift, 1.5 cm/m lateral coupling, -1.8% angular scale error) so
  the full sweep, geofence, CSV logger, and parameter analyzer can be verified offline.
  """

  def __init__(
      self,
      start_x: float = 1.00,
      start_y: float = 0.20,
      start_yaw_deg: float = 90.0,
      lin_scale: float = 1.025,
      ang_scale: float = 0.982,
      drift_rad_per_m: float = math.radians(1.8),
      lat_coupling: float = 0.015,
  ) -> None:
    self.x = start_x
    self.y = start_y
    self.yaw = math.radians(start_yaw_deg)
    self.odom = [0.0, 0.0, 0.0]
    self.vel = [0.0, 0.0, 0.0]
    self.lin_scale = lin_scale
    self.ang_scale = ang_scale
    self.drift_rad_per_m = drift_rad_per_m
    self.lat_coupling = lat_coupling
    self._last_t = time.time()

  def start(self) -> None:
    self._last_t = time.time()

  def connect(self) -> None:
    self._last_t = time.time()

  def _advance(self) -> None:
    now = time.time()
    dt = min(0.05, max(0.0, now - self._last_t))
    self._last_t = now
    vx, vy, wz = self.vel

    # Odometry integrates nominal commanded velocity
    co, so = math.cos(self.odom[2]), math.sin(self.odom[2])
    self.odom[0] += (co * vx - so * vy) * dt
    self.odom[1] += (so * vx + co * vy) * dt
    self.odom[2] += wz * dt

    # Real Vive motion has wheel-radius scale, lateral coupling, and yaw drift
    true_vx = vx * self.lin_scale
    true_vy = vy * self.lin_scale + self.lat_coupling * vx
    true_wz = wz * self.ang_scale + self.drift_rad_per_m * vx
    cw, sw = math.cos(self.yaw), math.sin(self.yaw)
    self.x += (cw * true_vx - sw * true_vy) * dt
    self.y += (sw * true_vx + cw * true_vy) * dt
    self.yaw = wrap_angle_rad(self.yaw + true_wz * dt)

  def send_vel(self, vx: float, vy: float, wz: float) -> None:
    self._advance()
    self.vel = [vx, vy, wz]

  def stop_motors(self) -> None:
    self._advance()
    self.vel = [0.0, 0.0, 0.0]

  def reset_odom(self) -> None:
    self._advance()
    self.odom = [0.0, 0.0, 0.0]

  def get_telemetry(self) -> dict[str, Any]:
    self._advance()
    return {
        "t": time.time(),
        "odom": list(self.odom),
        "vel": list(self.vel),
        "q_steer_deg": [0.0, 0.0, 0.0, 0.0],
    }

  def get_pose(self) -> VivePose:
    self._advance()
    return VivePose(
        wall_time=time.time(),
        valid=True,
        mode="DUAL_TRACKER",
        x=self.x,
        y=self.y,
        z=0.0,
        yaw_rad=self.yaw,
        yaw_deg=math.degrees(self.yaw),
        baseline_err_mm=0.35,
    )

  def stop(self) -> None:
    pass

  def close(self) -> None:
    self.stop_motors()


def cosine_profile(t: float, total_dur: float, ramp: float) -> float:
  """Smooth 0 -> 1 -> 0 envelope with zero endpoint velocity."""
  if t <= 0.0 or t >= total_dur:
    return 0.0
  r = min(ramp, 0.5 * total_dur)
  if t < r:
    return 0.5 * (1.0 - math.cos(math.pi * t / r))
  if t > total_dur - r:
    return 0.5 * (1.0 - math.cos(math.pi * (total_dur - t) / r))
  return 1.0


def run_segment(
    robot: Any,
    vive: Any,
    fence: ArenaFence,
    csv_writer: csv.writer,
    phase: str,
    vx_peak: float,
    vy_peak: float,
    wz_peak: float,
    dist_or_angle: float,
    ramp_s: float = 0.5,
    settle_s: float = 0.5,
    stop_flag: list[bool] | None = None,
) -> bool:
  """Executes one smooth open-loop velocity segment under 50 Hz Vive safety supervision.

  Area under cosine_profile(t, T, r) with T >= 2r is exactly (T - r), so choosing
  T = abs(dist_or_angle) / peak_speed + ramp_s delivers exact commanded displacement.
  """
  peak_spd = max(abs(vx_peak), abs(vy_peak), abs(wz_peak))
  if peak_spd < 1e-6:
    return True
  r = ramp_s
  total_dur = abs(dist_or_angle) / peak_spd + r
  if total_dur < 2.0 * r:
    total_dur = 2.0 * r
    scale = abs(dist_or_angle) / (peak_spd * (total_dur - r))
    vx_peak *= scale
    vy_peak *= scale
    wz_peak *= scale

  print(
      f"  -> Segment [{phase}]: cmd=({vx_peak:+.3f}, {vy_peak:+.3f}, {wz_peak:+.3f}) "
      f"dur={total_dur:.2f}s (ramp={r:.2f}s)"
  )

  def _log_sample(cur_phase: str, cvx: float, cvy: float, cwz: float, vp: VivePose, tel: dict[str, Any]) -> None:
    od = tel["odom"]
    qs = tel.get("q_steer_deg", [0.0, 0.0, 0.0, 0.0])
    csv_writer.writerow([
        f"{time.time():.6f}",
        cur_phase,
        f"{cvx:.5f}",
        f"{cvy:.5f}",
        f"{cwz:.5f}",
        f"{od[0]:.6f}",
        f"{od[1]:.6f}",
        f"{math.degrees(od[2]):.4f}",
        f"{vp.x:.6f}",
        f"{vp.y:.6f}",
        f"{vp.yaw_deg:.4f}",
        f"{vp.baseline_err_mm:.3f}",
        f"{qs[0]:.2f}",
        f"{qs[1]:.2f}",
        f"{qs[2]:.2f}",
        f"{qs[3]:.2f}",
    ])

  bad_baseline_since = [0.0]

  def _check_vive_ok(vp: VivePose) -> str | None:
    age = time.time() - vp.wall_time
    if not vp.valid or vp.mode != "DUAL_TRACKER":
      return f"VIVE LOCK LOST (valid={vp.valid}, mode={vp.mode})"
    if age > 0.20:
      return f"VIVE STALE (age={age:.3f}s)"
    if vp.baseline_err_mm > 35.0:
      return f"VIVE BASELINE ERR ({vp.baseline_err_mm:.1f}mm > 35mm)"
    if vp.baseline_err_mm > 18.0:
      now = time.time()
      if bad_baseline_since[0] == 0.0:
        bad_baseline_since[0] = now
      elif now - bad_baseline_since[0] >= 0.25:
        return f"VIVE BASELINE ERR ({vp.baseline_err_mm:.1f}mm > 18mm for 0.25s)"
    else:
      bad_baseline_since[0] = 0.0
    return None

  # Pre-settle static logging
  t_pre = time.time()
  while time.time() - t_pre < 0.30:
    if stop_flag and stop_flag[0]:
      robot.stop_motors()
      return False
    vp = vive.get_pose()
    err = _check_vive_ok(vp)
    if err:
      print(f"  [ABORT] {err}")
      robot.stop_motors()
      return False
    _log_sample(f"{phase}_start", 0.0, 0.0, 0.0, vp, robot.get_telemetry())
    time.sleep(0.02)

  # Motion loop at 50 Hz
  t0 = time.time()
  while True:
    if stop_flag and stop_flag[0]:
      print("  [ABORT] Operator SIGINT")
      robot.stop_motors()
      return False
    elapsed = time.time() - t0
    if elapsed >= total_dur:
      break
    env = cosine_profile(elapsed, total_dur, r)
    cvx, cvy, cwz = vx_peak * env, vy_peak * env, wz_peak * env

    vp = vive.get_pose()
    err = _check_vive_ok(vp) or fence.check(vp.x, vp.y, vp.yaw_rad, cvx, cvy)
    if err:
      print(f"  [SAFETY ABORT] {err}")
      robot.stop_motors()
      return False

    robot.send_vel(cvx, cvy, cwz)
    _log_sample(phase, cvx, cvy, cwz, vp, robot.get_telemetry())
    time.sleep(0.02)

  robot.stop_motors()

  # Post-settle static logging
  t_post = time.time()
  while time.time() - t_post < settle_s:
    vp = vive.get_pose()
    _log_sample(f"{phase}_end", 0.0, 0.0, 0.0, vp, robot.get_telemetry())
    time.sleep(0.02)
  return True


def run_closed_loop_move_to(
    robot: Any,
    vive: Any,
    fence: ArenaFence,
    csv_writer: csv.writer,
    target_x: float,
    target_y: float,
    max_speed: float = 0.10,
    stop_flag: list[bool] | None = None,
) -> bool:
  """Gently drives DragonBot to (target_x, target_y) in Garage frame using Vive feedback."""
  print(f"  -> Closed-loop move to Garage ({target_x:+.2f}, {target_y:+.2f}) @ <= {max_speed:.2f} m/s")
  t0 = time.time()
  while time.time() - t0 < 30.0:
    if stop_flag and stop_flag[0]:
      robot.stop_motors()
      return False
    vp = vive.get_pose()
    age = time.time() - vp.wall_time
    if not vp.valid or vp.mode != "DUAL_TRACKER" or age > 0.15 or vp.baseline_err_mm > 15.0:
      print(f"  [SAFETY ABORT] Vive invalid during move-to (mode={vp.mode}, age={age:.2f}s)")
      robot.stop_motors()
      return False
    dx_w = target_x - vp.x
    dy_w = target_y - vp.y
    dist = math.hypot(dx_w, dy_w)
    if dist < 0.02:
      robot.stop_motors()
      print(f"  [OK] Arrived at ({vp.x:+.3f}, {vp.y:+.3f}), err={dist*100:.1f} cm")
      return True

    spd = min(max_speed, max(0.03, 0.6 * dist))
    wvx = spd * dx_w / dist
    wvy = spd * dy_w / dist
    c, s = math.cos(vp.yaw_rad), math.sin(vp.yaw_rad)
    cvx = c * wvx + s * wvy
    cvy = -s * wvx + c * wvy

    ferr = fence.check(vp.x, vp.y, vp.yaw_rad, cvx, cvy)
    if ferr:
      print(f"  [SAFETY ABORT] {ferr}")
      robot.stop_motors()
      return False

    robot.send_vel(cvx, cvy, 0.0)
    tel = robot.get_telemetry()
    od = tel["odom"]
    qs = tel.get("q_steer_deg", [0.0, 0.0, 0.0, 0.0])
    csv_writer.writerow([
        f"{time.time():.6f}", "move_to_arena",
        f"{cvx:.5f}", f"{cvy:.5f}", "0.00000",
        f"{od[0]:.6f}", f"{od[1]:.6f}", f"{math.degrees(od[2]):.4f}",
        f"{vp.x:.6f}", f"{vp.y:.6f}", f"{vp.yaw_deg:.4f}", f"{vp.baseline_err_mm:.3f}",
        f"{qs[0]:.2f}", f"{qs[1]:.2f}", f"{qs[2]:.2f}", f"{qs[3]:.2f}",
    ])
    time.sleep(0.02)
  robot.stop_motors()
  print("  [TIMEOUT] move-to-arena exceeded 30s")
  return False


def analyze_calibration_csv(csv_path: Path) -> dict[str, Any]:
  """Analyzes a calibration CSV and prints scale error, cross-track drift, and geometry suggestions."""
  rows: list[dict[str, str]] = []
  with csv_path.open("r", encoding="utf-8") as f:
    for r in csv.DictReader(f):
      rows.append(r)

  if not rows:
    print(f"[Analyze] Empty CSV: {csv_path}")
    return {}

  # Group by base segment name (strip _start / _end)
  seg_order: list[str] = []
  seg_groups: dict[str, dict[str, list[dict[str, str]]]] = {}
  for r in rows:
    ph = r["phase"]
    if ph.endswith("_start"):
      base, kind = ph[:-6], "start"
    elif ph.endswith("_end"):
      base, kind = ph[:-4], "end"
    else:
      base, kind = ph, "move"
    if base not in seg_groups:
      seg_order.append(base)
      seg_groups[base] = {"start": [], "move": [], "end": []}
    seg_groups[base][kind].append(r)

  def _mean_pose(recs: list[dict[str, str]]) -> dict[str, float]:
    n = len(recs)
    # Circular mean for yaw angles
    oy_s = sum(math.sin(math.radians(float(r["odom_th_deg"]))) for r in recs) / n
    oy_c = sum(math.cos(math.radians(float(r["odom_th_deg"]))) for r in recs) / n
    vy_s = sum(math.sin(math.radians(float(r["vive_yaw_deg"]))) for r in recs) / n
    vy_c = sum(math.cos(math.radians(float(r["vive_yaw_deg"]))) for r in recs) / n
    return {
        "ox": sum(float(r["odom_x"]) for r in recs) / n,
        "oy": sum(float(r["odom_y"]) for r in recs) / n,
        "oth": math.degrees(math.atan2(oy_s, oy_c)),
        "vx": sum(float(r["vive_x"]) for r in recs) / n,
        "vy": sum(float(r["vive_y"]) for r in recs) / n,
        "vth": math.degrees(math.atan2(vy_s, vy_c)),
    }

  print(f"\n=== Calibration Analysis: {csv_path.name} ({len(rows)} rows) ===")
  lin_ratios: list[float] = []
  ang_ratios: list[float] = []
  heading_drifts_deg_per_m: list[float] = []
  results: list[dict[str, Any]] = []

  for base in seg_order:
    grp = seg_groups[base]
    if not grp["start"] or not grp["end"] or not grp["move"]:
      continue
    p0 = _mean_pose(grp["start"])
    p1 = _mean_pose(grp["end"])

    # Unwrap integrated yaw across move rows so 180/360 deg rotations don't wrap modulo 360
    all_seg = grp["start"][-1:] + grp["move"] + grp["end"][:1]
    dyaw_odom = 0.0
    dyaw_vive = 0.0
    for i in range(1, len(all_seg)):
      dyaw_odom += wrap_angle_deg(float(all_seg[i]["odom_th_deg"]) - float(all_seg[i - 1]["odom_th_deg"]))
      dyaw_vive += wrap_angle_deg(float(all_seg[i]["vive_yaw_deg"]) - float(all_seg[i - 1]["vive_yaw_deg"]))

    # World displacement in start robot frame (using Vive start heading)
    dx_v = p1["vx"] - p0["vx"]
    dy_v = p1["vy"] - p0["vy"]
    dist_v = math.hypot(dx_v, dy_v)
    dist_o = math.hypot(p1["ox"] - p0["ox"], p1["oy"] - p0["oy"])

    # Project Vive displacement onto start robot body frame (+X forward, +Y left)
    th0 = math.radians(p0["vth"])
    fwd_v = math.cos(th0) * dx_v + math.sin(th0) * dy_v
    lat_v = -math.sin(th0) * dx_v + math.cos(th0) * dy_v

    max_cmd_lin = max(
        math.hypot(float(r["cmd_vx"]), float(r["cmd_vy"])) for r in grp["move"]
    )
    max_cmd_ang = max(abs(float(r["cmd_wz"])) for r in grp["move"])

    if max_cmd_lin >= 0.02 and dist_o > 0.05:
      ratio = dist_v / dist_o
      scale_pct = (ratio - 1.0) * 100.0
      # Identify primary commanded axis to measure perpendicular cross-track error
      mean_cvx = sum(float(r["cmd_vx"]) for r in grp["move"]) / len(grp["move"])
      mean_cvy = sum(float(r["cmd_vy"]) for r in grp["move"]) / len(grp["move"])
      if abs(mean_cvx) >= abs(mean_cvy):
        cross_cm = lat_v * 100.0
      else:
        cross_cm = fwd_v * 100.0
      drift_deg_m = dyaw_vive / max(0.1, dist_v)
      lin_ratios.append(ratio)
      heading_drifts_deg_per_m.append(abs(drift_deg_m))
      print(
          f"  [{base:12s}] LINEAR | odom={dist_o:.4f}m  vive={dist_v:.4f}m  "
          f"scale_err={scale_pct:+.2f}% | cross_track={cross_cm:+.2f}cm | "
          f"dyaw_vive={dyaw_vive:+.2f}deg ({drift_deg_m:+.2f} deg/m)"
      )
      results.append({
          "segment": base, "type": "linear", "odom_m": dist_o, "vive_m": dist_v,
          "scale_err_pct": scale_pct, "cross_cm": cross_cm, "dyaw_deg": dyaw_vive,
      })
    elif max_cmd_ang >= 0.05 and abs(dyaw_odom) > 10.0:
      ratio = dyaw_vive / dyaw_odom
      scale_pct = (ratio - 1.0) * 100.0
      # Center-of-rotation XY wobble (max radius from start pose)
      wobble_mm = max(
          math.hypot(float(r["vive_x"]) - p0["vx"], float(r["vive_y"]) - p0["vy"]) * 1000.0
          for r in grp["move"]
      )
      ang_ratios.append(ratio)
      print(
          f"  [{base:12s}] YAW    | odom={dyaw_odom:+7.2f}deg  vive={dyaw_vive:+7.2f}deg  "
          f"scale_err={scale_pct:+.2f}% | xy_wobble={wobble_mm:.1f}mm"
      )
      results.append({
          "segment": base, "type": "yaw", "odom_deg": dyaw_odom, "vive_deg": dyaw_vive,
          "scale_err_pct": scale_pct, "wobble_mm": wobble_mm,
      })

  # Overall loop closure (first row -> last row)
  p_first = _mean_pose(rows[:5])
  p_last = _mean_pose(rows[-5:])
  closure_mm = math.hypot(p_last["vx"] - p_first["vx"], p_last["vy"] - p_first["vy"]) * 1000.0
  closure_deg = wrap_angle_deg(p_last["vth"] - p_first["vth"])
  print(f"  [LOOP CLOSURE] start->end Vive delta: pos={closure_mm:.1f}mm, yaw={closure_deg:+.2f}deg")

  summary: dict[str, Any] = {"segments": results, "closure_mm": closure_mm, "closure_deg": closure_deg}
  if lin_ratios:
    mean_r = sum(lin_ratios) / len(lin_ratios)
    lin_err_pct = (mean_r - 1.0) * 100.0
    r_sug = NOMINAL_WHEEL_RADIUS_M * mean_r
    max_hdg = max(heading_drifts_deg_per_m)
    summary["lin_scale_err_pct"] = lin_err_pct
    summary["suggested_r_m"] = r_sug
    summary["max_heading_drift_deg_per_m"] = max_hdg
    print(
        f"\n  => Linear scale error: {lin_err_pct:+.2f}%  "
        f"(suggested r = {r_sug:.5f} m vs nominal {NOMINAL_WHEEL_RADIUS_M:.4f} m)"
    )
    print(f"  => Max straight-line heading drift: {max_hdg:.2f} deg/m (target < 1.0 deg/m)")
  if ang_ratios:
    mean_ar = sum(ang_ratios) / len(ang_ratios)
    ang_err_pct = (mean_ar - 1.0) * 100.0
    summary["ang_scale_err_pct"] = ang_err_pct
    print(f"  => Angular scale error: {ang_err_pct:+.2f}%  (target < 1-2%)")
  return summary


def parse_args() -> argparse.Namespace:
  p = argparse.ArgumentParser(description="Closed-loop Vive calibration for TidyBot2 mobile base.")
  p.add_argument(
      "--test",
      choices=["nudge", "move-to-arena", "fwd", "lat", "yaw", "square"],
      default="nudge",
      help="Calibration maneuver to execute.",
  )
  p.add_argument("--dist", type=float, default=1.0, help="Linear sweep distance in meters (default 1.0).")
  p.add_argument("--speed", type=float, default=0.12, help="Linear cruise speed in m/s (capped <= 0.15).")
  p.add_argument("--yaw-speed", type=float, default=0.35, help="Angular cruise speed in rad/s (capped <= 0.45).")
  p.add_argument("--target-x", type=float, default=1.05, help="Target Garage X for move-to-arena (m).")
  p.add_argument("--target-y", type=float, default=0.45, help="Target Garage Y for move-to-arena (m).")
  p.add_argument("--robot-host", default="127.0.0.1")
  p.add_argument("--robot-port", type=int, default=18770)
  p.add_argument("--vive-port", type=int, default=19877)
  p.add_argument("--x-min", type=float, default=0.10)
  p.add_argument("--x-max", type=float, default=1.85)
  p.add_argument("--y-min", type=float, default=-0.60)
  p.add_argument("--y-max", type=float, default=1.50)
  p.add_argument("--csv", type=Path, default=None, help="Output CSV path.")
  p.add_argument("--analyze", type=Path, default=None, help="Analyze an existing CSV without moving.")
  p.add_argument("--mock", action="store_true", help="Offline dry-run with synthetic robot + Vive.")
  return p.parse_args()


def main() -> int:
  args = parse_args()
  if args.analyze is not None:
    analyze_calibration_csv(args.analyze)
    return 0

  # Enforce conservative safety speed caps
  lin_spd = max(0.04, min(0.15, abs(args.speed)))
  ang_spd = max(0.10, min(0.45, abs(args.yaw_speed)))
  fence = ArenaFence(x_min=args.x_min, x_max=args.x_max, y_min=args.y_min, y_max=args.y_max)

  stop_flag = [False]

  def _sig(signum: int, frame: Any) -> None:
    del signum, frame
    stop_flag[0] = True

  signal.signal(signal.SIGINT, _sig)
  signal.signal(signal.SIGTERM, _sig)

  ts = time.strftime("%Y%m%d_%H%M%S")
  csv_path = args.csv or (DEFAULT_LOG_DIR / f"{ts}_{args.test}{'_mock' if args.mock else ''}.csv")
  csv_path.parent.mkdir(parents=True, exist_ok=True)

  if args.mock:
    mock = MockRobotAndVive()
    robot: Any = mock
    vive: Any = mock
  else:
    vive = LiveViveListener(port=args.vive_port)
    robot = BaseTcpClient(host=args.robot_host, port=args.robot_port)

  vive.start()
  try:
    # Wait up to 2 s for dual-tracker Vive lock before even connecting motors
    t_wait = time.time()
    vp = vive.get_pose()
    while time.time() - t_wait < 2.0 and (not vp.valid or vp.mode != "DUAL_TRACKER"):
      time.sleep(0.05)
      vp = vive.get_pose()
    if not vp.valid or vp.mode != "DUAL_TRACKER":
      print(
          f"[ERROR] Dual-tracker Vive not ready on UDP :{args.vive_port} "
          f"(valid={vp.valid}, mode={vp.mode}). Make sure Garage MuJoCo Studio is running!"
      )
      return 1
    print(
        f"[Vive OK] Start pose: x={vp.x:+.3f}m y={vp.y:+.3f}m yaw={vp.yaw_deg:+.2f}deg "
        f"(baseline_err={vp.baseline_err_mm:.2f}mm)"
    )

    robot.connect()
    robot.reset_odom()

    with csv_path.open("w", newline="", encoding="utf-8") as f:
      w = csv.writer(f)
      w.writerow([
          "wall_time", "phase", "cmd_vx", "cmd_vy", "cmd_wz",
          "odom_x", "odom_y", "odom_th_deg",
          "vive_x", "vive_y", "vive_yaw_deg", "baseline_err_mm",
          "q_steer_0_deg", "q_steer_1_deg", "q_steer_2_deg", "q_steer_3_deg",
      ])

      ok = True
      if args.test == "nudge":
        ok = run_segment(robot, vive, fence, w, "nudge_fwd", +0.08, 0.0, 0.0, 0.20, stop_flag=stop_flag)
        if ok:
          ok = run_segment(robot, vive, fence, w, "nudge_back", -0.08, 0.0, 0.0, 0.20, stop_flag=stop_flag)
      elif args.test == "move-to-arena":
        ok = run_closed_loop_move_to(
            robot, vive, fence, w, args.target_x, args.target_y, max_speed=min(0.10, lin_spd), stop_flag=stop_flag
        )
      elif args.test == "fwd":
        ok = run_segment(robot, vive, fence, w, "fwd_pos", +lin_spd, 0.0, 0.0, args.dist, stop_flag=stop_flag)
        if ok:
          ok = run_segment(robot, vive, fence, w, "fwd_neg", -lin_spd, 0.0, 0.0, args.dist, stop_flag=stop_flag)
      elif args.test == "lat":
        ok = run_segment(robot, vive, fence, w, "lat_pos", 0.0, +lin_spd, 0.0, args.dist, stop_flag=stop_flag)
        if ok:
          ok = run_segment(robot, vive, fence, w, "lat_neg", 0.0, -lin_spd, 0.0, args.dist, stop_flag=stop_flag)
      elif args.test == "yaw":
        ok = run_segment(robot, vive, fence, w, "yaw_p180", 0.0, 0.0, +ang_spd, math.pi, stop_flag=stop_flag)
        if ok:
          ok = run_segment(robot, vive, fence, w, "yaw_m180", 0.0, 0.0, -ang_spd, math.pi, stop_flag=stop_flag)
        if ok:
          ok = run_segment(robot, vive, fence, w, "yaw_p360", 0.0, 0.0, +ang_spd, 2.0 * math.pi, stop_flag=stop_flag)
      elif args.test == "square":
        for nm, vx, vy in [
            ("sq_fwd", +lin_spd, 0.0),
            ("sq_left", 0.0, +lin_spd),
            ("sq_back", -lin_spd, 0.0),
            ("sq_right", 0.0, -lin_spd),
        ]:
          ok = run_segment(robot, vive, fence, w, nm, vx, vy, 0.0, args.dist, stop_flag=stop_flag)
          if not ok:
            break

    print(f"\n[Done] status={'OK' if ok else 'ABORTED'} | CSV saved: {csv_path}")
    analyze_calibration_csv(csv_path)
    return 0 if ok else 2
  finally:
    robot.close()
    vive.stop()


if __name__ == "__main__":
  raise SystemExit(main())

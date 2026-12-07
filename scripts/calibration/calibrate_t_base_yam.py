#!/usr/bin/env python3
"""Calibrate 6-DOF `T_base_yam` (TidyBot2 base_link -> YAM yam_mount) using HTC Vive + YAM FK.

Why this works with zero manual ruler/origin guesswork:
  1. Keep the mobile base stationary and record `T_world_base` from BOTH base-mounted
     Vive Trackers (`LHR-37E5D7F6` base_a + `LHR-9DEC1F7D` base_b).
  2. Temporarily attach Vive Tracker #2 (`LHR-37E5D7F6`) rigidly to the YAM wrist
     (`link_6` / white adapter) at ANY rigid orientation/offset — you do NOT need to
     measure `T_ee_tracker`. Tracker #1 (`LHR-9DEC1F7D`) stays on `base_b` as a
     sub-millimeter stationary witness verifying the mobile base never moves!
  3. Capture 12-18 diverse collision-safe YAM poses `(q_yam, T_world_tracker2)`.
  4. Solve `T_base_tracker(i) = T_base_yam @ FK_yam(q_i) @ T_ee_tracker` via global
     Park-Martin `AX=XB` init + SE(3) Huber-LM refinement + Leave-One-Out CV (LOOCV).

Modes:
  # 1. Offline synthetic self-test (verifies solver, LOOCV, & MuJoCo FK parity):
  $VENV scripts/calibration/calibrate_t_base_yam.py --mock

  # 2. Record stationary base pose T_world_base from live 2-tracker Vive lock:
  $VENV scripts/calibration/calibrate_t_base_yam.py --mode record-base \
      --out logs/t_base_yam_session.json

  # 3. After mounting Tracker #2 on YAM wrist, run safe collision-guarded capture sweep:
  $VENV scripts/calibration/calibrate_t_base_yam.py --mode capture-sweep \
      --input logs/t_base_yam_session.json --wrist-tracker LHR-37E5D7F6

  # (Or passive manual capture while jogging via SpaceMouse/Studio:)
  $VENV scripts/calibration/calibrate_t_base_yam.py --mode capture-manual \
      --input logs/t_base_yam_session.json --wrist-tracker LHR-37E5D7F6

  # 4. Solve 6-DOF T_base_yam + LOOCV + optionally apply to dragonbot.xml:
  $VENV scripts/calibration/calibrate_t_base_yam.py --mode solve \
      --input logs/t_base_yam_session.json --apply-xml
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import signal
import socket
import sys
import time
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))
if str(Path(__file__).resolve().parent) not in sys.path:
  sys.path.insert(0, str(Path(__file__).resolve().parent))

from calib_common import (  # noqa: E402
    DRAGONBOT_XML,
    T_BASE_YAM_PATH,
    YamKinematics,
    average_se3,
    make_se3,
    pose_error_mm_deg,
    robust_least_squares,
    rot_to_euler_zyx_deg,
    se3_from_pos_quat,
    se3_from_vec6,
    se3_inv,
    se3_to_pos_quat,
    so3_exp,
    so3_log,
    update_yam_mount_in_xml,
)

VIVE_CALIB_PATH = REPO_ROOT / "config" / "vive_calibration.json"
VIVE_LIVE_FILE = Path("/tmp/dragonbot_vive_live.json")

# 16 diverse, collision-safe YAM calibration waypoints (rad) spanning J1..J6.
# Every transition is validated by DragonbotCollisionGuard before any real motion.
SAFE_SWEEP_WAYPOINTS: list[list[float]] = [
    [0.00, 0.55, 0.85, 0.00, 0.00, 0.00],
    [0.35, 0.65, 0.95, 0.40, 0.35, 0.50],
    [-0.35, 0.65, 0.95, -0.40, -0.35, -0.50],
    [0.55, 0.85, 1.15, 0.55, -0.45, 0.85],
    [-0.55, 0.85, 1.15, -0.55, 0.45, -0.85],
    [0.20, 1.10, 1.45, -0.50, 0.50, 1.10],
    [-0.20, 1.10, 1.45, 0.50, -0.50, -1.10],
    [0.75, 0.70, 0.80, -0.35, 0.60, -0.60],
    [-0.75, 0.70, 0.80, 0.35, -0.60, 0.60],
    [0.00, 1.25, 1.70, 0.65, 0.25, 0.95],
    [0.45, 1.20, 1.65, -0.65, -0.55, -0.95],
    [-0.45, 1.20, 1.65, 0.65, 0.55, 0.95],
    [0.15, 0.90, 1.10, 0.80, -0.65, 0.30],
    [-0.15, 0.90, 1.10, -0.80, 0.65, -0.30],
    [0.60, 1.00, 1.35, 0.25, 0.70, -1.20],
    [-0.60, 1.00, 1.35, -0.25, -0.70, 1.20],
]


# ---------------------------------------------------------------------------
# Global Closed-Form + Nonlinear SE(3) Solver & LOOCV for B_i = X @ A_i @ Y
# ---------------------------------------------------------------------------


@dataclass
class TBaseYamSolution:
  T_base_yam: np.ndarray
  T_ee_tracker: np.ndarray
  pos_err_mm: np.ndarray
  rot_err_deg: np.ndarray
  rms_pos_mm: float
  max_pos_mm: float
  rms_rot_deg: float
  max_rot_deg: float
  loocv_pos_mm: np.ndarray | None
  loocv_rot_deg: np.ndarray | None
  loocv_rms_pos_mm: float | None
  loocv_max_pos_mm: float | None
  loocv_rms_rot_deg: float | None
  loocv_max_rot_deg: float | None
  cond_number: float
  num_poses: int
  num_pairs_used: int


def _closed_form_init_ax_yb(
    A_list: list[np.ndarray],
    B_list: list[np.ndarray],
    min_pair_angle_deg: float = 12.0,
) -> tuple[np.ndarray, np.ndarray, int, float]:
  """Global closed-form initializer for B_i = X @ A_i @ Y via Park-Martin SVD + LLS."""
  n = len(A_list)
  if n < 3:
    raise ValueError(f"Need at least 3 poses (recommended >= 12), got {n}")

  M = np.zeros((3, 3), dtype=np.float64)
  min_rad = math.radians(min_pair_angle_deg)
  n_pairs = 0

  for i in range(n):
    Ai_inv = se3_inv(A_list[i])
    Bi_inv = se3_inv(B_list[i])
    for j in range(i + 1, n):
      C = Ai_inv @ A_list[j]
      D = Bi_inv @ B_list[j]
      alpha = so3_log(C[:3, :3])
      beta = so3_log(D[:3, :3])
      na = float(np.linalg.norm(alpha))
      nb = float(np.linalg.norm(beta))
      if na < min_rad or nb < min_rad:
        continue
      if na > math.pi - 0.15 or nb > math.pi - 0.15:
        continue
      M += np.outer(alpha, beta)
      n_pairs += 1

  if n_pairs < 3:
    raise ValueError(
        f"Insufficient 3D rotation diversity across poses ({n_pairs} pairs > {min_pair_angle_deg} deg). "
        "Capture poses spanning at least 2 distinct rotation axes (J1, J4, J5, J6)."
    )

  U, _, Vt = np.linalg.svd(M)
  det_sign = 1.0 if np.linalg.det(U @ Vt) >= 0.0 else -1.0
  R_Y = U @ np.diag([1.0, 1.0, det_sign]) @ Vt

  R_X_samples = [make_se3(B[:3, :3] @ R_Y.T @ A[:3, :3].T, np.zeros(3)) for A, B in zip(A_list, B_list)]
  R_X = average_se3(R_X_samples)[:3, :3]

  H = np.zeros((3 * n, 6), dtype=np.float64)
  rhs = np.zeros(3 * n, dtype=np.float64)
  for i, (A, B) in enumerate(zip(A_list, B_list)):
    H[3 * i:3 * i + 3, 0:3] = np.eye(3)
    H[3 * i:3 * i + 3, 3:6] = R_X @ A[:3, :3]
    rhs[3 * i:3 * i + 3] = B[:3, 3] - R_X @ A[:3, 3]

  sol, _, _, svals = np.linalg.lstsq(H, rhs, rcond=None)
  cond = float(svals[0] / max(svals[-1], 1e-12))
  return make_se3(R_X, sol[0:3]), make_se3(R_Y, sol[3:6]), n_pairs, cond


def _solve_core(
    A_list: list[np.ndarray],
    B_list: list[np.ndarray],
    rot_weight_mm_per_deg: float = 2.0,
) -> tuple[np.ndarray, np.ndarray, int, float]:
  X0, Y0, n_pairs, cond = _closed_form_init_ax_yb(A_list, B_list)

  def residual_fn(params: np.ndarray) -> np.ndarray:
    X = X0 @ se3_from_vec6(params[0:6])
    Y = Y0 @ se3_from_vec6(params[6:12])
    res = np.empty(6 * len(A_list), dtype=np.float64)
    for i, (A, B) in enumerate(zip(A_list, B_list)):
      B_pred = X @ A @ Y
      dt_mm = (B_pred[:3, 3] - B[:3, 3]) * 1000.0
      drot_deg = np.degrees(so3_log(B[:3, :3].T @ B_pred[:3, :3]))
      res[6 * i:6 * i + 3] = dt_mm
      res[6 * i + 3:6 * i + 6] = rot_weight_mm_per_deg * drot_deg
    return res

  opt_p, _ = robust_least_squares(residual_fn, np.zeros(12, dtype=np.float64), f_scale=2.0, max_nfev=250)
  return X0 @ se3_from_vec6(opt_p[0:6]), Y0 @ se3_from_vec6(opt_p[6:12]), n_pairs, cond


def solve_t_base_yam(
    A_list: list[np.ndarray],
    B_list: list[np.ndarray],
    rot_weight_mm_per_deg: float = 2.0,
    run_loocv: bool = True,
) -> TBaseYamSolution:
  """Solves `T_base_yam` (X) and `T_ee_tracker` (Y) from `B_i = X @ A_i @ Y`, plus LOOCV."""
  X_opt, Y_opt, n_pairs, cond = _solve_core(A_list, B_list, rot_weight_mm_per_deg)

  n = len(A_list)
  pos_errs = np.empty(n, dtype=np.float64)
  rot_errs = np.empty(n, dtype=np.float64)
  for i, (A, B) in enumerate(zip(A_list, B_list)):
    pos_errs[i], rot_errs[i] = pose_error_mm_deg(X_opt @ A @ Y_opt, B)

  loocv_pos = None
  loocv_rot = None
  if run_loocv and n >= 6:
    loocv_pos = np.empty(n, dtype=np.float64)
    loocv_rot = np.empty(n, dtype=np.float64)
    for hold in range(n):
      A_sub = [A_list[k] for k in range(n) if k != hold]
      B_sub = [B_list[k] for k in range(n) if k != hold]
      X_h, Y_h, _, _ = _solve_core(A_sub, B_sub, rot_weight_mm_per_deg)
      loocv_pos[hold], loocv_rot[hold] = pose_error_mm_deg(X_h @ A_list[hold] @ Y_h, B_list[hold])

  return TBaseYamSolution(
      T_base_yam=X_opt,
      T_ee_tracker=Y_opt,
      pos_err_mm=pos_errs,
      rot_err_deg=rot_errs,
      rms_pos_mm=float(np.sqrt(np.mean(pos_errs ** 2))),
      max_pos_mm=float(np.max(pos_errs)),
      rms_rot_deg=float(np.sqrt(np.mean(rot_errs ** 2))),
      max_rot_deg=float(np.max(rot_errs)),
      loocv_pos_mm=loocv_pos,
      loocv_rot_deg=loocv_rot,
      loocv_rms_pos_mm=float(np.sqrt(np.mean(loocv_pos ** 2))) if loocv_pos is not None else None,
      loocv_max_pos_mm=float(np.max(loocv_pos)) if loocv_pos is not None else None,
      loocv_rms_rot_deg=float(np.sqrt(np.mean(loocv_rot ** 2))) if loocv_rot is not None else None,
      loocv_max_rot_deg=float(np.max(loocv_rot)) if loocv_rot is not None else None,
      cond_number=cond,
      num_poses=n,
      num_pairs_used=n_pairs,
  )


# ---------------------------------------------------------------------------
# Live Vive Reader (Garage Studio UDP :19877 / vive_tracker_reader :19876 / file)
# ---------------------------------------------------------------------------


class ViveLiveSampler:
  """Samples live 100 Hz Vive telemetry from UDP (:19877 or :19876), falling back to /tmp file."""

  def __init__(self, host: str = "127.0.0.1", port: int = 19877) -> None:
    self.host = host
    self.port = int(port)
    self.sock: socket.socket | None = None
    try:
      s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
      s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
      if hasattr(socket, "SO_REUSEPORT"):
        try:
          s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError:
          pass
      s.bind((host, self.port))
      s.settimeout(0.15)
      self.sock = s
    except OSError:
      self.sock = None

  def close(self) -> None:
    if self.sock is not None:
      try:
        self.sock.close()
      except OSError:
        pass
      self.sock = None

  def _read_one_pkt(self) -> dict[str, Any] | None:
    if self.sock is not None:
      try:
        raw, _ = self.sock.recvfrom(65535)
        return json.loads(raw.decode("utf-8"))
      except (socket.timeout, OSError, json.JSONDecodeError):
        pass
    # Fallback to 10 Hz atomic mirror file written by Garage Studio
    if VIVE_LIVE_FILE.exists():
      try:
        pkt = json.loads(VIVE_LIVE_FILE.read_text(encoding="utf-8"))
        age = time.time() - float(pkt.get("wall_time", 0.0))
        if age < 2.0:
          time.sleep(0.05)
          return pkt
      except Exception:
        pass
    return None

  def wait_until_settled(
      self,
      bridge: Any,
      hold_q: list[float],
      wrist_serial: str,
      max_wait_s: float = 4.5,
      std_thresh_mm: float = 0.12,
      q_thresh_rad: float = 0.0025,
  ) -> tuple[bool, float, float]:
    """Waits until both YAM joints and Vive wrist tracker are vibration-free."""
    hand_open = [0.18] + [0.0] * 15
    t_start = time.monotonic()
    t_end = t_start + max_wait_s
    win_pts: list[tuple[float, np.ndarray]] = []
    win_qs: list[tuple[float, np.ndarray]] = []
    last_hb = 0.0
    last_std = 999.0
    last_q_span = 999.0

    # Drain stale UDP packets
    if self.sock is not None:
      self.sock.setblocking(False)
      while True:
        try:
          self.sock.recvfrom(65535)
        except OSError:
          break
      self.sock.settimeout(0.03)

    while time.monotonic() < t_end:
      now_m = time.monotonic()
      if (now_m - last_hb) >= 0.04:
        bridge.send_cmd(hold_q, hand_open)
        tel = bridge.get_telemetry()
        if tel.yam_q is not None:
          win_qs.append((now_m, np.array(tel.yam_q[:6], dtype=np.float64)))
        last_hb = now_m

      pkt = self._read_one_pkt()
      if pkt is not None:
        for tr in pkt.get("trackers_garage", []):
          if tr.get("tracking_valid") and str(tr.get("serial") or tr.get("name")) == wrist_serial:
            win_pts.append((now_m, np.array(tr["pos"], dtype=np.float64)))

      # Keep trailing 0.35 s rolling window
      cutoff = now_m - 0.35
      win_pts = [(ts, p) for ts, p in win_pts if ts >= cutoff]
      win_qs = [(ts, q) for ts, q in win_qs if ts >= cutoff]

      if (now_m - t_start) >= 0.50 and len(win_pts) >= 12 and len(win_qs) >= 5:
        pts_arr = np.array([p for _, p in win_pts])
        qs_arr = np.array([q for _, q in win_qs])
        last_std = float(np.linalg.norm(np.std(pts_arr, axis=0)) * 1000.0)
        last_q_span = float(np.max(np.max(qs_arr, axis=0) - np.min(qs_arr, axis=0)))
        if last_std <= std_thresh_mm and last_q_span <= q_thresh_rad:
          return True, last_std, math.degrees(last_q_span)

    return False, last_std, math.degrees(last_q_span)

  def sample_average(
      self,
      duration_s: float = 0.8,
      tracker_serial: str | None = None,
      heartbeat_fn: Any = None,
      q_reader_fn: Any = None,
  ) -> dict[str, Any]:
    """Averages tracker, base, and optional synchronized YAM joint poses over `duration_s`."""
    if self.sock is not None:
      self.sock.setblocking(False)
      while True:
        try:
          self.sock.recvfrom(65535)
        except OSError:
          break
      self.sock.settimeout(0.04)

    t_end = time.monotonic() + duration_s
    last_hb = 0.0
    base_samples: list[np.ndarray] = []
    baseline_errs: list[float] = []
    tracker_samples: dict[str, list[np.ndarray]] = {}
    q_samples: list[np.ndarray] = []
    last_bp: dict[str, Any] = {}
    pkt_count = 0

    while time.monotonic() < t_end:
      now_m = time.monotonic()
      if (now_m - last_hb) >= 0.035:
        if heartbeat_fn is not None:
          heartbeat_fn()
        if q_reader_fn is not None:
          q_now = q_reader_fn()
          if q_now is not None:
            q_samples.append(np.array(q_now[:6], dtype=np.float64))
        last_hb = now_m
      pkt = self._read_one_pkt()
      if pkt is None:
        continue
      pkt_count += 1
      # Accept both Garage Studio (`base_est`) and vive_tracker_reader (`base_pose`)
      bp = pkt.get("base_est") or pkt.get("base_pose") or {}
      if isinstance(bp, dict) and bp.get("valid"):
        last_bp = bp
        yaw = float(bp["yaw_rad"])
        T_wb = make_se3(so3_exp(np.array([0.0, 0.0, yaw])), [bp["x"], bp["y"], bp["z"]])
        base_samples.append(T_wb)
        if "baseline_err_mm" in bp:
          baseline_errs.append(float(bp["baseline_err_mm"]))

      for tr in pkt.get("trackers_garage", []):
        if not tr.get("tracking_valid"):
          continue
        sid = str(tr.get("serial") or tr.get("name"))
        if tracker_serial and sid != tracker_serial:
          continue
        tracker_samples.setdefault(sid, []).append(se3_from_pos_quat(tr["pos"], tr["quat"]))

    averaged_trackers: dict[str, np.ndarray] = {}
    tracker_std_mm: dict[str, float] = {}
    for sid, samples in tracker_samples.items():
      if len(samples) >= 2:
        averaged_trackers[sid] = average_se3(samples)
        pts = np.array([T[:3, 3] for T in samples])
        tracker_std_mm[sid] = float(np.linalg.norm(np.std(pts, axis=0)) * 1000.0)

    q_mean = np.mean(q_samples, axis=0) if q_samples else None
    q_std_deg = float(np.degrees(np.max(np.std(q_samples, axis=0)))) if len(q_samples) >= 2 else 0.0

    return {
        "pkt_count": pkt_count,
        "base_pose": average_se3(base_samples) if len(base_samples) >= 2 else None,
        "base_mode": str(last_bp.get("mode", "NONE")),
        "baseline_err_mm": float(np.mean(baseline_errs)) if baseline_errs else 999.0,
        "baseline_measured_m": float(last_bp.get("baseline_measured_m", 0.0)),
        "baseline_expected_m": float(last_bp.get("baseline_expected_m", 0.0)),
        "trackers": averaged_trackers,
        "tracker_std_mm": tracker_std_mm,
        "sample_counts": {sid: len(s) for sid, s in tracker_samples.items()},
        "yam_q_mean": q_mean.tolist() if q_mean is not None else None,
        "yam_q_std_deg": round(q_std_deg, 4),
        "yam_q_samples": len(q_samples),
    }


# ---------------------------------------------------------------------------
# Step 1: Record Stationary Base Pose `T_world_base` + Floor Height Check
# ---------------------------------------------------------------------------


def _run_record_base(args: argparse.Namespace) -> None:
  vive = ViveLiveSampler(port=args.vive_port)
  try:
    print(f"Sampling stationary dual-tracker base pose for {args.duration:.1f} s (port :{args.vive_port})...")
    snap = vive.sample_average(duration_s=args.duration)
  finally:
    vive.close()

  if snap["base_pose"] is None or snap["base_mode"] != "DUAL_TRACKER":
    raise RuntimeError(
        f"Need DUAL_TRACKER lock to record T_world_base (got mode={snap['base_mode']}, "
        f"pkts={snap['pkt_count']}, trackers={list(snap['trackers'].keys())})."
    )
  if snap["baseline_err_mm"] > 2.0:
    raise RuntimeError(f"Baseline error too large ({snap['baseline_err_mm']:.2f} mm > 2.0 mm)!")

  T_wb = snap["base_pose"]
  bp, bq = se3_to_pos_quat(T_wb)
  brpy = rot_to_euler_zyx_deg(T_wb[:3, :3])

  vive_cfg = json.loads(VIVE_CALIB_PATH.read_text(encoding="utf-8")) if VIVE_CALIB_PATH.exists() else {}
  roles = vive_cfg.get("tracker_roles", {"LHR-37E5D7F6": "base_a", "LHR-9DEC1F7D": "base_b"})
  mount_a = vive_cfg.get("base_mount_a", [0.25, 0.232, 0.414])
  mount_b = vive_cfg.get("base_mount_b", [-0.25, -0.232, 0.414])

  ref_trackers: dict[str, Any] = {}
  z_a, z_b = None, None
  for sid, T_wt in snap["trackers"].items():
    tp, tq = se3_to_pos_quat(T_wt)
    role = roles.get(sid, "unknown")
    if role == "base_a":
      z_a = float(tp[2])
    elif role == "base_b":
      z_b = float(tp[2])
    ref_trackers[sid] = {
        "role": role,
        "pos": tp.tolist(),
        "quat_wxyz": tq.tolist(),
        "T_world_tracker": T_wt.tolist(),
        "std_mm": round(snap["tracker_std_mm"].get(sid, 0.0), 4),
        "samples": snap["sample_counts"].get(sid, 0),
    }

  print("\n=== Recorded Stationary Base Reference (T_world_base) ===")
  print(f"  Vive packets       : {snap['pkt_count']} ({snap['base_mode']})")
  print(f"  Baseline           : {snap['baseline_measured_m']*100:.2f} cm vs {snap['baseline_expected_m']*100:.2f} cm (err = {snap['baseline_err_mm']:.3f} mm)")
  print(f"  Base pose (garage) : x={bp[0]:+.4f} m, y={bp[1]:+.4f} m, z_floor_offset={bp[2]*1000.0:+.2f} mm, yaw={brpy[2]:+.3f} deg")
  for sid, info in ref_trackers.items():
    print(f"  Tracker {sid} ({info['role']:6s}): pos={np.round(info['pos'], 4).tolist()} m (std={info['std_mm']:.4f} mm, n={info['samples']})")
  if z_a is not None and z_b is not None:
    dz_mm = (z_a - z_b) * 1000.0
    slope_deg = math.degrees(math.atan2(z_a - z_b, snap["baseline_measured_m"]))
    print(f"  Diagonal Z delta   : z_a - z_b = {dz_mm:+.2f} mm ({slope_deg:+.2f} deg along diag; floor_z_a={z_a - mount_a[2]:+.4f} m, floor_z_b={z_b - mount_b[2]:+.4f} m)")

  out_path = Path(args.out)
  out_path.parent.mkdir(parents=True, exist_ok=True)
  session = {
      "created_unix": time.time(),
      "base_reference": {
          "T_world_base": T_wb.tolist(),
          "pos": bp.tolist(),
          "quat_wxyz": bq.tolist(),
          "yaw_deg": brpy[2],
          "baseline_err_mm": snap["baseline_err_mm"],
          "z_floor_offset_m": float(bp[2]),
          "mount_a": mount_a,
          "mount_b": mount_b,
          "trackers": ref_trackers,
      },
      "T_world_base": T_wb.tolist(),
      "wrist_tracker_serial": args.wrist_tracker,
      "poses": [],
  }
  out_path.write_text(json.dumps(session, indent=2) + "\n", encoding="utf-8")
  print(f"\n[OK] Saved stationary base reference to {out_path}")


# ---------------------------------------------------------------------------
# Step 2: Capture YAM Wrist-Tracker Poses (Safe Auto-Sweep or Passive Manual)
# ---------------------------------------------------------------------------


def _verify_witness_and_sample(
    vive: ViveLiveSampler,
    bridge: Any,
    T_world_base: np.ndarray,
    wrist_serial: str,
    witness_serial: str | None,
    witness_ref_T: np.ndarray | None,
    duration_s: float = 1.0,
    hold_q: list[float] | None = None,
) -> dict[str, Any] | None:
  hand_open = [0.18] + [0.0] * 15
  if hold_q is not None:
    settled, s_mm, s_deg = vive.wait_until_settled(bridge, hold_q, wrist_serial, max_wait_s=4.5)
    if not settled:
      print(f"       [INFO] Settle wait hit cap (std={s_mm:.3f}mm, q_span={s_deg:.3f}deg) — sampling anyway.")
  hb = (lambda: bridge.send_cmd(hold_q, hand_open)) if hold_q is not None else None
  q_read = lambda: bridge.get_telemetry().yam_q
  snap = vive.sample_average(duration_s=duration_s, heartbeat_fn=hb, q_reader_fn=q_read)
  yam_q = snap["yam_q_mean"] or (bridge.get_telemetry().yam_q)
  if yam_q is None:
    print("    [SKIP] Missing /yam/joint_states telemetry.")
    return None
  if wrist_serial not in snap["trackers"]:
    print(f"    [SKIP] Wrist tracker {wrist_serial} not visible (seen: {list(snap['trackers'].keys())}).")
    return None

  witness_drift_mm = None
  T_world_witness = None
  T_base_comp = T_world_base
  if witness_serial and witness_ref_T is not None and witness_serial in snap["trackers"]:
    T_world_witness = snap["trackers"][witness_serial]
    witness_drift_mm = float(np.linalg.norm(T_world_witness[:3, 3] - witness_ref_T[:3, 3]) * 1000.0)
    # Rigid tire-rock compensation: ΔT_rock = T_w_witness(i) @ inv(T_w_witness_ref)
    dT_rock = T_world_witness @ se3_inv(witness_ref_T)
    T_base_comp = dT_rock @ T_world_base
    if witness_drift_mm > 3.0:
      print(f"    [WARN] Stationary base witness {witness_serial} shifted by {witness_drift_mm:.2f} mm!")

  T_wt = snap["trackers"][wrist_serial]
  T_bt = se3_inv(T_world_base) @ T_wt
  T_bt_comp = se3_inv(T_base_comp) @ T_wt
  tp, _ = se3_to_pos_quat(T_bt_comp)
  return {
      "timestamp": time.time(),
      "tracker_serial": wrist_serial,
      "vive_samples": snap["sample_counts"].get(wrist_serial, 0),
      "vive_std_mm": round(snap["tracker_std_mm"].get(wrist_serial, 0.0), 4),
      "yam_q_samples": snap["yam_q_samples"],
      "yam_q_std_deg": snap["yam_q_std_deg"],
      "witness_serial": witness_serial,
      "witness_drift_mm": round(witness_drift_mm, 4) if witness_drift_mm is not None else None,
      "T_world_witness": T_world_witness.tolist() if T_world_witness is not None else None,
      "yam_q": [float(x) for x in yam_q[:6]],
      "T_world_tracker": T_wt.tolist(),
      "T_base_tracker": T_bt.tolist(),
      "T_base_tracker_rock_comp": T_bt_comp.tolist(),
      "p_base_tracker": [round(float(x), 5) for x in tp],
  }


def _run_capture_poses(args: argparse.Namespace, auto_sweep: bool) -> None:
  from simulation.dragonbot_digital_twin.twin_client import TwinBridgeClient

  session_path = Path(args.input)
  if not session_path.exists():
    raise FileNotFoundError(f"Base reference session not found: {session_path}. Run `--mode record-base` first.")
  session = json.loads(session_path.read_text(encoding="utf-8"))
  T_world_base = np.asarray(session["T_world_base"], dtype=np.float64).reshape(4, 4)

  wrist_serial = args.wrist_tracker or "LHR-37E5D7F6"
  ref_trackers = session.get("base_reference", {}).get("trackers", {})
  witness_serial = None
  witness_ref_T = None
  for sid, info in ref_trackers.items():
    if sid != wrist_serial:
      witness_serial = sid
      witness_ref_T = np.asarray(info["T_world_tracker"], dtype=np.float64).reshape(4, 4)
      break

  print(f"=== YAM Wrist-Tracker Capture ({'AUTO-SWEEP' if auto_sweep else 'PASSIVE MANUAL'}) ===")
  print(f"  Session file    : {session_path}")
  print(f"  Wrist tracker   : {wrist_serial}")
  print(f"  Base witness    : {witness_serial} (verifies stationary base < 1 mm)")

  vive = ViveLiveSampler(port=args.vive_port)
  bridge = TwinBridgeClient(port=args.bridge_port)
  bridge.request_connect()

  t0 = time.monotonic()
  while time.monotonic() - t0 < 5.0:
    tel = bridge.get_telemetry()
    if tel.connected and tel.yam_q is not None:
      break
    time.sleep(0.1)
  tel = bridge.get_telemetry()
  if not tel.connected or tel.yam_q is None:
    vive.close()
    raise RuntimeError(
        f"Robot-PC bridge not connected on 127.0.0.1:{args.bridge_port}. "
        "Ensure Robot-PC `launch_all.sh` (without --with-base) + SSH -L 18765 tunnel are active."
    )
  print(f"  [OK] Bridge connected! Current YAM q = {[round(x, 3) for x in tel.yam_q]} | armed={tel.armed} estop={tel.estop}")

  # Quick Vive sanity check before moving anything
  pre_snap = vive.sample_average(duration_s=0.5)
  if wrist_serial not in pre_snap["trackers"]:
    vive.close()
    raise RuntimeError(
        f"Wrist tracker {wrist_serial} not visible in Vive stream (seen: {list(pre_snap['trackers'].keys())})."
    )
  if witness_serial and witness_serial in pre_snap["trackers"] and witness_ref_T is not None:
    w_drift = float(np.linalg.norm(pre_snap["trackers"][witness_serial][:3, 3] - witness_ref_T[:3, 3]) * 1000.0)
    print(f"  [OK] Witness tracker {witness_serial} drift vs base reference = {w_drift:.3f} mm")
    if w_drift > 5.0:
      vive.close()
      raise RuntimeError(
          f"Base moved by {w_drift:.2f} mm since record-base! Re-run `--mode record-base` before moving tracker."
      )

  guard = None
  if auto_sweep:
    from simulation.dragonbot_digital_twin.collision_guard import DragonbotCollisionGuard

    guard = DragonbotCollisionGuard(xml_path=DRAGONBOT_XML, self_margin_m=0.015, floor_clearance_m=0.04)
    # Pre-validate ALL waypoints & transitions before arming!
    q_cur = np.array(tel.yam_q[:6], dtype=np.float64)
    valid_waypoints: list[list[float]] = []
    for wp in SAFE_SWEEP_WAYPOINTS:
      chk = guard.check_path(q_cur, np.array(wp, dtype=np.float64))
      if chk.safe:
        valid_waypoints.append(wp)
        q_cur = np.array(wp, dtype=np.float64)
      else:
        print(f"  [SKIP WP] CollisionGuard rejected {[round(x, 2) for x in wp]}: {chk.violation}")
    chk_home = guard.check_path(q_cur, np.zeros(6))
    if not chk_home.safe:
      raise RuntimeError(f"Return-to-home path failed CollisionGuard: {chk_home.violation}")
    print(f"  [OK] DragonbotCollisionGuard pre-validated {len(valid_waypoints)} waypoints + safe park path.")

  def _smooth_move(q_target: list[float], max_vel: float = 0.22) -> None:
    assert guard is not None
    tel_now = bridge.get_telemetry()
    if tel_now.yam_q is None:
      raise RuntimeError("Lost YAM telemetry during move")
    if tel_now.estop:
      raise RuntimeError("Hardware E-STOP active!")
    q_start = np.array(tel_now.yam_q[:6], dtype=np.float64)
    q_end = np.array(q_target, dtype=np.float64)
    chk = guard.check_path(q_start, q_end)
    if not chk.safe:
      raise RuntimeError(f"CollisionGuard blocked path: {chk.violation}")

    dist = float(np.max(np.abs(q_end - q_start)))
    if dist < 0.005:
      return
    dur = max(1.0, (dist / max_vel) * 1.65)
    steps = max(15, int(dur * 30.0))
    hand_open = [0.18] + [0.0] * 15
    for k in range(1, steps + 1):
      if stop_requested:
        return
      s = 0.5 * (1.0 - math.cos(math.pi * k / steps))
      q_cmd = (1.0 - s) * q_start + s * q_end
      bridge.send_cmd(q_cmd.tolist(), hand_open)
      time.sleep(dur / steps)
    # Hold target briefly for settle
    t_settle = time.monotonic() + 0.65
    while time.monotonic() < t_settle and not stop_requested:
      bridge.send_cmd(q_end.tolist(), hand_open)
      time.sleep(0.05)

  stop_requested = False

  def _on_sigint(_sig: int, _frame: Any) -> None:
    nonlocal stop_requested
    stop_requested = True

  prev_sigint = signal.signal(signal.SIGINT, _on_sigint)
  prev_sigterm = signal.signal(signal.SIGTERM, _on_sigint)
  poses: list[dict[str, Any]] = []
  armed_by_us = False

  try:
    if auto_sweep:
      # Arm robot bridge in sync with current YAM joints
      tel_now = bridge.get_telemetry()
      q_init = list(tel_now.yam_q[:6])
      if not tel_now.armed:
        print("  Arming YAM bridge at current pose (base stays OFF)...")
        bridge.send_mode("arm", sim_arm_q=q_init)
        t_arm = time.monotonic() + 2.0
        while time.monotonic() < t_arm:
          bridge.send_cmd(q_init, [0.18] + [0.0] * 15)
          time.sleep(0.05)
          if bridge.get_telemetry().armed:
            break
        tel_chk = bridge.get_telemetry()
        if not tel_chk.armed:
          raise RuntimeError(f"Bridge refused to arm! fault='{tel_chk.fault}' estop={tel_chk.estop}")
        armed_by_us = True
      # Capture home/initial pose first if visible
      p0 = _verify_witness_and_sample(
          vive, bridge, T_world_base, wrist_serial, witness_serial, witness_ref_T, hold_q=q_init
      )
      if p0 is not None:
        p0["index"] = 0
        poses.append(p0)
        print(
            f"  [00/{len(valid_waypoints):02d}] Home capture: p_base={p0['p_base_tracker']} "
            f"std={p0['vive_std_mm']:.3f}mm q_std={p0['yam_q_std_deg']:.3f}deg witness={p0['witness_drift_mm']}mm"
        )
      for idx, wp in enumerate(valid_waypoints, start=1):
        if stop_requested:
          print("  [STOP] Interrupt received — parking safely to [0..0].")
          break
        tel_loop = bridge.get_telemetry()
        if not tel_loop.armed or tel_loop.estop:
          print(f"  [STOP] Bridge disarmed/estopped mid-sweep (fault='{tel_loop.fault}') — aborting.")
          break
        print(f"  [{idx:02d}/{len(valid_waypoints):02d}] Moving smoothly to {[round(x, 2) for x in wp]}...")
        _smooth_move(wp, max_vel=min(args.max_vel, 0.25))
        if stop_requested:
          break
        rec = _verify_witness_and_sample(
            vive, bridge, T_world_base, wrist_serial, witness_serial, witness_ref_T, hold_q=wp
        )
        if rec is not None:
          rec["index"] = idx
          poses.append(rec)
          print(
              f"       [OK] Captured #{len(poses):02d}: p_base={rec['p_base_tracker']} "
              f"std={rec['vive_std_mm']:.3f}mm q_std={rec['yam_q_std_deg']:.3f}deg witness={rec['witness_drift_mm']}mm n={rec['vive_samples']}"
          )
    else:
      print(
          "\nPassive Manual Capture (zero motor commands sent):\n"
          "  Move YAM via SpaceMouse/Studio to 15+ diverse poses; press [Enter] at each pose, 'done' to finish."
      )
      while not stop_requested:
        cmd = input(f"  Pose #{len(poses) + 1} ([Enter]=sample, 'done'=finish): ").strip().lower()
        if cmd in ("done", "q", "quit"):
          break
        rec = _verify_witness_and_sample(vive, bridge, T_world_base, wrist_serial, witness_serial, witness_ref_T)
        if rec is not None:
          rec["index"] = len(poses) + 1
          poses.append(rec)
          print(
              f"    [OK] Pose #{len(poses):02d}: p_base={rec['p_base_tracker']} "
              f"std={rec['vive_std_mm']:.3f}mm witness={rec['witness_drift_mm']}mm"
          )
  finally:
    signal.signal(signal.SIGINT, prev_sigint)
    signal.signal(signal.SIGTERM, prev_sigterm)
    if auto_sweep and guard is not None:
      print("\n[SAFE PARK] Smoothly returning YAM arm to [0, 0, 0, 0, 0, 0] at <= 0.22 rad/s...")
      stop_requested = False
      try:
        tel_fin = bridge.get_telemetry()
        if tel_fin.armed and not tel_fin.estop:
          _smooth_move([0.0] * 6, max_vel=0.22)
        else:
          bridge.send_mode("park")
          time.sleep(3.0)
        tel_park = bridge.get_telemetry()
        if tel_park.yam_q is not None:
          print(f"  [OK] Parked at q = {[round(x, 3) for x in tel_park.yam_q[:6]]}")
        if armed_by_us:
          bridge.send_mode("disarm")
      except Exception as exc:
        print(f"  [WARN] Safe park exception: {exc} — verify YAM park immediately!")
    vive.close()

  session["wrist_tracker_serial"] = wrist_serial
  session["witness_tracker_serial"] = witness_serial
  session["poses"] = poses
  session_path.write_text(json.dumps(session, indent=2) + "\n", encoding="utf-8")
  print(f"\n[OK] Saved {len(poses)} captured poses into {session_path}")

  if len(poses) >= 6:
    _run_solve_from_session(session, apply_xml=args.apply_xml, out_json=args.save_config)


# ---------------------------------------------------------------------------
# Step 3: Solve, LOOCV, Apply XML, and Verify DragonbotCollisionGuard
# ---------------------------------------------------------------------------


def _run_solve_from_session(
    session: dict[str, Any],
    apply_xml: bool = False,
    out_json: Path = T_BASE_YAM_PATH,
    verify_guard: bool = True,
) -> TBaseYamSolution:
  kin = YamKinematics(DRAGONBOT_XML)
  A_list: list[np.ndarray] = []
  B_list: list[np.ndarray] = []
  for p in session["poses"]:
    A_list.append(kin.fk_yam_ee(p["yam_q"]))
    B_list.append(np.asarray(p["T_base_tracker"], dtype=np.float64).reshape(4, 4))

  sol = solve_t_base_yam(A_list, B_list, run_loocv=True)
  pos, quat = se3_to_pos_quat(sol.T_base_yam)
  rpy = rot_to_euler_zyx_deg(sol.T_base_yam[:3, :3])
  ep, eq = se3_to_pos_quat(sol.T_ee_tracker)
  erpy = rot_to_euler_zyx_deg(sol.T_ee_tracker[:3, :3])

  print("\n=== Solved 6-DOF T_base_yam (base_link -> yam_mount) ===")
  print(f"  Poses used         : {sol.num_poses} ({sol.num_pairs_used} rotated pairs, cond={sol.cond_number:.1f})")
  print(f"  Translation (m)    : x={pos[0]:+.5f}, y={pos[1]:+.5f}, z={pos[2]:+.5f}")
  print(f"  Quaternion (wxyz)  : [{quat[0]:.6f}, {quat[1]:.6f}, {quat[2]:.6f}, {quat[3]:.6f}]")
  print(f"  Euler ZYX (deg)    : roll={rpy[0]:+.3f}, pitch={rpy[1]:+.3f}, yaw={rpy[2]:+.3f}")
  print(f"  In-sample residual : pos RMS={sol.rms_pos_mm:.2f} mm (max={sol.max_pos_mm:.2f} mm) | rot RMS={sol.rms_rot_deg:.3f} deg (max={sol.max_rot_deg:.3f} deg)")
  if sol.loocv_rms_pos_mm is not None and sol.loocv_rms_rot_deg is not None:
    print(
        f"  LOOCV residual     : pos RMS={sol.loocv_rms_pos_mm:.2f} mm (max={sol.loocv_max_pos_mm:.2f} mm) | "
        f"rot RMS={sol.loocv_rms_rot_deg:.3f} deg (max={sol.loocv_max_rot_deg:.3f} deg)"
    )
  print(f"  Solved T_ee_tracker: pos={np.round(ep, 4).tolist()} m, euler={np.round(erpy, 2).tolist()} deg")

  print("\n  Per-pose residuals:")
  for i in range(sol.num_poses):
    loo_str = ""
    if sol.loocv_pos_mm is not None and sol.loocv_rot_deg is not None:
      loo_str = f" | LOOCV: {sol.loocv_pos_mm[i]:5.2f} mm, {sol.loocv_rot_deg[i]:5.3f} deg"
    w_drift = session["poses"][i].get("witness_drift_mm")
    w_str = f" | witness: {w_drift:.2f} mm" if w_drift is not None else ""
    print(f"    Pose {i:02d}: fit {sol.pos_err_mm[i]:5.2f} mm, {sol.rot_err_deg[i]:5.3f} deg{loo_str}{w_str}")

  d_mm, d_deg = pose_error_mm_deg(sol.T_base_yam, kin.T_base_yam_xml)
  print(f"\n  Delta vs dragonbot.xml prior: {d_mm:.1f} mm, {d_deg:.2f} deg")
  if sol.rms_pos_mm > 3.0 or sol.rms_rot_deg > 0.5:
    print("  [WARN] Residual exceeds 3 mm / 0.5 deg! Inspect per-pose outliers above.")

  out_json.parent.mkdir(parents=True, exist_ok=True)
  payload = {
      "frame_parent": "base_link",
      "frame_child": "yam_mount",
      "pos": [round(float(x), 6) for x in pos],
      "quat_wxyz": [round(float(x), 6) for x in quat],
      "euler_zyx_deg": [round(float(x), 4) for x in rpy],
      "T_base_yam": sol.T_base_yam.tolist(),
      "T_ee_tracker": sol.T_ee_tracker.tolist(),
      "base_reference": session.get("base_reference", {}),
      "metrics": {
          "num_poses": sol.num_poses,
          "rms_pos_mm": round(sol.rms_pos_mm, 3),
          "max_pos_mm": round(sol.max_pos_mm, 3),
          "rms_rot_deg": round(sol.rms_rot_deg, 4),
          "max_rot_deg": round(sol.max_rot_deg, 4),
          "loocv_rms_pos_mm": round(sol.loocv_rms_pos_mm, 3) if sol.loocv_rms_pos_mm is not None else None,
          "loocv_max_pos_mm": round(sol.loocv_max_pos_mm, 3) if sol.loocv_max_pos_mm is not None else None,
          "loocv_rms_rot_deg": round(sol.loocv_rms_rot_deg, 4) if sol.loocv_rms_rot_deg is not None else None,
          "loocv_max_rot_deg": round(sol.loocv_max_rot_deg, 4) if sol.loocv_max_rot_deg is not None else None,
          "cond_number": round(sol.cond_number, 2),
      },
  }
  out_json.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
  print(f"  [OK] Saved {out_json}")

  if apply_xml:
    old_tag, new_tag = update_yam_mount_in_xml(sol.T_base_yam, DRAGONBOT_XML)
    print(f"  [OK] Updated {DRAGONBOT_XML}:")
    print(f"       OLD: {old_tag}")
    print(f"       NEW: {new_tag}")
    if verify_guard:
      _verify_collision_guard_poses(DRAGONBOT_XML)

  return sol


def _verify_collision_guard_poses(xml_path: Path) -> None:
  try:
    from simulation.dragonbot_digital_twin.collision_guard import DragonbotCollisionGuard
  except ImportError:
    print("  [INFO] Skipping DragonbotCollisionGuard check (mujoco not installed in this python).")
    return

  print("\n=== DragonbotCollisionGuard Verification on Updated dragonbot.xml ===")
  test_poses = {
      "home_park [0..0]": ([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0.025),
      "ready_travel": ([0.0, 0.70, 1.45, -0.65, 0.0, 0.0], 0.025),
      "forward_reach": ([0.0, 1.40, 1.55, -0.40, 0.0, 0.0], 0.025),
      "floor_pickup_hover": ([0.0, 2.00, 1.20, 0.30, 0.0, 0.0], 0.005),
  }
  for name, (q, floor_m) in test_poses.items():
    g = DragonbotCollisionGuard(xml_path=xml_path, self_margin_m=0.015, floor_clearance_m=floor_m)
    res = g.check_pose(np.array(q, dtype=np.float64))
    status = "PASS" if res.safe else "FAIL"
    print(f"  [{status}] {name:20s}: min_clearance={res.min_clearance_m*1000.0:6.1f} mm | {res.violation or 'OK'}")


def _run_mock_selftest() -> None:
  """Synthetic end-to-end verification (exact FK + realistic Vive noise + LOOCV)."""
  print("=== Running Offline Synthetic Self-Test for calibrate_t_base_yam.py ===")
  kin = YamKinematics(DRAGONBOT_XML)

  try:
    import mujoco  # type: ignore

    model = mujoco.MjModel.from_xml_path(str(DRAGONBOT_XML))
    data = mujoco.MjData(model)
    yam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "yam_mount")
    l6_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link_6")
    max_fk_mm, max_fk_deg = 0.0, 0.0
    for wp in SAFE_SWEEP_WAYPOINTS[:6]:
      data.qpos[:] = 0.0
      data.qpos[3:9] = wp
      mujoco.mj_kinematics(model, data)
      T_w_yam = make_se3(data.xmat[yam_id].reshape(3, 3), data.xpos[yam_id])
      T_w_l6 = make_se3(data.xmat[l6_id].reshape(3, 3), data.xpos[l6_id])
      e_mm, e_deg = pose_error_mm_deg(se3_inv(T_w_yam) @ T_w_l6, kin.fk_yam_ee(wp))
      max_fk_mm = max(max_fk_mm, e_mm)
      max_fk_deg = max(max_fk_deg, e_deg)
    print(f"  [PASS] XML FK vs MuJoCo MjData parity: max err = {max_fk_mm:.3e} mm, {max_fk_deg:.3e} deg")
    assert max_fk_mm < 1e-6 and max_fk_deg < 1e-6
  except ImportError:
    print("  [INFO] mujoco not installed in this python; skipping MuJoCo FK parity check.")

  rng = np.random.default_rng(42)
  T_base_yam_gt = make_se3(so3_exp(np.radians([1.4, -2.1, 3.3])), [0.0735, -0.0082, 0.3184])
  T_ee_tracker_gt = make_se3(so3_exp(np.radians([142.0, -37.0, 68.0])), [0.032, -0.048, 0.055])

  A_list, B_list = [], []
  for wp in SAFE_SWEEP_WAYPOINTS:
    A = kin.fk_yam_ee(wp)
    B_clean = T_base_yam_gt @ A @ T_ee_tracker_gt
    B_meas = make_se3(
        B_clean[:3, :3] @ so3_exp(np.radians(rng.normal(0.0, 0.05, size=3))),
        B_clean[:3, 3] + rng.normal(0.0, 0.00015, size=3),
    )
    A_list.append(A)
    B_list.append(B_meas)

  sol = solve_t_base_yam(A_list, B_list, run_loocv=True)
  err_by_mm, err_by_deg = pose_error_mm_deg(sol.T_base_yam, T_base_yam_gt)
  err_et_mm, err_et_deg = pose_error_mm_deg(sol.T_ee_tracker, T_ee_tracker_gt)
  print(f"  [PASS] Recovered T_base_yam   error vs GT: {err_by_mm:.3f} mm, {err_by_deg:.4f} deg")
  print(f"  [PASS] Recovered T_ee_tracker error vs GT: {err_et_mm:.3f} mm, {err_et_deg:.4f} deg")
  print(f"  [PASS] In-sample RMS = {sol.rms_pos_mm:.3f} mm / {sol.rms_rot_deg:.4f} deg (cond={sol.cond_number:.1f})")
  print(f"  [PASS] LOOCV     RMS = {sol.loocv_rms_pos_mm:.3f} mm / {sol.loocv_rms_rot_deg:.4f} deg")
  assert err_by_mm < 0.5 and err_by_deg < 0.1
  assert sol.loocv_rms_pos_mm is not None and sol.loocv_rms_pos_mm < 0.5
  print("ALL T_BASE_YAM SYNTHETIC CHECKS PASSED!")


def main() -> None:
  parser = argparse.ArgumentParser(description="Calibrate 6-DOF T_base_yam using HTC Vive + YAM FK.")
  parser.add_argument("--mock", action="store_true", help="Run offline synthetic verification test")
  parser.add_argument(
      "--mode",
      choices=("record-base", "capture-sweep", "capture-manual", "solve"),
      default="solve",
  )
  parser.add_argument("--input", type=Path, default=REPO_ROOT / "logs" / "t_base_yam_session.json")
  parser.add_argument("--out", type=Path, default=REPO_ROOT / "logs" / "t_base_yam_session.json")
  parser.add_argument("--save-config", type=Path, default=T_BASE_YAM_PATH)
  parser.add_argument("--apply-xml", action="store_true", help="Update yam_mount in dragonbot.xml")
  parser.add_argument("--vive-port", type=int, default=19877, help="Vive UDP port (19877 Garage Studio mirror)")
  parser.add_argument("--bridge-port", type=int, default=18765)
  parser.add_argument("--wrist-tracker", type=str, default="LHR-37E5D7F6", help="Serial of wrist Vive Tracker")
  parser.add_argument("--duration", type=float, default=2.0, help="Averaging window (s) for record-base")
  parser.add_argument("--max-vel", type=float, default=0.22, help="Max YAM joint velocity (rad/s, capped 0.25)")
  args = parser.parse_args()

  if args.mock:
    _run_mock_selftest()
    return
  if args.mode == "record-base":
    _run_record_base(args)
  elif args.mode == "capture-sweep":
    _run_capture_poses(args, auto_sweep=True)
  elif args.mode == "capture-manual":
    _run_capture_poses(args, auto_sweep=False)
  else:
    if not args.input.exists():
      raise FileNotFoundError(f"Session file not found: {args.input}")
    session = json.loads(args.input.read_text(encoding="utf-8"))
    _run_solve_from_session(session, apply_xml=args.apply_xml, out_json=args.save_config)


if __name__ == "__main__":
  main()

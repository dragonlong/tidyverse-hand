#!/usr/bin/env python3
"""Calibrate 6-DOF `T_base_yam` (TidyBot2 base_link -> YAM yam_mount) using HTC Vive + YAM FK.

Why this works with zero manual ruler/origin guesswork:
  1. Keep the mobile base stationary and record `T_world_base` from the 2 base-mounted
     Vive Trackers (using `config/vive_calibration.json`).
  2. Temporarily attach Vive Tracker #2 rigidly to the YAM wrist (`link_6` / Aero Hand
     adapter) at ANY rigid orientation/offset — you do NOT need to measure `T_ee_tracker`.
  3. Capture 12-18 diverse YAM arm poses `(q_yam, T_world_tracker2)`.
  4. This script solves `T_base_tracker(i) = T_base_yam @ FK_yam(q_i) @ T_ee_tracker`
     via global closed-form Park-Martin `AX=XB` initialization + SE(3) Huber-LM refinement,
     recovering both `T_base_yam` and `T_ee_tracker` to ~1-2 mm & < 0.2 deg.

Modes:
  # 1. Offline synthetic self-test (verifies solver & FK parity with zero hardware):
  python3 scripts/calibration/calibrate_t_base_yam.py --mock

  # 2. Guided live capture (PASSIVE — move arm via SpaceMouse/Studio, press Enter to log):
  python3 scripts/calibration/calibrate_t_base_yam.py --mode capture \
      --out logs/t_base_yam_session.json

  # 3. Solve from a captured session JSON and optionally update dragonbot.xml:
  python3 scripts/calibration/calibrate_t_base_yam.py --mode solve \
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

# Ensure repo root is importable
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
    project_so3,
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

# Pre-curated 16 diverse, collision-safe YAM calibration waypoints (rad) spanning J1..J6.
# Always re-checked by DragonbotCollisionGuard before any motion in --auto-sweep mode.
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
# Global Closed-Form + Nonlinear SE(3) Solver for B_i = X @ A_i @ Y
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
  cond_number: float
  num_poses: int
  num_pairs_used: int


def _closed_form_init_ax_yb(
    A_list: list[np.ndarray],
    B_list: list[np.ndarray],
    min_pair_angle_deg: float = 12.0,
) -> tuple[np.ndarray, np.ndarray, int, float]:
  """Global closed-form initializer for B_i = X @ A_i @ Y via Park-Martin SVD + LLS.

  Since B_i^{-1} B_j = Y^{-1} (A_i^{-1} A_j) Y, we first solve C_k Y = Y D_k for R_Y
  using all pairs with relative rotation > min_pair_angle_deg, then recover R_X by
  SO(3) chordal averaging, and finally solve (t_X, t_Y) in one exact linear least squares.
  """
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
      # Skip near-180 deg pairs where axis sign can flip
      if na > math.pi - 0.15 or nb > math.pi - 0.15:
        continue
      M += np.outer(alpha, beta)
      n_pairs += 1

  if n_pairs < 3:
    raise ValueError(
        f"Insufficient 3D rotation diversity across poses ({n_pairs} pairs > {min_pair_angle_deg}°). "
        "Capture poses spanning at least 2 distinct rotation axes (J1, J4, J5, J6)."
    )

  # Park & Martin: R_Y = argmax tr(R_Y^T M) -> U diag(1, 1, det(U V^T)) V^T
  U, _, Vt = np.linalg.svd(M)
  det_sign = 1.0 if np.linalg.det(U @ Vt) >= 0.0 else -1.0
  R_Y = U @ np.diag([1.0, 1.0, det_sign]) @ Vt

  # Recover R_X from R_{B_i} = R_X R_{A_i} R_Y  =>  R_X = R_{B_i} R_Y^T R_{A_i}^T
  R_X_samples = [make_se3(B[:3, :3] @ R_Y.T @ A[:3, :3].T, np.zeros(3)) for A, B in zip(A_list, B_list)]
  R_X = average_se3(R_X_samples)[:3, :3]

  # Solve linear system for (t_X, t_Y):  I * t_X + (R_X R_{A_i}) * t_Y = t_{B_i} - R_X t_{A_i}
  H = np.zeros((3 * n, 6), dtype=np.float64)
  rhs = np.zeros(3 * n, dtype=np.float64)
  for i, (A, B) in enumerate(zip(A_list, B_list)):
    H[3 * i:3 * i + 3, 0:3] = np.eye(3)
    H[3 * i:3 * i + 3, 3:6] = R_X @ A[:3, :3]
    rhs[3 * i:3 * i + 3] = B[:3, 3] - R_X @ A[:3, 3]

  sol, _, _, svals = np.linalg.lstsq(H, rhs, rcond=None)
  cond = float(svals[0] / max(svals[-1], 1e-12))
  X0 = make_se3(R_X, sol[0:3])
  Y0 = make_se3(R_Y, sol[3:6])
  return X0, Y0, n_pairs, cond


def solve_t_base_yam(
    A_list: list[np.ndarray],
    B_list: list[np.ndarray],
    rot_weight_mm_per_deg: float = 2.0,
) -> TBaseYamSolution:
  """Solves `T_base_yam` (X) and `T_ee_tracker` (Y) from `B_i = X @ A_i @ Y`."""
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
  X_opt = X0 @ se3_from_vec6(opt_p[0:6])
  Y_opt = Y0 @ se3_from_vec6(opt_p[6:12])

  pos_errs = np.empty(len(A_list), dtype=np.float64)
  rot_errs = np.empty(len(A_list), dtype=np.float64)
  for i, (A, B) in enumerate(zip(A_list, B_list)):
    e_mm, e_deg = pose_error_mm_deg(X_opt @ A @ Y_opt, B)
    pos_errs[i] = e_mm
    rot_errs[i] = e_deg

  return TBaseYamSolution(
      T_base_yam=X_opt,
      T_ee_tracker=Y_opt,
      pos_err_mm=pos_errs,
      rot_err_deg=rot_errs,
      rms_pos_mm=float(np.sqrt(np.mean(pos_errs ** 2))),
      max_pos_mm=float(np.max(pos_errs)),
      rms_rot_deg=float(np.sqrt(np.mean(rot_errs ** 2))),
      max_rot_deg=float(np.max(rot_errs)),
      cond_number=cond,
      num_poses=len(A_list),
      num_pairs_used=n_pairs,
  )


# ---------------------------------------------------------------------------
# Live Vive UDP Reader (from vive_tracker_reader.py :19876)
# ---------------------------------------------------------------------------


class ViveUdpSnapshotReader:
  """Reads live tracker poses broadcast by `scripts/hardware/vive_tracker_reader.py`."""

  def __init__(self, host: str = "127.0.0.1", port: int = 19876) -> None:
    self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    self.sock.bind((host, port))
    self.sock.settimeout(0.2)

  def close(self) -> None:
    try:
      self.sock.close()
    except OSError:
      pass

  def sample_average(
      self,
      duration_s: float = 0.6,
      tracker_serial: str | None = None,
  ) -> dict[str, Any]:
    """Averages tracker & base poses over `duration_s` seconds (stationary hold)."""
    t_end = time.monotonic() + duration_s
    base_samples: list[np.ndarray] = []
    tracker_samples: dict[str, list[np.ndarray]] = {}
    last_pkt: dict[str, Any] = {}

    # Drain stale buffered packets first
    self.sock.setblocking(False)
    while True:
      try:
        self.sock.recvfrom(65535)
      except OSError:
        break
    self.sock.settimeout(0.2)

    while time.monotonic() < t_end:
      try:
        raw, _ = self.sock.recvfrom(65535)
      except socket.timeout:
        continue
      pkt = json.loads(raw.decode("utf-8"))
      last_pkt = pkt

      # Base pose if dual-tracker fusion is valid
      bp = pkt.get("base_pose")
      if isinstance(bp, dict) and bp.get("valid"):
        yaw = float(bp["yaw_rad"])
        T_wb = make_se3(so3_exp(np.array([0.0, 0.0, yaw])), [bp["x"], bp["y"], bp["z"]])
        base_samples.append(T_wb)

      for tr in pkt.get("trackers_garage", []):
        if not tr.get("tracking_valid"):
          continue
        sid = str(tr.get("serial") or tr.get("name"))
        if tracker_serial and sid != tracker_serial:
          continue
        T_wt = se3_from_pos_quat(tr["pos"], tr["quat"])
        tracker_samples.setdefault(sid, []).append(T_wt)

    averaged_trackers = {
        sid: average_se3(samples) for sid, samples in tracker_samples.items() if len(samples) >= 3
    }
    return {
        "base_pose": average_se3(base_samples) if len(base_samples) >= 3 else None,
        "base_mode": last_pkt.get("base_pose", {}).get("mode", "NONE"),
        "baseline_err_mm": last_pkt.get("base_pose", {}).get("baseline_err_mm", 999.0),
        "trackers": averaged_trackers,
        "sample_counts": {sid: len(s) for sid, s in tracker_samples.items()},
    }


def _run_live_capture(args: argparse.Namespace) -> None:
  """Interactive passive (or safe --auto-sweep) Vive + YAM capture session."""
  from simulation.dragonbot_digital_twin.twin_client import TwinBridgeClient

  vive_cfg = json.loads(VIVE_CALIB_PATH.read_text(encoding="utf-8")) if VIVE_CALIB_PATH.exists() else {}
  default_wrist_serial = None
  for serial, role in vive_cfg.get("tracker_roles", {}).items():
    if role == "base_b":
      default_wrist_serial = serial
      break
  wrist_serial = args.wrist_tracker or default_wrist_serial

  print("=== DragonBot V0.2 T_base_yam Live Calibration Capture ===")
  print(f"  Vive UDP port      : 127.0.0.1:{args.vive_port}")
  print(f"  Robot bridge port  : 127.0.0.1:{args.bridge_port}")
  print(f"  Wrist tracker ID   : {wrist_serial or '(auto-detect)'}")
  print(f"  Auto-sweep enabled : {args.auto_sweep}")

  vive = ViveUdpSnapshotReader(port=args.vive_port)
  bridge = TwinBridgeClient(port=args.bridge_port)
  bridge.request_connect()

  print("\nWaiting for Robot-PC bridge telemetry (/yam/joint_states)...")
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
        "Robot-PC bridge not connected or no /yam/joint_states on 127.0.0.1:18765. "
        "Start `scripts/hardware/start_dragonbot_mac.sh` (or SSH tunnel + launch_all.sh) first."
    )
  print(f"  [OK] Connected! Current YAM q = {[round(x, 3) for x in tel.yam_q]}")

  # Step 1: Lock stationary mobile base pose from BOTH base trackers
  input(
      "\n[STEP 1] Ensure mobile base is STATIONARY (powered off/braked) with BOTH Vive trackers "
      "mounted on base_a & base_b.\nPress Enter to record stationary T_world_base..."
  )
  snap_base = vive.sample_average(duration_s=1.0)
  if snap_base["base_pose"] is None or snap_base["base_mode"] != "DUAL_TRACKER":
    vive.close()
    raise RuntimeError(
        f"Need DUAL_TRACKER lock to record T_world_base (got mode={snap_base['base_mode']}, "
        f"trackers={list(snap_base['trackers'].keys())}). Is `vive_tracker_reader.py` running?"
    )
  T_world_base = snap_base["base_pose"]
  bp, bq = se3_to_pos_quat(T_world_base)
  print(
      f"  [OK] Recorded T_world_base: pos={np.round(bp, 4).tolist()}, "
      f"baseline_err={snap_base['baseline_err_mm']:.2f} mm"
  )

  # Step 2: Move Tracker #2 onto YAM wrist
  input(
      f"\n[STEP 2] Without moving the mobile base, rigidly attach Vive Tracker "
      f"({wrist_serial or 'Tracker #2'}) to the YAM wrist / Aero Hand adapter.\n"
      "Press Enter when ready to capture YAM poses..."
  )

  poses: list[dict[str, Any]] = []
  guard = None
  if args.auto_sweep:
    from simulation.dragonbot_digital_twin.collision_guard import DragonbotCollisionGuard

    guard = DragonbotCollisionGuard(xml_path=DRAGONBOT_XML, self_margin_m=0.015, floor_clearance_m=0.04)

  def _smooth_move(q_target: list[float], max_vel: float = 0.25) -> None:
    """Cosine-ramped collision-checked joint move via TwinBridgeClient."""
    assert guard is not None
    tel_now = bridge.get_telemetry()
    if tel_now.yam_q is None:
      raise RuntimeError("Lost YAM joint telemetry during sweep")
    q_start = np.array(tel_now.yam_q, dtype=np.float64)
    q_end = np.array(q_target, dtype=np.float64)
    chk = guard.check_path(q_start, q_end)
    if not chk.safe:
      raise RuntimeError(f"CollisionGuard blocked path to {q_target}: {chk.violation}")

    dist = float(np.max(np.abs(q_end - q_start)))
    dur = max(0.8, (dist / max_vel) * 1.6)  # Peak speed of cosine ramp is (pi/2)*dist/dur
    steps = max(10, int(dur * 30.0))
    hand_open = [0.18] + [0.0] * 15
    for k in range(1, steps + 1):
      s = 0.5 * (1.0 - math.cos(math.pi * k / steps))
      q_cmd = (1.0 - s) * q_start + s * q_end
      bridge.send_cmd(q_cmd.tolist(), hand_open)
      time.sleep(dur / steps)
    time.sleep(0.4)

  stop_requested = False

  def _on_sigint(_sig: int, _frame: Any) -> None:
    nonlocal stop_requested
    stop_requested = True

  prev_handler = signal.signal(signal.SIGINT, _on_sigint)
  try:
    if args.auto_sweep:
      print(f"\nRunning {len(SAFE_SWEEP_WAYPOINTS)} collision-checked waypoints at <= 0.25 rad/s...")
      for idx, wp in enumerate(SAFE_SWEEP_WAYPOINTS, start=1):
        if stop_requested:
          print("  [STOP] SIGINT received — aborting sweep and parking safely.")
          break
        print(f"  [{idx:02d}/{len(SAFE_SWEEP_WAYPOINTS)}] Moving to {[round(x, 2) for x in wp]}...")
        _smooth_move(wp, max_vel=0.25)
        _capture_one_pose(vive, bridge, T_world_base, wrist_serial, poses, idx)
    else:
      print(
          "\nGuided Manual Capture (PASSIVE — zero motor commands sent by this script):\n"
          "  Jog the YAM arm via SpaceMouse / Studio to 15+ diverse poses spanning J1..J6.\n"
          "  Press [Enter] at each static pose to sample 0.6 s, or type 'done' + [Enter] to finish."
      )
      while not stop_requested:
        cmd = input(f"  Pose #{len(poses) + 1} ([Enter]=capture, 'done'=finish): ").strip().lower()
        if cmd in ("done", "q", "quit"):
          break
        _capture_one_pose(vive, bridge, T_world_base, wrist_serial, poses, len(poses) + 1)
  finally:
    signal.signal(signal.SIGINT, prev_handler)
    if args.auto_sweep and guard is not None:
      print("\n[SAFE PARK] Smoothly returning YAM arm to [0, 0, 0, 0, 0, 0]...")
      try:
        _smooth_move([0.0] * 6, max_vel=0.25)
      except Exception as exc:
        print(f"  [WARN] Auto-park error: {exc} — park manually via Studio SAFE PARK [0..0]!")
    vive.close()

  if not poses:
    print("No poses captured; exiting without writing session file.")
    return

  out_path = Path(args.out)
  out_path.parent.mkdir(parents=True, exist_ok=True)
  session = {
      "created_unix": time.time(),
      "wrist_tracker_serial": wrist_serial,
      "T_world_base": T_world_base.tolist(),
      "poses": poses,
  }
  out_path.write_text(json.dumps(session, indent=2) + "\n", encoding="utf-8")
  print(f"\n[OK] Saved {len(poses)} captured poses to {out_path}")

  if len(poses) >= 6:
    print("Running solver immediately on captured session...")
    _run_solve_from_session(session, apply_xml=args.apply_xml, out_json=args.save_config)


def _capture_one_pose(
    vive: ViveUdpSnapshotReader,
    bridge: Any,
    T_world_base: np.ndarray,
    wrist_serial: str | None,
    poses: list[dict[str, Any]],
    idx: int,
) -> None:
  snap = vive.sample_average(duration_s=0.6, tracker_serial=wrist_serial)
  tel = bridge.get_telemetry()
  if tel.yam_q is None:
    print("    [SKIP] Missing YAM joint state.")
    return
  if not snap["trackers"]:
    print("    [SKIP] Wrist Vive tracker not visible during 0.6 s sample.")
    return
  sid = wrist_serial if (wrist_serial and wrist_serial in snap["trackers"]) else next(iter(snap["trackers"]))
  T_wt = snap["trackers"][sid]
  T_bt = se3_inv(T_world_base) @ T_wt
  tp, tq = se3_to_pos_quat(T_bt)
  poses.append({
      "index": idx,
      "timestamp": time.time(),
      "tracker_serial": sid,
      "vive_samples": snap["sample_counts"].get(sid, 0),
      "yam_q": [float(x) for x in tel.yam_q[:6]],
      "T_world_tracker": T_wt.tolist(),
      "T_base_tracker": T_bt.tolist(),
  })
  print(
      f"    [OK] Pose #{len(poses):02d} ({sid}, {snap['sample_counts'].get(sid, 0)} samples): "
      f"p_base_tracker={np.round(tp, 4).tolist()} q_yam={[round(x, 2) for x in tel.yam_q[:6]]}"
  )


def _run_solve_from_session(
    session: dict[str, Any],
    apply_xml: bool = False,
    out_json: Path = T_BASE_YAM_PATH,
) -> TBaseYamSolution:
  kin = YamKinematics(DRAGONBOT_XML)
  A_list: list[np.ndarray] = []
  B_list: list[np.ndarray] = []
  for p in session["poses"]:
    A_list.append(kin.fk_yam_ee(p["yam_q"]))
    B_list.append(np.asarray(p["T_base_tracker"], dtype=np.float64).reshape(4, 4))

  sol = solve_t_base_yam(A_list, B_list)
  pos, quat = se3_to_pos_quat(sol.T_base_yam)
  rpy = rot_to_euler_zyx_deg(sol.T_base_yam[:3, :3])
  ep, eq = se3_to_pos_quat(sol.T_ee_tracker)

  print("\n=== Solved T_base_yam (base_link -> yam_mount) ===")
  print(f"  Poses used         : {sol.num_poses} ({sol.num_pairs_used} rotated pairs, cond={sol.cond_number:.1f})")
  print(f"  Translation (m)    : x={pos[0]:+.5f}, y={pos[1]:+.5f}, z={pos[2]:+.5f}")
  print(f"  Quaternion (wxyz)  : [{quat[0]:.6f}, {quat[1]:.6f}, {quat[2]:.6f}, {quat[3]:.6f}]")
  print(f"  Euler ZYX (deg)    : roll={rpy[0]:+.3f}, pitch={rpy[1]:+.3f}, yaw={rpy[2]:+.3f}")
  print(f"  Residual pos error : RMS = {sol.rms_pos_mm:.2f} mm, MAX = {sol.max_pos_mm:.2f} mm")
  print(f"  Residual rot error : RMS = {sol.rms_rot_deg:.3f} deg, MAX = {sol.max_rot_deg:.3f} deg")
  print(f"  Solved T_ee_tracker: pos={np.round(ep, 4).tolist()}, quat={np.round(eq, 4).tolist()}")

  # Compare against current dragonbot.xml prior
  d_mm, d_deg = pose_error_mm_deg(sol.T_base_yam, kin.T_base_yam_xml)
  print(f"  Delta vs current dragonbot.xml prior: {d_mm:.1f} mm, {d_deg:.2f} deg")
  if sol.rms_pos_mm > 3.0 or sol.rms_rot_deg > 0.5:
    print("  [WARN] Residual exceeds 3 mm / 0.5 deg! Check tracker rigidity, base stillness, or outliers.")
  if sol.cond_number > 80.0:
    print("  [WARN] High translation condition number — add more J4/J5/J6 wrist rotation diversity.")

  out_json.parent.mkdir(parents=True, exist_ok=True)
  payload = {
      "frame_parent": "base_link",
      "frame_child": "yam_mount",
      "pos": [round(float(x), 6) for x in pos],
      "quat_wxyz": [round(float(x), 6) for x in quat],
      "euler_zyx_deg": [round(float(x), 4) for x in rpy],
      "T_base_yam": sol.T_base_yam.tolist(),
      "T_ee_tracker": sol.T_ee_tracker.tolist(),
      "metrics": {
          "num_poses": sol.num_poses,
          "rms_pos_mm": round(sol.rms_pos_mm, 3),
          "max_pos_mm": round(sol.max_pos_mm, 3),
          "rms_rot_deg": round(sol.rms_rot_deg, 4),
          "max_rot_deg": round(sol.max_rot_deg, 4),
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

  return sol


def _run_mock_selftest() -> None:
  """Synthetic end-to-end verification (exact FK + realistic Vive noise + arbitrary mounts)."""
  print("=== Running Offline Synthetic Self-Test for calibrate_t_base_yam.py ===")
  kin = YamKinematics(DRAGONBOT_XML)

  # 1. If MuJoCo is available, verify our XML FK matches MuJoCo MjData to < 1e-9 m!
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
      T_mj = se3_inv(T_w_yam) @ T_w_l6
      T_ours = kin.fk_yam_ee(wp)
      e_mm, e_deg = pose_error_mm_deg(T_mj, T_ours)
      max_fk_mm = max(max_fk_mm, e_mm)
      max_fk_deg = max(max_fk_deg, e_deg)
    print(f"  [PASS] XML FK vs MuJoCo MjData parity: max err = {max_fk_mm:.3e} mm, {max_fk_deg:.3e} deg")
    assert max_fk_mm < 1e-6 and max_fk_deg < 1e-6
  except ImportError:
    print("  [INFO] mujoco not installed in this python; skipping MuJoCo FK parity check.")

  # 2. Ground-truth unknown T_base_yam (with realistic offset & pedestal tilt) + upside-down tracker
  rng = np.random.default_rng(42)
  R_by_gt = so3_exp(np.radians([1.4, -2.1, 3.3]))
  t_by_gt = np.array([0.0735, -0.0082, 0.3184])
  T_base_yam_gt = make_se3(R_by_gt, t_by_gt)

  R_et_gt = so3_exp(np.radians([142.0, -37.0, 68.0]))  # Completely arbitrary orientation!
  t_et_gt = np.array([0.032, -0.048, 0.055])
  T_ee_tracker_gt = make_se3(R_et_gt, t_et_gt)

  # Generate 16 noisy measurements (realistic Vive noise: 0.15 mm pos, 0.05 deg rot)
  A_list = []
  B_list = []
  for wp in SAFE_SWEEP_WAYPOINTS:
    A = kin.fk_yam_ee(wp)
    B_clean = T_base_yam_gt @ A @ T_ee_tracker_gt
    noise_t = rng.normal(0.0, 0.00015, size=3)
    noise_r = so3_exp(np.radians(rng.normal(0.0, 0.05, size=3)))
    B_meas = make_se3(B_clean[:3, :3] @ noise_r, B_clean[:3, 3] + noise_t)
    A_list.append(A)
    B_list.append(B_meas)

  sol = solve_t_base_yam(A_list, B_list)
  err_by_mm, err_by_deg = pose_error_mm_deg(sol.T_base_yam, T_base_yam_gt)
  err_et_mm, err_et_deg = pose_error_mm_deg(sol.T_ee_tracker, T_ee_tracker_gt)
  print(f"  [PASS] Recovered T_base_yam   error vs GT: {err_by_mm:.3f} mm, {err_by_deg:.4f} deg")
  print(f"  [PASS] Recovered T_ee_tracker error vs GT: {err_et_mm:.3f} mm, {err_et_deg:.4f} deg")
  print(f"  [PASS] Measurement residual: RMS = {sol.rms_pos_mm:.3f} mm, {sol.rms_rot_deg:.4f} deg (cond={sol.cond_number:.1f})")
  assert err_by_mm < 0.5 and err_by_deg < 0.1
  assert err_et_mm < 0.5 and err_et_deg < 0.1
  print("ALL T_BASE_YAM SYNTHETIC CHECKS PASSED!")


def main() -> None:
  parser = argparse.ArgumentParser(description="Calibrate 6-DOF T_base_yam using HTC Vive + YAM FK.")
  parser.add_argument("--mock", action="store_true", help="Run offline synthetic verification test")
  parser.add_argument("--mode", choices=("capture", "solve"), default="solve")
  parser.add_argument("--input", type=Path, default=REPO_ROOT / "logs" / "t_base_yam_session.json")
  parser.add_argument("--out", type=Path, default=REPO_ROOT / "logs" / "t_base_yam_session.json")
  parser.add_argument("--save-config", type=Path, default=T_BASE_YAM_PATH)
  parser.add_argument("--apply-xml", action="store_true", help="Update yam_mount in dragonbot.xml")
  parser.add_argument("--vive-port", type=int, default=19876)
  parser.add_argument("--bridge-port", type=int, default=18765)
  parser.add_argument("--wrist-tracker", type=str, default=None, help="Serial of Vive Tracker on wrist")
  parser.add_argument(
      "--auto-sweep",
      action="store_true",
      help="Move YAM arm automatically through 16 collision-guarded waypoints (default: passive manual jog)",
  )
  args = parser.parse_args()

  if args.mock:
    _run_mock_selftest()
    return

  if args.mode == "capture":
    _run_live_capture(args)
  else:
    if not args.input.exists():
      raise FileNotFoundError(
          f"Session file not found: {args.input}. Run `--mode capture` first or `--mock` to test."
      )
    session = json.loads(args.input.read_text(encoding="utf-8"))
    _run_solve_from_session(session, apply_xml=args.apply_xml, out_json=args.save_config)


if __name__ == "__main__":
  main()

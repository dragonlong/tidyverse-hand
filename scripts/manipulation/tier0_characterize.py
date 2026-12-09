#!/usr/bin/env python3
"""Tier 0 Stationary Perception-to-Hover & Aero Hand Characterization (Base OFF).

Runs in MacBook Studio venv (`PY_MJ` with `mujoco`, `numpy`, `scipy`, `PIL`),
talks to Robot-PC `:18765` (YAM + Aero Hand bridge, Base NEVER commanded) and
`:18775` (calibrated 3-camera RGB-D server).

Safety guarantees:
  - Mobile base is NEVER commanded (`base_vel=None`).
  - Every waypoint and swept transition is validated by `DragonbotCollisionGuard`.
  - Smooth cosine-ramped joint interpolation (`<= 0.22 rad/s`).
  - Continuous 30 Hz background heartbeat keeps YAM rock-steady during HTTP fetches.
  - `try / except / finally` + `SIGINT`/`SIGTERM` ALWAYS opens hand (if safe),
    retreats clear, and parks YAM smoothly to `[0..0]` before disarming.

Modes:
  1) inspect-scene  : Capture calibrated 3-cam RGB-D + save pixel/floor-grid overlays
  2) hand-sweep     : Sweep Aero Hand synergies & log 20 Hz actuation/current/temp curves
  3) hover-target   : Localize pixel/XYZ -> collision-guarded IK hover + wrist_cam check
  4) grasp-lift     : Hover -> descend -> adaptive current-monitored grasp -> lift -> hold -> place -> park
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
from typing import Any, Optional
import urllib.request
import zlib

import mujoco
import numpy as np
from PIL import Image, ImageDraw

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from simulation.dragonbot_digital_twin.collision_guard import (
    DragonbotCollisionGuard,
    YAM_HOME_Q,
    YAM_JOINT_HIGH,
    YAM_JOINT_LOW,
)
from simulation.dragonbot_digital_twin.twin_client import TwinBridgeClient

DRAGONBOT_XML = REPO_ROOT / "simulation" / "dragonbot" / "dragonbot.xml"
CAMERAS_YAML = REPO_ROOT / "config" / "cameras.yaml"
MAGIC_FRAME = b"DBRG"

# Exact physical Aero Hand 7-actuator telemetry order (verified from AeroHandConstants):
ACTUATOR_NAMES_7 = [
    "thumb_abd",
    "thumb_cmc",
    "thumb_mcp_ip",
    "index",
    "middle",
    "ring",
    "pinky",
]

# Exact Aero Hand 16-joint upper limits in degrees (from AeroHandConstants.joint_upper_limits)
HAND_JOINT_UL_DEG = np.array([
    100.0, 55.0, 90.0, 90.0,   # thumb: abd, cmc_flex, mcp, ip
    90.0, 90.0, 90.0,          # index: mcp, pip, dip
    90.0, 90.0, 90.0,          # middle
    90.0, 90.0, 90.0,          # ring
    90.0, 90.0, 90.0,          # pinky
], dtype=np.float64)

# Safe off-hard-stop open pose (~10.5 deg thumb_abd -> low idle current)
HAND_OPEN_SLIDERS = np.array([0.105, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)

# Curated stationary YAM arm poses (rad) — all verified with wrist_d435_col CollisionGuard
ARM_POSES: dict[str, list[float]] = {
    "home":     [0.00, 0.00, 0.00,  0.00, 0.00, 0.00],
    "unfold":   [0.00, 0.80, 0.85,  0.00, 0.00, 0.00],  # Mandatory transit from/to home to clear wrist_d435_col
    "ready":    [0.00, 0.85, 1.15, -0.30, 0.00, 0.00],
    "obs":      [0.00, 0.65, 1.05,  0.20, 0.00, 0.00],  # High tucked pose clearing floor workspace
    "shoe_obs": [0.00, 1.95, 1.65, -0.85, 0.00, 0.00],  # Top-down wrist_cam D435 scan pose (|J6|=0, 0.60m above floor)
}

# Palm-down neutral rotation matrix in base_link frame:
# +X_palm(thumb)=+Y_base, +Y_palm(dorsal)=+Z_base, +Z_palm(fingers)=+X_base
_R_PALM_DOWN = np.array(
    [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float64
)


# ---------------------------------------------------------------------------
# Hand Synergy Helpers (6 Sliders -> 16-DOF Radians for /right/joint_control)
# ---------------------------------------------------------------------------


def sliders_to_hand_q16(sliders: np.ndarray | list[float]) -> list[float]:
  """Maps [thumb_abd, thumb_flex, index, middle, ring, pinky] in [0, 1] -> 16 joint radians.

  Hardware-verified limits (2026-12-07 empty sweep on right Aero Hand):
    - thumb_abd kept in [10.5 deg, 82 deg] (off 0-deg & 95-deg mechanical stops).
    - thumb_cmc_flex capped at 8.0 deg: when thumb_abd ~ 80 deg, cmc_abd coupling already
      takes act[1] to ~24 deg, and act[1] hits its physical stop at ~40 deg (>1000 mA).
      Actual thumb opposing flexion is driven cleanly by thumb_mcp + thumb_ip (act[2]).
    - index/middle/ring/pinky mcp/pip/dip capped at 85 deg.
  """
  s = np.clip(np.asarray(sliders, dtype=np.float64), 0.0, 1.0)
  t_abd = max(0.105, min(0.82, float(s[0]))) * 100.0
  t_flx = float(s[1])
  f_idx, f_mid, f_rng, f_pnk = float(s[2]), float(s[3]), float(s[4]), float(s[5])

  deg16 = [
      t_abd,
      t_flx * 15.0,
      t_flx * 85.0,
      t_flx * 85.0,
      f_idx * 85.0, f_idx * 85.0, f_idx * 85.0,
      f_mid * 85.0, f_mid * 85.0, f_mid * 85.0,
      f_rng * 85.0, f_rng * 85.0, f_rng * 85.0,
      f_pnk * 85.0, f_pnk * 85.0, f_pnk * 85.0,
  ]
  return [math.radians(d) for d in deg16]


def synergy_sliders(name: str, level: float) -> np.ndarray:
  """Returns 6 sliders [thumb_abd, thumb_flex, index, middle, ring, pinky] for a synergy."""
  lv = float(np.clip(level, 0.0, 1.0))
  if name == "open":
    return HAND_OPEN_SLIDERS.copy()
  if name == "pregrasp":
    return np.array([0.72, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
  if name == "power_wrap":
    # Cylinder / water-bottle / shoe-midfoot opposing power wrap
    return np.array([0.72, 0.90 * lv, lv, lv, lv, 0.95 * lv], dtype=np.float64)
  if name == "pinch_collar":
    # Thumb + index + middle strong pinch for shoe heel collar or rim
    return np.array([0.82, 0.95 * lv, lv, 0.85 * lv, 0.25 * lv, 0.15 * lv], dtype=np.float64)
  if name == "tripod":
    # Precision tripod (thumb + index + middle) for bottle cap / narrow object
    return np.array([0.80, 0.90 * lv, lv, lv, 0.15 * lv, 0.10 * lv], dtype=np.float64)
  raise ValueError(f"Unknown synergy: {name}")


HAND_OPEN_16 = sliders_to_hand_q16(HAND_OPEN_SLIDERS)


# ---------------------------------------------------------------------------
# Camera Calibration & Geometry Helpers (Pure MuJoCo + Stdlib)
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


def fetch_raw_rgbd(
    cam: str,
    host: str = "127.0.0.1",
    port: int = 18775,
    include_depth: bool = True,
    timeout: float = 8.0,
) -> tuple[bytes, Optional[np.ndarray], dict[str, Any]]:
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


def camera_pose_opencv_in_base(
    model: mujoco.MjModel,
    yam_q: list[float] | np.ndarray,
    cam_name: str,
) -> tuple[np.ndarray, np.ndarray]:
  """Returns (R_base_cam_cv [3x3], t_base_cam [3]) from calibrated dragonbot.xml FK.

  MuJoCo camera axes are (+X right, +Y up, -Z forward); OpenCV optical axes
  are (+X right, +Y down, +Z forward), so R_cv = R_mj @ diag(1, -1, -1).
  """
  data = mujoco.MjData(model)
  data.qpos[:] = 0.0
  data.qpos[3:9] = np.asarray(yam_q[:6], dtype=np.float64)
  mujoco.mj_forward(model, data)
  cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, cam_name)
  if cam_id < 0:
    raise ValueError(f"Camera '{cam_name}' not found in {DRAGONBOT_XML}")
  t_base_cam = data.cam_xpos[cam_id].copy()
  r_mj = data.cam_xmat[cam_id].reshape(3, 3).copy()
  r_cv = r_mj @ np.diag([1.0, -1.0, -1.0])
  return r_cv, t_base_cam


def camera_intrinsics_from_hdr(hdr: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
  """Extracts (K [3x3], dist [5]) from DBRG header (exact calibrated intrinsics)."""
  intr = hdr.get("intrinsics") or {}
  w = float(hdr.get("width", 640))
  h = float(hdr.get("height", 480))
  fx = float(intr.get("fx", 500.0))
  fy = float(intr.get("fy", 500.0))
  cx = float(intr.get("cx", w * 0.5))
  cy = float(intr.get("cy", h * 0.5))
  K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
  dist = np.asarray(intr.get("dist_coeffs", [0.0] * 5), dtype=np.float64)
  return K, dist


def undistort_pixel_norm(u: float, v: float, K: np.ndarray, dist: np.ndarray) -> tuple[float, float]:
  """Iterative Brown-Conrady undistortion (no cv2 required) -> normalized (x_n, y_n)."""
  x0 = (u - K[0, 2]) / K[0, 0]
  y0 = (v - K[1, 2]) / K[1, 1]
  if float(np.max(np.abs(dist))) < 1e-8:
    return x0, y0
  k1, k2, p1, p2, k3 = (list(dist) + [0.0] * 5)[:5]
  x, y = x0, y0
  for _ in range(8):
    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    x = (x0 - dx) / max(radial, 1e-6)
    y = (y0 - dy) / max(radial, 1e-6)
  return x, y


def project_base_to_pixel(
    p_base: np.ndarray,
    r_base_cam: np.ndarray,
    t_base_cam: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
) -> Optional[tuple[float, float]]:
  """Projects a 3D base_link point to distorted image pixel (u, v)."""
  p_cam = r_base_cam.T @ (p_base - t_base_cam)
  if p_cam[2] <= 0.05:
    return None
  x = p_cam[0] / p_cam[2]
  y = p_cam[1] / p_cam[2]
  k1, k2, p1, p2, k3 = (list(dist) + [0.0] * 5)[:5]
  r2 = x * x + y * y
  radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
  xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
  yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
  u = K[0, 0] * xd + K[0, 2]
  v = K[1, 1] * yd + K[1, 2]
  return float(u), float(v)


def localize_pixel_rgbd(
    model: mujoco.MjModel,
    yam_q: list[float] | np.ndarray,
    cam_name: str,
    u: float,
    v: float,
    depth_u16: np.ndarray,
    hdr: dict[str, Any],
    patch_radius: int = 4,
) -> Optional[dict[str, Any]]:
  """Deprojects (u, v) via aligned metric depth into base_link 3D."""
  K, dist = camera_intrinsics_from_hdr(hdr)
  d_scale = float(hdr.get("depth_scale") or 0.001)
  h, w = depth_u16.shape
  ui, vi = int(round(u)), int(round(v))
  r = max(1, int(patch_radius))
  patch = depth_u16[max(0, vi - r):min(h, vi + r + 1), max(0, ui - r):min(w, ui + r + 1)]
  valid = patch[patch > 0]
  if valid.size == 0:
    return None
  z_cam = float(np.median(valid)) * d_scale
  z_std_mm = float(np.std(valid)) * d_scale * 1000.0
  xn, yn = undistort_pixel_norm(u, v, K, dist)
  p_cam = np.array([xn * z_cam, yn * z_cam, z_cam], dtype=np.float64)
  r_bc, t_bc = camera_pose_opencv_in_base(model, yam_q, cam_name)
  p_base = r_bc @ p_cam + t_bc
  return {
      "method": "rgbd",
      "cam": cam_name,
      "pixel": [float(u), float(v)],
      "z_cam_m": z_cam,
      "z_patch_std_mm": z_std_mm,
      "valid_px": int(valid.size),
      "p_base": p_base.tolist(),
  }


def localize_pixel_plane(
    model: mujoco.MjModel,
    yam_q: list[float] | np.ndarray,
    cam_name: str,
    u: float,
    v: float,
    hdr: dict[str, Any],
    plane_z: float = 0.0,
) -> Optional[dict[str, Any]]:
  """Intersects calibrated camera ray at (u, v) with horizontal plane z = plane_z."""
  K, dist = camera_intrinsics_from_hdr(hdr)
  xn, yn = undistort_pixel_norm(u, v, K, dist)
  ray_cam = np.array([xn, yn, 1.0], dtype=np.float64)
  r_bc, t_bc = camera_pose_opencv_in_base(model, yam_q, cam_name)
  ray_base = r_bc @ ray_cam
  if abs(ray_base[2]) < 1e-5:
    return None
  t = (plane_z - t_bc[2]) / ray_base[2]
  if t <= 0.05:
    return None
  p_base = t_bc + t * ray_base
  return {
      "method": f"plane_z={plane_z:.3f}",
      "cam": cam_name,
      "pixel": [float(u), float(v)],
      "ray_t_m": float(t),
      "p_base": p_base.tolist(),
  }


def draw_annotated_grid(
    png_bytes: bytes,
    out_path: Path,
    model: mujoco.MjModel,
    yam_q: list[float] | np.ndarray,
    cam_name: str,
    hdr: dict[str, Any],
    highlight_p_base: Optional[np.ndarray] = None,
) -> None:
  """Saves image with 80 px coordinate grid + calibrated base_link floor XY grid."""
  import io

  img = Image.open(io.BytesIO(png_bytes)).convert("RGB")
  draw = ImageDraw.Draw(img)
  w, h = img.size

  # Light pixel grid every 80 px
  for x in range(80, w, 80):
    draw.line([(x, 0), (x, h)], fill=(100, 100, 100), width=1)
    draw.text((x + 2, 2), str(x), fill=(255, 255, 120))
  for y in range(80, h, 80):
    draw.line([(0, y), (w, y)], fill=(100, 100, 100), width=1)
    draw.text((2, y + 2), str(y), fill=(255, 255, 120))

  # Projected calibrated base_link floor grid (z=0): x in [0.30..0.90], y in [-0.30..+0.30]
  r_bc, t_bc = camera_pose_opencv_in_base(model, yam_q, cam_name)
  K, dist = camera_intrinsics_from_hdr(hdr)

  xs = [0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90]
  ys = [-0.30, -0.20, -0.10, 0.00, 0.10, 0.20, 0.30]

  for xv in xs:
    pts = []
    for yv in ys:
      uv = project_base_to_pixel(np.array([xv, yv, 0.0]), r_bc, t_bc, K, dist)
      if uv is not None and -50 <= uv[0] <= w + 50 and -50 <= uv[1] <= h + 50:
        pts.append(uv)
    if len(pts) >= 2:
      draw.line(pts, fill=(0, 220, 255), width=2)
    uv0 = project_base_to_pixel(np.array([xv, 0.0, 0.0]), r_bc, t_bc, K, dist)
    if uv0 is not None and 0 <= uv0[0] < w and 0 <= uv0[1] < h:
      draw.text((uv0[0] + 3, uv0[1] - 12), f"x={xv:.1f}", fill=(0, 255, 255))

  for yv in ys:
    pts = []
    for xv in xs:
      uv = project_base_to_pixel(np.array([xv, yv, 0.0]), r_bc, t_bc, K, dist)
      if uv is not None and -50 <= uv[0] <= w + 50 and -50 <= uv[1] <= h + 50:
        pts.append(uv)
    if len(pts) >= 2:
      col = (0, 255, 120) if abs(yv) < 1e-6 else (0, 170, 200)
      draw.line(pts, fill=col, width=2 if abs(yv) < 1e-6 else 1)

  if highlight_p_base is not None:
    uv = project_base_to_pixel(highlight_p_base, r_bc, t_bc, K, dist)
    if uv is not None:
      u0, v0 = uv
      draw.ellipse([u0 - 8, v0 - 8, u0 + 8, v0 + 8], outline=(255, 40, 40), width=3)
      draw.line([(u0 - 14, v0), (u0 + 14, v0)], fill=(255, 40, 40), width=2)
      draw.line([(u0, v0 - 14), (u0, v0 + 14)], fill=(255, 40, 40), width=2)
      draw.text(
          (u0 + 10, v0 - 12),
          f"[{highlight_p_base[0]:.3f},{highlight_p_base[1]:.3f},{highlight_p_base[2]:.3f}]",
          fill=(255, 80, 80),
      )

  img.save(out_path)


# ---------------------------------------------------------------------------
# 6-DOF Collision-Guarded IK Solver (Calibrated dragonbot.xml)
# ---------------------------------------------------------------------------


def hand_target_rot(grasp_type: str, yaw_deg: float = 0.0, pitch_deg: Optional[float] = None, roll_deg: Optional[float] = None) -> np.ndarray:
  """Constructs desired `hand_grasp_site` rotation matrix in base_link frame.

  At (roll=0, pitch=0, yaw=0), `_R_PALM_DOWN` has:
    - fingers (+Z_palm) pointing +X_base (forward)
    - dorsal (+Y_palm) pointing +Z_base (up) -> palm facing down (-Z_base)
    - thumb (+X_palm) pointing +Y_base (left)

  Preset orientations:
    - `side_bottle`: palm facing LEFT (+Y) / inward around a vertical bottle so thumb is UP (+Z)
                     and fingers wrap horizontally around the bottle from the right (-Y) side!
                     Achieved by roll = +90 deg (dorsal -> -Y right, thumb -> +Z up, fingers -> +X forward)
                     with slight pitch = +10 deg.
    - `top_shoe`:    palm facing down-forward at pitch = +38 deg, roll = 0 deg (fingers pointing forward-down
                     around shoe heel/midfoot, thumb on left side).
    - `collar_shoe`: steeper palm-down pinch (pitch = +65 deg) to grab vertical heel collar wall.
  """
  if grasp_type == "side_bottle":
    r_d = 90.0 if roll_deg is None else roll_deg
    p_d = 8.0 if pitch_deg is None else pitch_deg
  elif grasp_type == "top_shoe":
    r_d = 0.0 if roll_deg is None else roll_deg
    p_d = 40.0 if pitch_deg is None else pitch_deg
  elif grasp_type == "collar_shoe":
    r_d = 0.0 if roll_deg is None else roll_deg
    p_d = 68.0 if pitch_deg is None else pitch_deg
  else:
    r_d = 0.0 if roll_deg is None else roll_deg
    p_d = 25.0 if pitch_deg is None else pitch_deg

  return _rz(math.radians(yaw_deg)) @ _ry(math.radians(p_d)) @ _rx(math.radians(r_d)) @ _R_PALM_DOWN


def solve_yam_ik_guarded(
    model: mujoco.MjModel,
    guard: DragonbotCollisionGuard,
    target_pos: np.ndarray,
    target_mat: np.ndarray,
    q_seeds: list[np.ndarray],
    site_name: str = "hand_grasp_site",
    max_iters: int = 220,
    pos_tol: float = 1.5e-3,
    rot_tol: float = 2.0e-2,
    max_abs_j6: Optional[float] = None,
) -> tuple[Optional[np.ndarray], float, float, str]:
  """Multi-seed damped least-squares 6-DOF IK filtered by DragonbotCollisionGuard."""
  site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
  if site_id < 0:
    raise ValueError(f"Site '{site_name}' not found in {DRAGONBOT_XML}")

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
      mujoco.mj_forward(model, d_ik)
      e_pos = target_pos - d_ik.site_xpos[site_id]
      e_rot = _rot_err_vec(d_ik.site_xmat[site_id].reshape(3, 3), target_mat)
      pe = float(np.linalg.norm(e_pos))
      re = float(np.linalg.norm(e_rot))
      if pe < pos_tol and re < rot_tol:
        break
      mujoco.mj_jacSite(model, d_ik, jacp, jacr, site_id)
      J = np.vstack([jacp[:, 3:9], 0.5 * jacr[:, 3:9]])
      err = np.concatenate([e_pos, 0.5 * e_rot])
      dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err)
      nrm = float(np.linalg.norm(dq))
      if nrm > 0.20:
        dq *= 0.20 / nrm
      q = np.clip(q + dq, j_low, j_high)

    chk = guard.check_pose(q)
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


# ---------------------------------------------------------------------------
# Safe Hardware Session (30 Hz Heartbeat + Collision Guard + Guaranteed Park)
# ---------------------------------------------------------------------------


class SafeDragonbotSession:
  """Owns the single :18765 connection with continuous heartbeat & drop-proof park."""

  def __init__(
      self,
      bridge_port: int = 18765,
      floor_clearance_m: float = 0.030,
      max_vel: float = 0.18,
  ) -> None:
    self.model = mujoco.MjModel.from_xml_path(str(DRAGONBOT_XML))
    self.guard = DragonbotCollisionGuard(
        xml_path=DRAGONBOT_XML,
        self_margin_m=0.015,
        floor_clearance_m=floor_clearance_m,
    )
    self.max_vel = min(float(max_vel), 0.22)
    self.bridge = TwinBridgeClient(port=bridge_port)
    self.bridge.request_connect()

    self._lock = threading.Lock()
    self._hb_active = False
    self._hb_q = [0.0] * 6
    self._hb_hand_q = list(HAND_OPEN_16)
    self._hb_stop = threading.Event()
    self._hb_thread: Optional[threading.Thread] = None

    self.stop_requested = False
    self._armed_by_us = False
    self._prev_sigint = None
    self._prev_sigterm = None

  def __enter__(self) -> "SafeDragonbotSession":
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0:
      tel = self.bridge.get_telemetry()
      if tel.connected and tel.yam_q is not None:
        break
      time.sleep(0.1)
    tel = self.bridge.get_telemetry()
    if not tel.connected or tel.yam_q is None:
      raise RuntimeError("Robot-PC bridge not connected on :18765.")
    if tel.estop:
      raise RuntimeError(f"Hardware E-STOP active: {tel.fault}")

    self._hb_q = list(tel.yam_q[:6])
    self._hb_thread = threading.Thread(target=self._hb_loop, daemon=True)
    self._hb_thread.start()

    def _on_sig(_s: int, _f: Any) -> None:
      self.stop_requested = True

    self._prev_sigint = signal.signal(signal.SIGINT, _on_sig)
    self._prev_sigterm = signal.signal(signal.SIGTERM, _on_sig)
    print(
        f"[OK] Bridge connected: q={[round(x, 3) for x in tel.yam_q]} "
        f"hand_mA={[round(x, 0) for x in (tel.hand_currents_ma or [])]} "
        f"hand_C={[round(x, 0) for x in (tel.hand_temps_c or [])]}",
        flush=True,
    )
    return self

  def _hb_loop(self) -> None:
    while not self._hb_stop.is_set():
      with self._lock:
        active = self._hb_active
        q = list(self._hb_q)
        hq = list(self._hb_hand_q)
      if active:
        self.bridge.send_cmd(q, hq, base_vel=None)
      time.sleep(0.033)

  def set_heartbeat(self, q: list[float], hand_q16: Optional[list[float]] = None, active: bool = True) -> None:
    with self._lock:
      self._hb_q = [float(x) for x in q[:6]]
      if hand_q16 is not None:
        self._hb_hand_q = [float(x) for x in hand_q16[:16]]
      self._hb_active = active

  def ensure_armed(self, reason: str = "startup") -> None:
    tel = self.bridge.get_telemetry()
    if tel.estop:
      raise RuntimeError("Hardware E-STOP active!")
    if tel.armed:
      return
    if tel.yam_q is None:
      raise RuntimeError("No YAM joint feedback to arm!")
    q_cur = list(tel.yam_q[:6])
    print(f"[ARM] Arming YAM+Hand at current pose ({reason}, Base OFF)...", flush=True)
    self.bridge.send_mode("arm", sim_arm_q=q_cur)
    t_end = time.monotonic() + 2.5
    with self._lock:
      hq = list(self._hb_hand_q)
    while time.monotonic() < t_end:
      self.bridge.send_cmd(q_cur, hq, base_vel=None)
      time.sleep(0.04)
      if self.bridge.get_telemetry().armed:
        break
    t_chk = self.bridge.get_telemetry()
    if not t_chk.armed:
      raise RuntimeError(f"Bridge refused to arm: fault='{t_chk.fault}' estop={t_chk.estop}")
    self._armed_by_us = True
    self.set_heartbeat(q_cur, hq, active=True)

  def move_arm(self, q_target: list[float] | np.ndarray, max_vel: Optional[float] = None) -> None:
    tel = self.bridge.get_telemetry()
    if tel.estop:
      raise RuntimeError(f"Hardware E-STOP active: {tel.fault}")
    if not tel.armed:
      if "heartbeat" in (tel.fault or "").lower():
        self.ensure_armed("heartbeat recovery")
      else:
        raise RuntimeError(f"Bridge disarmed: fault='{tel.fault}'")

    q_start = np.array(self.bridge.get_telemetry().yam_q[:6], dtype=np.float64)
    q_end = np.array(q_target[:6], dtype=np.float64)
    chk = self.guard.check_path(q_start, q_end)
    if not chk.safe:
      raise RuntimeError(f"CollisionGuard blocked path: {chk.violation}")

    vel = min(float(max_vel or self.max_vel), 0.22)
    dist = float(np.max(np.abs(q_end - q_start)))
    with self._lock:
      hq = list(self._hb_hand_q)
    if dist < 0.004:
      self.set_heartbeat(q_end.tolist(), hq, active=True)
      return

    self.set_heartbeat(q_start.tolist(), hq, active=False)
    dur = max(1.0, (dist / vel) * 1.60)
    steps = max(20, int(dur * 30.0))
    for k in range(1, steps + 1):
      if self.stop_requested:
        q_hold = list(self.bridge.get_telemetry().yam_q[:6])
        self.set_heartbeat(q_hold, hq, active=True)
        return
      s = 0.5 * (1.0 - math.cos(math.pi * k / steps))
      q_cmd = (1.0 - s) * q_start + s * q_end
      self.bridge.send_cmd(q_cmd.tolist(), hq, base_vel=None)
      time.sleep(dur / steps)
    self.set_heartbeat(q_end.tolist(), hq, active=True)

  def set_hand_smooth(
      self,
      target_sliders: np.ndarray,
      start_sliders: np.ndarray,
      duration_s: float = 1.2,
      stop_ema_ma: Optional[float] = None,
      stop_sustain_s: float = 0.22,
      log_list: Optional[list[dict[str, Any]]] = None,
      label: str = "",
  ) -> tuple[np.ndarray, bool, dict[str, Any]]:
    """Smoothly interpolates hand sliders while monitoring 20 Hz Aero Hand currents.

    If `stop_ema_ma` is set and any actuator's smoothed |current| stays >= `stop_ema_ma`
    for `stop_sustain_s`, stops closing immediately and holds the achieved gentle grip!
    Returns `(achieved_sliders, contact_triggered, stats)`.
    """
    steps = max(10, int(duration_s * 20.0))
    s_cur = np.asarray(start_sliders, dtype=np.float64).copy()
    s_end = np.asarray(target_sliders, dtype=np.float64).copy()
    ma_window: list[np.ndarray] = []
    over_since = 0.0
    contact_hit = False
    samples_ma = []
    samples_act = []

    for k in range(1, steps + 1):
      if self.stop_requested:
        break
      u = k / steps
      s_now = s_cur + u * (s_end - s_cur)
      hq = sliders_to_hand_q16(s_now)
      with self._lock:
        self._hb_hand_q = hq
      time.sleep(duration_s / steps)

      tel = self.bridge.get_telemetry()
      if tel.fault and "overcurrent" in tel.fault.lower():
        print(f"  [WARN] Robot-PC overcurrent latch tripped: {tel.fault}", flush=True)
        return HAND_OPEN_SLIDERS.copy(), True, {"latched": True, "fault": tel.fault}

      if tel.hand_currents_ma and len(tel.hand_currents_ma) == 7:
        cur_arr = np.asarray(tel.hand_currents_ma, dtype=np.float64)
        act_arr = np.asarray(tel.hand_actuations or [0.0] * 7, dtype=np.float64)
        samples_ma.append(cur_arr)
        samples_act.append(act_arr)
        # 5-sample (250 ms) rolling median rejects single-frame 20-40 ms Feetech acceleration spikes!
        ma_window.append(np.abs(cur_arr))
        if len(ma_window) > 5:
          ma_window.pop(0)
        med_ma = np.median(np.vstack(ma_window), axis=0)
        if log_list is not None:
          log_list.append({
              "t": time.time(),
              "label": label,
              "sliders": [round(float(x), 3) for x in s_now],
              "actuations": [round(float(x), 2) for x in act_arr],
              "currents_ma": [round(float(x), 1) for x in cur_arr],
              "med_ma": [round(float(x), 1) for x in med_ma],
              "temps_c": [round(float(x), 1) for x in (tel.hand_temps_c or [])],
          })

        if stop_ema_ma is not None and len(ma_window) >= 5:
          # Check thumb_mcp_ip + 4 fingers (act[2..6]) sustained median current
          grip_med = float(np.max(med_ma[2:]))
          if grip_med >= stop_ema_ma:
            if over_since <= 0.0:
              over_since = time.monotonic()
            elif (time.monotonic() - over_since) >= stop_sustain_s:
              contact_hit = True
              # Hold current achieved slider (NO backoff, which unloads tendon tension!)
              s_end = s_now.copy()
              break
          else:
            over_since = 0.0

    arr_ma = np.vstack(samples_ma) if samples_ma else np.zeros((1, 7))
    arr_act = np.vstack(samples_act) if samples_act else np.zeros((1, 7))
    stats = {
        "contact_hit": contact_hit,
        "peak_abs_ma": [round(float(x), 1) for x in np.max(np.abs(arr_ma), axis=0)],
        "final_ma": [round(float(x), 1) for x in arr_ma[-1]],
        "final_act": [round(float(x), 1) for x in arr_act[-1]],
    }
    return s_end, contact_hit, stats

  def set_hand_conformal_grasp(
      self,
      target_sliders: np.ndarray,
      start_sliders: np.ndarray,
      duration_s: float = 2.2,
      finger_target_ma: float = 950.0,
      finger_ceil_ma: float = 1280.0,
      min_curl: float = 0.0,
      log_list: Optional[list[dict[str, Any]]] = None,
      label: str = "conformal_grasp",
  ) -> tuple[np.ndarray, bool, dict[str, Any]]:
    """Two-phase static-current per-finger conformal grasp for the 5-finger Aero Hand.

    Phase A: Smoothly advances each active DOF to 55% of target (or stops thumb_abd on contact).
    Phase B: Iterative static-current tightening: pauses 0.22 s between micro-steps so
             20-40 ms Feetech stepping spikes decay completely, reads TRUE static holding
             current per finger, and tightens each finger independently into the golden
             [finger_target_ma, finger_ceil_ma] force band (below the 1500 mA safety latch!).
    """
    s_cur = np.asarray(start_sliders, dtype=np.float64).copy()
    s_tgt = np.asarray(target_sliders, dtype=np.float64).copy()
    s_now = s_cur.copy()
    active_pairs = [(s_i, a_i) for s_i, a_i in ((0, 0), (1, 2), (2, 3), (3, 4), (4, 5), (5, 6)) if s_tgt[s_i] > s_cur[s_i] + 1e-3]

    samples_ma: list[np.ndarray] = []
    samples_act: list[np.ndarray] = []

    def _read_static(wait_s: float = 0.24) -> tuple[np.ndarray, np.ndarray, bool]:
      time.sleep(wait_s)
      ms, acts = [], []
      for _ in range(4):
        tel = self.bridge.get_telemetry()
        if tel.fault and "overcurrent" in tel.fault.lower():
          print(f"  [WARN] Robot-PC overcurrent latch tripped: {tel.fault}", flush=True)
          return np.zeros(7), np.zeros(7), True
        if tel.hand_currents_ma and len(tel.hand_currents_ma) == 7:
          ms.append(np.abs(np.asarray(tel.hand_currents_ma, dtype=np.float64)))
          acts.append(np.asarray(tel.hand_actuations or [0.0] * 7, dtype=np.float64))
        time.sleep(0.035)
      m_mean = np.mean(ms, axis=0) if ms else np.zeros(7)
      a_mean = np.mean(acts, axis=0) if acts else np.zeros(7)
      samples_ma.append(m_mean)
      samples_act.append(a_mean)
      if log_list is not None:
        log_list.append({
            "t": time.time(),
            "label": label,
            "sliders": [round(float(x), 3) for x in s_now],
            "actuations": [round(float(x), 2) for x in a_mean],
            "currents_ma": [round(float(x), 1) for x in m_mean],
        })
      return m_mean, a_mean, False

    # Phase A: Gentle initial wrap to 0.36 (guaranteed BEFORE first contact on 5-8 cm objects!)
    only_abd = (len(active_pairs) == 1 and active_pairs[0][0] == 0)
    if only_abd:
      s_mid = s_tgt.copy()
    else:
      s_mid = s_cur.copy()
      s_mid[0] = s_tgt[0]
      for s_i in range(1, 6):
        s_mid[s_i] = min(s_tgt[s_i], 0.36)
    steps_a = max(12, int((0.7 if only_abd else 0.8) * 20.0))
    for k in range(1, steps_a + 1):
      if self.stop_requested:
        break
      u = k / steps_a
      s_now = s_cur + u * (s_mid - s_cur)
      with self._lock:
        self._hb_hand_q = sliders_to_hand_q16(s_now)
      time.sleep(0.04)

    # Phase B: True closed-loop static-current equalizer per finger (fine steps from pre-contact!)
    # Every active finger is independently driven into [finger_target_ma, finger_ceil_ma].
    max_iters = 5 if only_abd else 26
    for _ in range(max_iters):
      if self.stop_requested:
        break
      static_ma, _, latched = _read_static(wait_s=0.18)
      if latched:
        return HAND_OPEN_SLIDERS.copy(), True, {"latched": True}

      changed = False
      for s_idx, a_idx in active_pairs:
        cur_m = float(static_ma[a_idx])
        if cur_m > finger_ceil_ma:
          # Back off slightly ONLY this overloaded finger so it stays safely < 1500 mA latch
          min_s = 0.105 if s_idx == 0 else 0.0
          back_sz = 0.025 if cur_m > 1600.0 else 0.012
          s_now[s_idx] = max(min_s, s_now[s_idx] - back_sz)
          changed = True
        elif (cur_m < finger_target_ma or (s_idx >= 1 and s_now[s_idx] < min_curl)) and s_now[s_idx] < s_tgt[s_idx] - 1e-3:
          # Fine tightening steps so rigid contact never overshoots past 1500 mA
          step_sz = 0.032 if cur_m < 0.55 * finger_target_ma else 0.018
          if s_idx == 0:
            step_sz = 0.030
          s_now[s_idx] = min(s_tgt[s_idx], s_now[s_idx] + step_sz)
          changed = True

      with self._lock:
        self._hb_hand_q = sliders_to_hand_q16(s_now)
      if not changed:
        break

    final_ma, final_act, _ = _read_static(wait_s=0.24)
    in_band = [float(final_ma[a_i]) >= 0.75 * finger_target_ma for _, a_i in active_pairs]
    hit_any = any(in_band)
    stats = {
        "contact_hit": hit_any,
        "frozen_fingers": [float(final_ma[i + 1]) >= 0.75 * finger_target_ma for i in range(1, 6)],
        "final_sliders": [round(float(x), 3) for x in s_now],
        "peak_abs_ma": [round(float(x), 1) for x in np.max(np.vstack(samples_ma), axis=0)] if samples_ma else [0.0] * 7,
        "final_ma": [round(float(x), 1) for x in final_ma],
        "final_act": [round(float(x), 1) for x in final_act],
    }
    return s_now, hit_any, stats

  def sample_hand_steady(self, hold_s: float, log_list: Optional[list[dict[str, Any]]] = None, label: str = "") -> dict[str, Any]:
    """Samples steady-state Aero Hand telemetry over `hold_s` seconds."""
    t_end = time.monotonic() + hold_s
    ma_list, act_list, tmp_list = [], [], []
    while time.monotonic() < t_end and not self.stop_requested:
      tel = self.bridge.get_telemetry()
      if tel.hand_currents_ma and len(tel.hand_currents_ma) == 7:
        ma_list.append(np.asarray(tel.hand_currents_ma, dtype=np.float64))
        act_list.append(np.asarray(tel.hand_actuations or [0.0] * 7, dtype=np.float64))
        tmp_list.append(np.asarray(tel.hand_temps_c or [0.0] * 7, dtype=np.float64))
        if log_list is not None:
          log_list.append({
              "t": time.time(),
              "label": label,
              "actuations": [round(float(x), 2) for x in act_list[-1]],
              "currents_ma": [round(float(x), 1) for x in ma_list[-1]],
              "temps_c": [round(float(x), 1) for x in tmp_list[-1]],
          })
      time.sleep(0.05)
    ma_arr = np.vstack(ma_list) if ma_list else np.zeros((1, 7))
    act_arr = np.vstack(act_list) if act_list else np.zeros((1, 7))
    tmp_arr = np.vstack(tmp_list) if tmp_list else np.zeros((1, 7))
    return {
        "mean_ma": [round(float(x), 1) for x in np.mean(ma_arr, axis=0)],
        "mean_abs_ma": [round(float(x), 1) for x in np.mean(np.abs(ma_arr), axis=0)],
        "max_abs_ma": [round(float(x), 1) for x in np.max(np.abs(ma_arr), axis=0)],
        "mean_act": [round(float(x), 1) for x in np.mean(act_arr, axis=0)],
        "max_temp_c": round(float(np.max(tmp_arr)), 1),
    }

  def __exit__(self, _exc_type: Any, _exc: Any, _tb: Any) -> None:
    try:
      self.stop_requested = False
      # Always open hand gently before parking
      with self._lock:
        self._hb_hand_q = list(HAND_OPEN_16)
      time.sleep(0.35)

      tel_end = self.bridge.get_telemetry()
      if tel_end.connected and tel_end.yam_q is not None and not tel_end.estop:
        if float(np.max(np.abs(tel_end.yam_q[:6]))) > 0.03:
          if not tel_end.armed:
            self.ensure_armed("safe park")
          if self.bridge.get_telemetry().armed:
            print("[PARK] Returning YAM smoothly to [0..0]...", flush=True)
            # Relax floor margin slightly if currently low, lift via unfold before parking home
            self.guard.set_margins(floor_clearance_m=0.015)
            q_now = np.array(self.bridge.get_telemetry().yam_q[:6], dtype=np.float64)
            chk_direct = self.guard.check_path(q_now, np.zeros(6))
            if not chk_direct.safe:
              q_unfold = np.array(ARM_POSES["unfold"], dtype=np.float64)
              if self.guard.check_path(q_now, q_unfold).safe:
                self.move_arm(q_unfold, max_vel=0.16)
              else:
                q_ready = np.array(ARM_POSES["ready"], dtype=np.float64)
                if self.guard.check_path(q_now, q_ready).safe:
                  self.move_arm(q_ready, max_vel=0.16)
                self.move_arm(q_unfold, max_vel=0.16)
            self.move_arm([0.0] * 6, max_vel=0.16)
            time.sleep(0.4)
      self.set_heartbeat([0.0] * 6, HAND_OPEN_16, active=False)
      if self._armed_by_us or self.bridge.get_telemetry().armed:
        self.bridge.send_mode("disarm")
        time.sleep(0.2)
    except Exception as exc:
      print(f"[WARN] Safe park exception: {exc}", flush=True)
    finally:
      self._hb_stop.set()
      if self._hb_thread is not None:
        self._hb_thread.join(timeout=1.0)
      self.bridge.close()
      if self._prev_sigint is not None:
        signal.signal(signal.SIGINT, self._prev_sigint)
      if self._prev_sigterm is not None:
        signal.signal(signal.SIGTERM, self._prev_sigterm)
      print("[DONE] YAM parked safely, hand OPEN, bridge released.", flush=True)


# ---------------------------------------------------------------------------
# Mode Implementations
# ---------------------------------------------------------------------------


def run_inspect_scene(args: argparse.Namespace) -> None:
  out_dir = Path(args.out_dir)
  out_dir.mkdir(parents=True, exist_ok=True)
  model = mujoco.MjModel.from_xml_path(str(DRAGONBOT_XML))

  def _capture_all(yam_q: list[float], prefix: str = "") -> None:
    meta: dict[str, Any] = {"yam_q": [round(float(x), 4) for x in yam_q], "cameras": {}}
    for cam, inc_d in (("head_cam", True), ("wrist_cam", True), ("base_cam", False)):
      png_bytes, depth_u16, hdr = fetch_raw_rgbd(cam, port=args.camera_port, include_depth=inc_d)
      raw_path = out_dir / f"{prefix}{cam}_rgb.png"
      raw_path.write_bytes(png_bytes)
      grid_path = out_dir / f"{prefix}{cam}_grid.png"
      draw_annotated_grid(png_bytes, grid_path, model, yam_q, cam, hdr)
      valid_pct = 0.0
      if depth_u16 is not None:
        np.save(out_dir / f"{prefix}{cam}_depth_u16.npy", depth_u16)
        valid_pct = 100.0 * float(np.mean(depth_u16 > 0))
      meta["cameras"][cam] = {
          "hdr": hdr,
          "depth_valid_pct": round(valid_pct, 1),
      }
      print(f"  [CAPTURED] {cam}: {raw_path.name} + {grid_path.name} (depth valid={valid_pct:.1f}%)", flush=True)
    (out_dir / f"{prefix}meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

  if args.no_move:
    bridge = TwinBridgeClient(port=args.bridge_port)
    bridge.request_connect()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
      if bridge.get_telemetry().yam_q is not None:
        break
      time.sleep(0.05)
    q = bridge.get_telemetry().yam_q or [0.0] * 6
    bridge.close()
    _capture_all(q)
    return

  with SafeDragonbotSession(bridge_port=args.bridge_port, max_vel=args.max_vel) as sess:
    sess.ensure_armed("inspect-scene")
    if args.arm_pose in ("ready", "shoe_obs"):
      sess.move_arm(ARM_POSES["unfold"])
    q_obs = ARM_POSES[args.arm_pose]
    print(f"[MOVE] Moving to '{args.arm_pose}' pose {q_obs} for unobstructed floor view...", flush=True)
    sess.move_arm(q_obs)
    time.sleep(0.6)
    q_now = sess.bridge.get_telemetry().yam_q or q_obs
    _capture_all(q_now)


def run_hand_sweep(args: argparse.Namespace) -> None:
  out_dir = Path(args.out_dir)
  out_dir.mkdir(parents=True, exist_ok=True)
  tag = args.tag or "empty"
  log_rows: list[dict[str, Any]] = []
  summary: list[dict[str, Any]] = []

  schedule: list[tuple[str, float, float]] = [
      ("open", 0.0, 1.0),
      ("pregrasp", 0.0, 1.2),
      ("power_wrap", 0.30, 1.2),
      ("power_wrap", 0.55, 1.2),
      ("power_wrap", 0.75, 1.2),
      ("power_wrap", 0.90, 1.2),
      ("pregrasp", 0.0, 1.0),
      ("pinch_collar", 0.40, 1.2),
      ("pinch_collar", 0.65, 1.2),
      ("pinch_collar", 0.85, 1.2),
      ("open", 0.0, 1.0),
  ]

  with SafeDragonbotSession(bridge_port=args.bridge_port, max_vel=args.max_vel) as sess:
    sess.ensure_armed("hand-sweep")
    if not args.no_move and args.arm_pose != "home":
      if args.arm_pose == "ready":
        print(f"[MOVE] Unfolding YAM via {ARM_POSES['unfold']}...", flush=True)
        sess.move_arm(ARM_POSES["unfold"])
      q_pose = ARM_POSES[args.arm_pose]
      print(f"[MOVE] Moving YAM to '{args.arm_pose}' pose {q_pose}...", flush=True)
      sess.move_arm(q_pose)
      time.sleep(0.5)

    cur_sliders = HAND_OPEN_SLIDERS.copy()
    print(f"\n=== Aero Hand Synergy & Current Characterization (tag='{tag}', stop_ema={args.stop_ma:.0f} mA) ===", flush=True)
    print(f"{'Synergy':16s} {'Lvl':>4s} | {'Hit':>3s} | {'Steady Mean |mA| [tA,tC,tM,I,M,R,P]':42s} | {'Act deg [tA,tC,tM,I,M,R,P]'}", flush=True)
    print("-" * 108, flush=True)

    for syn, lvl, hold_s in schedule:
      if sess.stop_requested:
        break
      tgt = synergy_sliders(syn, lvl)
      stop_thr = args.stop_ma if syn in ("power_wrap", "pinch_collar", "tripod") else None
      achieved, hit, move_stats = sess.set_hand_smooth(
          tgt,
          cur_sliders,
          duration_s=1.1,
          stop_ema_ma=stop_thr,
          stop_sustain_s=0.25,
          log_list=log_rows,
          label=f"{syn}_{lvl:.2f}_move",
      )
      cur_sliders = achieved
      steady = sess.sample_hand_steady(hold_s, log_list=log_rows, label=f"{syn}_{lvl:.2f}_hold")
      ma_str = ",".join(f"{x:4.0f}" for x in steady["mean_abs_ma"])
      act_str = ",".join(f"{x:5.1f}" for x in steady["mean_act"])
      print(f"{syn:16s} {lvl:4.2f} | {'YES' if hit else ' no':>3s} | [{ma_str}] | [{act_str}] (T={steady['max_temp_c']:.0f}C)", flush=True)
      summary.append({
          "synergy": syn,
          "level": lvl,
          "achieved_sliders": [round(float(x), 3) for x in achieved],
          "contact_hit": hit,
          "move_stats": move_stats,
          "steady": steady,
      })

  out_json = out_dir / f"hand_sweep_{tag}.json"
  out_json.write_text(json.dumps({"tag": tag, "summary": summary, "trace": log_rows}, indent=2) + "\n", encoding="utf-8")
  print(f"\n[OK] Saved hand sweep trace & summary to {out_json}", flush=True)


def run_hover_or_grasp(args: argparse.Namespace, do_grasp: bool) -> None:
  out_dir = Path(args.out_dir)
  out_dir.mkdir(parents=True, exist_ok=True)
  model = mujoco.MjModel.from_xml_path(str(DRAGONBOT_XML))

  # 1) Determine 3D target in base_link
  if args.target_xyz is not None:
    p_target = np.array(args.target_xyz, dtype=np.float64)
    loc_info = {"method": "cli_xyz", "p_base": p_target.tolist()}
  elif args.target_px is not None:
    cam_name = args.target_px[0]
    u, v = float(args.target_px[1]), float(args.target_px[2])
    # Read YAM q from metadata if provided, else live bridge
    if args.meta_json is not None:
      meta = json.loads(Path(args.meta_json).read_text(encoding="utf-8"))
      yam_q = meta["yam_q"]
      hdr = meta["cameras"][cam_name]["hdr"]
      depth_path = Path(args.meta_json).parent / f"{cam_name}_depth_u16.npy"
      depth_u16 = np.load(depth_path) if depth_path.exists() else None
    else:
      bridge = TwinBridgeClient(port=args.bridge_port)
      bridge.request_connect()
      time.sleep(0.5)
      yam_q = bridge.get_telemetry().yam_q or [0.0] * 6
      bridge.close()
      _, depth_u16, hdr = fetch_raw_rgbd(cam_name, port=args.camera_port, include_depth=(cam_name != "base_cam"))

    if args.depth_mode == "rgbd":
      if depth_u16 is None:
        raise RuntimeError(f"Camera {cam_name} has no depth; use --depth-mode plane")
      loc_info = localize_pixel_rgbd(model, yam_q, cam_name, u, v, depth_u16, hdr, patch_radius=args.patch_r)
    else:
      loc_info = localize_pixel_plane(model, yam_q, cam_name, u, v, hdr, plane_z=args.plane_z)
    if loc_info is None:
      raise RuntimeError(f"Failed to localize pixel ({u}, {v}) on {cam_name}")
    p_target = np.array(loc_info["p_base"], dtype=np.float64)
  else:
    raise RuntimeError("Specify either --target-xyz X Y Z or --target-px CAM U V")

  print(f"[TARGET] base_link XYZ = [{p_target[0]:.4f}, {p_target[1]:.4f}, {p_target[2]:.4f}] m ({loc_info['method']})", flush=True)

  # 2) Compute approach, grasp, and lift Cartesian targets
  r_grasp = hand_target_rot(args.grasp_type, yaw_deg=args.yaw_deg, pitch_deg=args.pitch_deg, roll_deg=args.roll_deg)

  if args.grasp_type == "side_bottle":
    # Hover to the RIGHT (-Y) of the bottle with wrist rolled +90 deg (thumb UP, palm facing +Y LEFT),
    # keeping hand OPEN during the sideways slide-in, then abduct thumb (pregrasp) + power_wrap!
    yaw_rad = math.radians(args.yaw_deg)
    fwd = np.array([math.cos(yaw_rad), math.sin(yaw_rad), 0.0])
    left = np.array([-math.sin(yaw_rad), math.cos(yaw_rad), 0.0])
    grasp_pt = p_target + np.array([args.grasp_x_offset, args.grasp_y_offset, args.grasp_z_offset])
    approach_pt = (
        grasp_pt
        - args.approach_back * fwd
        + args.approach_side * left
        + np.array([0.0, 0.0, args.hover_z])
    )
    lift_pt = grasp_pt + np.array([0.0, 0.0, args.lift_z])
  else:
    grasp_pt = p_target + np.array([args.grasp_x_offset, args.grasp_y_offset, args.grasp_z_offset])
    approach_pt = grasp_pt + np.array([0.0, 0.0, args.hover_z])
    lift_pt = grasp_pt + np.array([args.lift_x_offset, 0.0, args.lift_z])

  r_lift = (
      hand_target_rot(args.grasp_type, yaw_deg=args.yaw_deg, pitch_deg=args.lift_pitch_deg, roll_deg=args.roll_deg)
      if args.lift_pitch_deg is not None
      else r_grasp
  )

  # 3) Solve collision-guarded IK for all waypoints
  floor_margin = 0.012 if do_grasp else 0.025
  guard = DragonbotCollisionGuard(xml_path=DRAGONBOT_XML, self_margin_m=0.015, floor_clearance_m=floor_margin)
  q_ready = np.array(ARM_POSES["ready"], dtype=np.float64)
  seeds_base = [
      q_ready,
      np.array([-0.40, 3.20, 1.80, 1.10, -0.45, 1.40]),
      np.array([-0.16, 3.31, 1.78, 1.30, -0.24, 1.49]),
      np.array([0.0, 1.45, 1.25, 0.20, 0.0, 0.0]),
      np.array([0.0, 1.85, 1.20, 0.35, 0.0, 1.35]),
      np.array([0.0, 1.85, 1.20, 0.35, 0.0, -1.35]),
      np.array([0.0, 2.25, 1.15, 0.45, 0.0, 0.0]),
  ]

  q_approach, pe_a, re_a, msg_a = solve_yam_ik_guarded(model, guard, approach_pt, r_grasp, seeds_base)
  if q_approach is None:
    raise RuntimeError(f"Approach IK failed for {approach_pt.round(3)}: {msg_a}")
  print(f"  [IK approach] q={np.round(q_approach, 3).tolist()} err={pe_a*1000:.1f}mm / {math.degrees(re_a):.1f}deg", flush=True)

  q_grasp = q_approach
  q_lift = q_approach
  if do_grasp:
    q_grasp, pe_g, re_g, msg_g = solve_yam_ik_guarded(model, guard, grasp_pt, r_grasp, [q_approach] + seeds_base)
    if q_grasp is None:
      raise RuntimeError(f"Grasp IK failed for {grasp_pt.round(3)}: {msg_g}")
    print(f"  [IK grasp]    q={np.round(q_grasp, 3).tolist()} err={pe_g*1000:.1f}mm / {math.degrees(re_g):.1f}deg", flush=True)

    q_lift, pe_l, re_l, msg_l = solve_yam_ik_guarded(model, guard, lift_pt, r_lift, [q_grasp, q_approach] + seeds_base)
    if q_lift is None:
      raise RuntimeError(f"Lift IK failed for {lift_pt.round(3)}: {msg_l}")
    print(f"  [IK lift]     q={np.round(q_lift, 3).tolist()} err={pe_l*1000:.1f}mm / {math.degrees(re_l):.1f}deg", flush=True)

  # Pre-check swept paths (always transit home <-> unfold <-> ready to clear wrist_d435_col)
  q_unfold = np.array(ARM_POSES["unfold"], dtype=np.float64)
  path_pairs = [
      ("home->unfold", YAM_HOME_Q, q_unfold),
      ("unfold->ready", q_unfold, q_ready),
      ("ready->approach", q_ready, q_approach),
  ]
  if do_grasp:
    path_pairs.extend([
        ("approach->grasp", q_approach, q_grasp),
        ("grasp->lift", q_grasp, q_lift),
        ("lift->grasp", q_lift, q_grasp),
        ("grasp->approach", q_grasp, q_approach),
    ])
  path_pairs.extend([
      ("approach->ready", q_approach, q_ready),
      ("ready->unfold", q_ready, q_unfold),
      ("unfold->home", q_unfold, YAM_HOME_Q),
  ])

  for pname, qa, qb in path_pairs:
    chk = guard.check_path(qa, qb)
    print(f"  [PATH {pname:16s}] safe={chk.safe} min_clear={chk.min_clearance_m*1000:.1f}mm {chk.violation}", flush=True)
    if not chk.safe:
      raise RuntimeError(f"Swept path {pname} failed CollisionGuard: {chk.violation}")

  if args.dry_run:
    print("[DRY-RUN PASS] All IK solutions and swept paths verified safe.", flush=True)
    return

  # 4) Execute live on real DragonBot (Base OFF!)
  trace: list[dict[str, Any]] = []
  tag = args.tag or ("grasp" if do_grasp else "hover")
  with SafeDragonbotSession(bridge_port=args.bridge_port, floor_clearance_m=floor_margin, max_vel=args.max_vel) as sess:
    sess.ensure_armed(tag)
    cur_sliders = HAND_OPEN_SLIDERS.copy()

    print("[1] Unfolding to ready pose...", flush=True)
    sess.move_arm(q_unfold)
    sess.move_arm(q_ready)
    print("[1b] Opening thumb to pregrasp (wide L-shaped catcher's mitt)...", flush=True)
    cur_sliders, _, _ = sess.set_hand_smooth(synergy_sliders("pregrasp", 0.0), cur_sliders, duration_s=0.9)

    print("[2] Moving to diagonal/side hover pose (wrist rotated for grasp)...", flush=True)
    sess.move_arm(q_approach)
    time.sleep(0.5)

    # Capture verification images at hover pose
    q_meas = sess.bridge.get_telemetry().yam_q or q_approach.tolist()
    for cam, inc_d in (("head_cam", True), ("wrist_cam", True), ("base_cam", False)):
      png_b, d_u16, hdr = fetch_raw_rgbd(cam, port=args.camera_port, include_depth=inc_d)
      (out_dir / f"{tag}_hover_{cam}.png").write_bytes(png_b)
      draw_annotated_grid(png_b, out_dir / f"{tag}_hover_{cam}_grid.png", model, q_meas, cam, hdr, highlight_p_base=grasp_pt)
      if d_u16 is not None:
        np.save(out_dir / f"{tag}_hover_{cam}_depth.npy", d_u16)
    print(f"  [SAVED] Hover verification frames to {out_dir}/{tag}_hover_*.png", flush=True)

    if do_grasp and not sess.stop_requested:
      print("[3] Sliding open L-mitt cleanly onto bottle...", flush=True)
      sess.move_arm(q_grasp, max_vel=min(args.max_vel, 0.14))
      time.sleep(0.35)

      print(f"[4] Per-finger conformal grasp ({args.synergy}, lvl={args.close_level:.2f}, target={args.stop_ma:.0f} mA, ceil=1320 mA)...", flush=True)
      tgt_s = synergy_sliders(args.synergy, args.close_level)
      cur_sliders, hit, close_stats = sess.set_hand_conformal_grasp(
          tgt_s,
          cur_sliders,
          duration_s=2.2,
          finger_target_ma=args.stop_ma,
          finger_ceil_ma=1320.0,
          min_curl=args.min_curl,
          log_list=trace,
          label="grasp_close",
      )
      hold_pre = sess.sample_hand_steady(0.5, log_list=trace, label="grasp_settle")
      print(
          f"  [GRASP] contact_hit={hit} frozen={close_stats.get('frozen_fingers')} "
          f"sl={close_stats.get('final_sliders')} steady_mA={hold_pre['mean_abs_ma']} "
          f"act={hold_pre['mean_act']} T={hold_pre['max_temp_c']}C",
          flush=True,
      )

      print(f"[5] Lifting +{args.lift_z*100:.0f} cm and holding {args.hold_s:.1f} s...", flush=True)
      sess.move_arm(q_lift, max_vel=min(args.max_vel, 0.14))
      hold_lift = sess.sample_hand_steady(args.hold_s, log_list=trace, label="lift_hold")
      print(
          f"  [LIFT HOLD] steady_mA={hold_lift['mean_abs_ma']} "
          f"max_mA={hold_lift['max_abs_ma']} act={hold_lift['mean_act']}",
          flush=True,
      )

      # Capture lifted verification frames
      q_lift_meas = sess.bridge.get_telemetry().yam_q or q_lift.tolist()
      for cam in ("head_cam", "base_cam"):
        png_b, _, hdr = fetch_raw_rgbd(cam, port=args.camera_port, include_depth=False)
        (out_dir / f"{tag}_lifted_{cam}.png").write_bytes(png_b)

      print("[6] Lowering gently back down & releasing...", flush=True)
      sess.move_arm(q_grasp, max_vel=min(args.max_vel, 0.14))
      time.sleep(0.3)
      rel_tgt = synergy_sliders("pregrasp", 0.0)
      cur_sliders, _, _ = sess.set_hand_smooth(rel_tgt, cur_sliders, duration_s=0.9, log_list=trace, label="release")
      time.sleep(0.3)

      print("[7] Retreating sideways/up to approach -> ready...", flush=True)
      sess.move_arm(q_approach, max_vel=min(args.max_vel, 0.16))
      cur_sliders, _, _ = sess.set_hand_smooth(HAND_OPEN_SLIDERS, cur_sliders, duration_s=0.8)

      (out_dir / f"{tag}_result.json").write_text(
          json.dumps({
              "tag": tag,
              "loc_info": loc_info,
              "grasp_pt": grasp_pt.tolist(),
              "grasp_type": args.grasp_type,
              "synergy": args.synergy,
              "close_level": args.close_level,
              "stop_ma": args.stop_ma,
              "contact_hit": hit,
              "close_stats": close_stats,
              "hold_pre": hold_pre,
              "hold_lift": hold_lift,
              "trace": trace,
          }, indent=2) + "\n",
          encoding="utf-8",
      )

    print("[8] Returning to ready pose (then auto-park to [0..0])...", flush=True)
    sess.move_arm(q_ready)


def main() -> None:
  p = argparse.ArgumentParser(description="Tier 0 Stationary Perception-to-Hover & Aero Hand Characterization.")
  p.add_argument("--mode", choices=("inspect-scene", "hand-sweep", "hover-target", "grasp-lift"), required=True)
  p.add_argument("--out-dir", type=Path, default=REPO_ROOT / "logs" / "tier0")
  p.add_argument("--tag", type=str, default="")
  p.add_argument("--bridge-port", type=int, default=18765)
  p.add_argument("--camera-port", type=int, default=18775)
  p.add_argument("--max-vel", type=float, default=0.18)
  p.add_argument("--arm-pose", choices=("home", "unfold", "ready", "obs", "shoe_obs"), default="ready")
  p.add_argument("--no-move", action="store_true")
  p.add_argument("--dry-run", action="store_true")

  # Localization arguments
  p.add_argument("--target-xyz", type=float, nargs=3, default=None, help="Target [x y z] in base_link (m)")
  p.add_argument("--target-px", nargs=3, default=None, help="Target <cam> <u> <v>")
  p.add_argument("--meta-json", type=Path, default=None, help="Saved inspect-scene meta.json for offline pixel deprojection")
  p.add_argument("--depth-mode", choices=("rgbd", "plane"), default="rgbd")
  p.add_argument("--plane-z", type=float, default=0.0)
  p.add_argument("--patch-r", type=int, default=4)

  # Grasp & synergy arguments
  p.add_argument("--grasp-type", choices=("side_bottle", "top_shoe", "collar_shoe", "top"), default="side_bottle")
  p.add_argument("--synergy", choices=("power_wrap", "pinch_collar", "tripod"), default="power_wrap")
  p.add_argument("--close-level", type=float, default=0.80)
  p.add_argument("--stop-ma", type=float, default=650.0, help="Adaptive contact-stop EMA current (mA)")
  p.add_argument("--yaw-deg", type=float, default=0.0)
  p.add_argument("--pitch-deg", type=float, default=None)
  p.add_argument("--roll-deg", type=float, default=None)
  p.add_argument("--grasp-x-offset", type=float, default=0.0)
  p.add_argument("--grasp-y-offset", type=float, default=0.0)
  p.add_argument("--grasp-z-offset", type=float, default=0.0)
  p.add_argument("--hover-z", type=float, default=0.10)
  p.add_argument("--approach-back", type=float, default=0.01)
  p.add_argument("--approach-side", type=float, default=-0.145, help="Lateral (+left/-right) side hover offset for side_bottle (m)")
  p.add_argument("--lift-z", type=float, default=0.14)
  p.add_argument("--lift-x-offset", type=float, default=0.0)
  p.add_argument("--lift-pitch-deg", type=float, default=None, help="Optional upward wrist-scoop pitch during lift (deg)")
  p.add_argument("--min-curl", type=float, default=0.0, help="Minimum finger curl floor (for deep J-hook inside cavities)")
  p.add_argument("--hold-s", type=float, default=3.0)

  args = p.parse_args()
  if args.mode == "inspect-scene":
    run_inspect_scene(args)
  elif args.mode == "hand-sweep":
    run_hand_sweep(args)
  elif args.mode == "hover-target":
    run_hover_or_grasp(args, do_grasp=False)
  elif args.mode == "grasp-lift":
    run_hover_or_grasp(args, do_grasp=True)


if __name__ == "__main__":
  main()

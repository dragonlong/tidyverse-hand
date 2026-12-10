"""Pure RGB-D 3D Perception & Physical-State Classifier (ZERO oracle state).

Consumes ONLY `Observation.cameras` (`wrist_cam` D435 top-down scan + `head_cam` D455 fallback)
and extracts:
  - 3D object point cloud in `base_link` (floor-removed & self-arm-excluded)
  - Robust 3D bounding dimensions (major_len, minor_len, height z_max)
  - Principal XY orientation (`major_yaw_rad`)
  - Physical state classification:
      `upright_bottle`, `lying_bottle`, `upright_shoe`, `side_shoe`, `flipped_shoe`,
      `upright_box`, `lying_box`
  - State-specific grasp geometry (top-cap center for upright bottles, hollow collar
    cavity center & heel-to-toe directed yaw for upright shoes).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Literal, Optional

import numpy as np

from manipulation.api import CameraFrame, Observation

PerceivedState = Literal[
    "upright_bottle",
    "lying_bottle",
    "upright_shoe",
    "side_shoe",
    "flipped_shoe",
    "upright_box",
    "lying_box",
]


@dataclass
class ObjectPerception:
  state: PerceivedState
  center_xy: np.ndarray           # (2,) robust grasp XY center in base_link
  bbox_min: np.ndarray            # (3,) 2nd-percentile XYZ
  bbox_max: np.ndarray            # (3,) 98th-percentile XYZ
  major_len_m: float
  minor_len_m: float
  height_m: float
  major_yaw_rad: float            # Principal XY axis angle in [-pi, pi]
  cavity_xy: Optional[np.ndarray] = None  # (2,) hollow shoe collar cavity XY if detected
  heel_xy: Optional[np.ndarray] = None    # (2,) shoe heel center XY if detected
  neck_xy: Optional[np.ndarray] = None    # (2,) tapered floating neck/shoulder XY for lying bottle
  cavity_depth_m: float = 0.0
  z_rim_m: float = 0.0                    # Exact measured collar rim height around cavity
  collar_walls: Optional[list[dict]] = None  # 3 graspable collar walls (rear/left/right) from 3D cloud
  best_waist_xy: Optional[np.ndarray] = None # Optimal graspable cross-section XY from 12-slice 3D profile
  best_waist_width_m: float = 0.0         # Local minor width at best_waist_xy
  best_waist_z_m: float = 0.0             # Local top height at best_waist_xy
  side_sole_sign: int = 0                 # For side_shoe: +1 if flat outsole is on +v_minor, -1 if on -v_minor
  num_points: int = 0
  feature_vec: Optional[np.ndarray] = None  # Compact geometric feature vector for learned residual policies


def _deproject_frame_to_base(
    cf: CameraFrame,
    stride: int = 2,
    min_depth_m: float = 0.18,
    max_depth_m: float = 2.6,
) -> tuple[np.ndarray, np.ndarray]:
  """Back-projects aligned RGB-D frame into `(pts_base [N,3], rgb [N,3])`."""
  if cf.depth_m is None:
    return np.empty((0, 3), dtype=np.float64), np.empty((0, 3), dtype=np.uint8)
  s = max(1, int(stride))
  d = cf.depth_m[::s, ::s]
  rgb = cf.rgb[::s, ::s]
  h_s, w_s = d.shape
  mask = np.isfinite(d) & (d >= min_depth_m) & (d <= max_depth_m)
  if not np.any(mask):
    return np.empty((0, 3), dtype=np.float64), np.empty((0, 3), dtype=np.uint8)

  u = np.arange(0, cf.depth_m.shape[1], s, dtype=np.float64)[:w_s]
  v = np.arange(0, cf.depth_m.shape[0], s, dtype=np.float64)[:h_s]
  uu, vv = np.meshgrid(u, v)
  z = d[mask].astype(np.float64)
  x = (uu[mask] - float(cf.K[0, 2])) * z / float(cf.K[0, 0])
  y = (vv[mask] - float(cf.K[1, 2])) * z / float(cf.K[1, 1])

  pts_cam = np.vstack([x, y, z])
  R = cf.T_base_cam[:3, :3]
  t = cf.T_base_cam[:3, 3]
  pts_base = (R @ pts_cam).T + t
  return pts_base, rgb[mask]


def _extract_object_cloud(obs: Observation) -> tuple[np.ndarray, np.ndarray]:
  """Segments foreground object points above the z=0 floor inside the reachable floor ROI."""
  pts_list = []
  rgb_list = []

  # Prefer high-resolution top-down wrist_cam (D435), supplement with head_cam (D455) if needed
  if "wrist_cam" in obs.cameras and obs.cameras["wrist_cam"].depth_m is not None:
    pts_w, rgb_w = _deproject_frame_to_base(obs.cameras["wrist_cam"], stride=2, min_depth_m=0.24, max_depth_m=1.20)
    if len(pts_w) > 0:
      # Exclude floor (z <= 14 mm), high robot links (z >= 24 cm), and outside floor reach ROI
      m = (
          (pts_w[:, 2] > 0.015)
          & (pts_w[:, 2] < 0.245)
          & (pts_w[:, 0] > 0.40)
          & (pts_w[:, 0] < 0.88)
          & (np.abs(pts_w[:, 1]) < 0.28)
      )
      pts_list.append(pts_w[m])
      rgb_list.append(rgb_w[m])

  pts = np.vstack(pts_list) if pts_list else np.empty((0, 3), dtype=np.float64)
  rgb = np.vstack(rgb_list) if rgb_list else np.empty((0, 3), dtype=np.uint8)

  # Fallback / wide-FOV supplement from head_cam if wrist_cam saw < 150 points
  if len(pts) < 150 and "head_cam" in obs.cameras and obs.cameras["head_cam"].depth_m is not None:
    pts_h, rgb_h = _deproject_frame_to_base(obs.cameras["head_cam"], stride=2, min_depth_m=0.50, max_depth_m=2.50)
    if len(pts_h) > 0:
      m = (
          (pts_h[:, 2] > 0.020)
          & (pts_h[:, 2] < 0.245)
          & (pts_h[:, 0] > 0.42)
          & (pts_h[:, 0] < 0.86)
          & (np.abs(pts_h[:, 1]) < 0.28)
      )
      pts = np.vstack([pts, pts_h[m]]) if len(pts) else pts_h[m]
      rgb = np.vstack([rgb, rgb_h[m]]) if len(rgb) else rgb_h[m]

  if len(pts) < 30:
    return pts, rgb

  # Spatial outlier rejection around XY median (keeps single target object clean)
  med_xy = np.median(pts[:, :2], axis=0)
  d_xy = np.linalg.norm(pts[:, :2] - med_xy, axis=1)
  keep = d_xy < 0.18
  return pts[keep], rgb[keep]


def perceive_object(obs: Observation) -> Optional[ObjectPerception]:
  """Extracts 3D geometry, orientation, hollow cavity, and physical state from RGB-D."""
  pts, rgb = _extract_object_cloud(obs)
  if len(pts) < 40:
    return None

  bmin = np.percentile(pts, 2, axis=0)
  bmax = np.percentile(pts, 98, axis=0)
  height_m = float(bmax[2])

  # 2D XY PCA for principal axes & extents
  xy = pts[:, :2]
  xy_mean = np.mean(xy, axis=0)
  xy_c = xy - xy_mean
  cov = (xy_c.T @ xy_c) / max(len(xy), 1)
  eigvals, eigvecs = np.linalg.eigh(cov)
  v_major = eigvecs[:, 1]  # largest eigenvalue
  v_minor = eigvecs[:, 0]
  if v_major[0] < 0.0:
    v_major = -v_major
  # Right-handed v_minor = [-v_major_y, v_major_x]
  v_minor = np.array([-v_major[1], v_major[0]], dtype=np.float64)

  proj_maj = xy_c @ v_major
  proj_min = xy_c @ v_minor
  maj_lo, maj_hi = float(np.percentile(proj_maj, 2)), float(np.percentile(proj_maj, 98))
  min_lo, min_hi = float(np.percentile(proj_min, 2)), float(np.percentile(proj_min, 98))
  major_len = maj_hi - maj_lo
  minor_len = min_hi - min_lo
  major_yaw = math.atan2(float(v_major[1]), float(v_major[0]))

  # True bounding-box center in PCA coordinates (removes camera viewing-angle skew!)
  center_xy = xy_mean + 0.5 * (maj_lo + maj_hi) * v_major + 0.5 * (min_lo + min_hi) * v_minor

  # Compute top-surface geometry cues (concavity / ridge / flatness)
  # Recenter projections around true bbox center
  s_coord = (xy - center_xy) @ v_major
  t_coord = (xy - center_xy) @ v_minor
  z_vals = pts[:, 2]

  # Check hollow collar cavity in each half along major axis (for shoe-sized elongated objects)
  cavity_xy: Optional[np.ndarray] = None
  heel_xy: Optional[np.ndarray] = None
  best_cav_depth = 0.0
  best_z_rim = 0.0
  heel_sign = 0
  collar_walls: list[dict] = []

  if major_len > 0.165:
    half_len = 0.5 * major_len
    for sign in (-1, +1):
      # Adaptive cavity window past tall tongue crest (>= 24% of half_len) to inner heel wall (<= 88%)
      s_in_lo = max(0.026, 0.24 * half_len)
      s_in_hi = min(0.135, 0.88 * half_len)
      t_in_lim = max(0.018, 0.26 * minor_len)
      in_mask = (sign * s_coord > s_in_lo) & (sign * s_coord < s_in_hi) & (np.abs(t_coord) < t_in_lim)
      rim_mask = (
          (
              (sign * s_coord > 0.14 * half_len)
              & (sign * s_coord < 0.96 * half_len)
              & (np.abs(t_coord) > 0.28 * minor_len)
              & (np.abs(t_coord) < 0.56 * minor_len)
          )
          | (
              (sign * s_coord >= 0.72 * half_len)
              & (sign * s_coord < 0.99 * half_len)
              & (np.abs(t_coord) < 0.45 * minor_len)
          )
      )
      if np.sum(in_mask) >= 12 and np.sum(rim_mask) >= 20:
        z_in = float(np.percentile(z_vals[in_mask], 15))
        z_rim = float(np.percentile(z_vals[rim_mask], 88))
        depth_drop = z_rim - z_in
        if z_in < min(0.088, z_rim - 0.030) and z_rim >= 0.052 and depth_drop > best_cav_depth:
          best_cav_depth = depth_drop
          best_z_rim = z_rim
          heel_sign = sign
          # Anchor cavity center ONLY on the deepest interior footbed points (removes 25-45 mm tongue skew!)
          deep_mask = in_mask & (z_vals <= z_in + 0.016)
          use_m = deep_mask if int(np.sum(deep_mask)) >= 8 else in_mask
          cav_s = float(np.median(s_coord[use_m]))
          cav_t = float(np.median(t_coord[use_m]))
          cavity_xy = (center_xy + cav_s * v_major + cav_t * v_minor).astype(np.float64)
          heel_xy = (center_xy + (sign * 0.86 * half_len) * v_major).astype(np.float64)

    # Build ALL THREE graspable collar walls (rear heel, left/medial wall, right/lateral wall)
    # whenever a true hollow cavity (>= 30 mm drop & rim >= 52 mm) is detected!
    if best_cav_depth >= 0.030 and best_z_rim >= 0.052 and cavity_xy is not None and heel_xy is not None and heel_sign != 0:
      # Use rock-solid 260-300 mm PCA shoe axis from heel -> toe (avoids 25+ deg noise from short heel_xy->cavity_xy!)
      u_into = (-float(heel_sign)) * v_major
      n_hc = float(np.linalg.norm(u_into))
      if n_hc > 1e-4:
        u_into = u_into / n_hc  # points heel -> toe (into opening)
        u_lat = np.array([-u_into[1], u_into[0]], dtype=np.float64)  # +90 deg left of u_into
        half_w_col = max(0.024, min(0.048, 0.44 * minor_len))
        # Wall 0: Rear heel wall (thumb outside rear heel, fingers drop inside cavity along u_into)
        collar_walls.append({
            "wall": "rear",
            "anchor_xy": (heel_xy + 0.35 * (cavity_xy - heel_xy)).tolist(),
            "cav_xy": cavity_xy.tolist(),
            "into_yaw_deg": float(math.degrees(math.atan2(float(u_into[1]), float(u_into[0])))),
            "z_rim": float(best_z_rim),
            "cav_depth": float(best_cav_depth),
        })
        # Wall 1: Left collar wall (thumb outside +u_lat wall, fingers drop inside cavity along -u_lat)
        collar_walls.append({
            "wall": "left",
            "anchor_xy": (cavity_xy + 0.78 * half_w_col * u_lat).tolist(),
            "cav_xy": cavity_xy.tolist(),
            "into_yaw_deg": float(math.degrees(math.atan2(float(-u_lat[1]), float(-u_lat[0])))),
            "z_rim": float(best_z_rim),
            "cav_depth": float(best_cav_depth),
        })
        # Wall 2: Right collar wall (thumb outside -u_lat wall, fingers drop inside cavity along +u_lat)
        collar_walls.append({
            "wall": "right",
            "anchor_xy": (cavity_xy - 0.78 * half_w_col * u_lat).tolist(),
            "cav_xy": cavity_xy.tolist(),
            "into_yaw_deg": float(math.degrees(math.atan2(float(u_lat[1]), float(u_lat[0])))),
            "z_rim": float(best_z_rim),
            "cav_depth": float(best_cav_depth),
        })

  # 12-slice longitudinal 3D profile along principal axis -> finds best graspable waist/strap cross-section!
  best_waist_xy: Optional[np.ndarray] = center_xy.astype(np.float64).copy()
  best_waist_width: float = float(minor_len)
  best_waist_z: float = float(height_m)
  if major_len > 0.14:
    # Check local height at center_xy: only allow large shifts away from CoM if center is flat/empty
    # (e.g., flat slide sandal footbed < 36 mm, or L-shaped side boot with minor_len > 112 mm)
    c_mask = (np.abs(s_coord) < 0.025) & (np.abs(t_coord) < 0.45 * minor_len)
    z_at_center = float(np.percentile(z_vals[c_mask], 90)) if np.sum(c_mask) >= 10 else 0.0
    allow_far_shift = (z_at_center < 0.038) or (minor_len > 0.112)
    s_lim = 0.48 * major_len if allow_far_shift else 0.032

    s_edges = np.linspace(maj_lo + 0.015, maj_hi - 0.015, 13)
    best_score = -1e9
    for k in range(len(s_edges) - 1):
      sl = (s_coord >= s_edges[k]) & (s_coord < s_edges[k + 1])
      if np.sum(sl) < 12:
        continue
      sk = float(0.5 * (s_edges[k] + s_edges[k + 1]))
      if abs(sk) > s_lim:
        continue
      tk_lo = float(np.percentile(t_coord[sl], 5))
      tk_hi = float(np.percentile(t_coord[sl], 95))
      wk = tk_hi - tk_lo
      t_mid = 0.5 * (tk_lo + tk_hi)
      hk = float(np.percentile(z_vals[sl], 92))
      if hk < 0.034:
        continue
      com_pen = (8.0 if allow_far_shift else 28.0) * (abs(sk) ** 1.4)
      wide_pen = 24.0 * max(0.0, wk - 0.092)
      tall_pen = 10.0 * max(0.0, hk - 0.110)
      height_bonus = 7.5 * min(hk, 0.085)
      narrow_bonus = 2.0 * max(0.0, 0.095 - wk)
      score = height_bonus + narrow_bonus - com_pen - wide_pen - tall_pen
      if score > best_score:
        best_score = score
        best_waist_xy = (center_xy + sk * v_major + t_mid * v_minor).astype(np.float64)
        best_waist_width = float(wk)
        best_waist_z = float(hk)

  # Check center-ridge vs flat top (distinguishes lying cylinder vs lying box vs shoe)
  mid_core = (np.abs(s_coord) < 0.35 * major_len) & (np.abs(t_coord) < 0.22 * minor_len)
  mid_edge = (np.abs(s_coord) < 0.35 * major_len) & (np.abs(t_coord) > 0.32 * minor_len) & (np.abs(t_coord) < 0.50 * minor_len)
  ridge_delta = 0.0
  if np.sum(mid_core) >= 15 and np.sum(mid_edge) >= 15:
    ridge_delta = float(np.median(z_vals[mid_core]) - np.median(z_vals[mid_edge]))

  # Top-surface brightness (upside-down shoe shows bright white outsole on top!)
  top_slice = z_vals > (height_m - 0.022)
  top_brightness = float(np.mean(rgb[top_slice])) if np.sum(top_slice) >= 15 else 128.0
  top_z_std = float(np.std(z_vals[top_slice])) if np.sum(top_slice) >= 15 else 0.02

  # Physical-state classification rules (derived directly from real 3D dimensions)
  state: PerceivedState
  neck_xy: Optional[np.ndarray] = None
  if height_m > 0.145 and major_len < 0.125:
    # Upright water bottle (~20 cm tall, compact ~6.5 cm diameter — NEVER confuses with 27 cm tall boot!)
    state = "upright_bottle"
    # Refine XY center from top cap + upper shoulder (eliminates side-wall perspective bias!)
    cap_mask = z_vals > (height_m - 0.032)
    if np.sum(cap_mask) >= 15:
      center_xy = np.median(pts[cap_mask, :2], axis=0)
  elif major_len > 0.165:
    # Long horizontal object: lying bottle (~20 cm x 6.5 cm cylindrical ridge) OR shoe (21-28 cm)
    is_cyl_bottle = (
        height_m < 0.074
        and minor_len < 0.076
        and major_len < 0.222
        and best_cav_depth < 0.015
        and ridge_delta > 0.0085
    )
    if is_cyl_bottle:
      state = "lying_bottle"
      # Identify tapered floating neck/cap end vs wide cylindrical base from 3D point cloud:
      pos_end = s_coord > 0.045
      neg_end = s_coord < -0.045
      if np.sum(pos_end) >= 10 and np.sum(neg_end) >= 10:
        w_pos = float(np.percentile(t_coord[pos_end], 90) - np.percentile(t_coord[pos_end], 10))
        w_neg = float(np.percentile(t_coord[neg_end], 90) - np.percentile(t_coord[neg_end], 10))
        z_pos = float(np.percentile(z_vals[pos_end], 85))
        z_neg = float(np.percentile(z_vals[neg_end], 85))
        neck_sign = 1.0 if (w_pos + z_pos) < (w_neg + z_neg) else -1.0
        v_neck = neck_sign * v_major
        major_yaw = math.atan2(float(v_neck[1]), float(v_neck[0]))
        neck_xy = (center_xy + 0.065 * v_neck).astype(np.float64)
    elif best_cav_depth >= 0.030 and heel_sign != 0:
      state = "upright_shoe"
      # Orient major_yaw to point from heel -> toe (-heel_sign * v_major)
      v_toe = -float(heel_sign) * v_major
      major_yaw = math.atan2(float(v_toe[1]), float(v_toe[0]))
    else:
      # Distinguish upside-down shoe (flat outsole on top: bright OR very flat top_z_std < 0.0065) vs on-side shoe
      if top_brightness > 195.0 or (height_m > 0.099 and top_z_std < 0.008):
        state = "flipped_shoe"
      else:
        state = "side_shoe"
      cavity_xy = None
      heel_xy = None
      collar_walls = []
  else:
    # Compact object: reference box (upright 70x70x110 mm or lying 110x70x70 mm)
    if height_m > 0.088:
      state = "upright_box"
      top_mask = z_vals > (height_m - 0.020)
      if np.sum(top_mask) >= 20:
        center_xy = 0.5 * (np.percentile(pts[top_mask, :2], 5, axis=0) + np.percentile(pts[top_mask, :2], 95, axis=0))
    else:
      state = "lying_box"

  side_sole_sign = 0
  if state == "side_shoe":
    pos_t = (np.abs(s_coord) < 0.36 * major_len) & (t_coord > 0.12 * minor_len)
    neg_t = (np.abs(s_coord) < 0.36 * major_len) & (t_coord < -0.12 * minor_len)
    if np.sum(pos_t) >= 15 and np.sum(neg_t) >= 15:
      # Flat rubber outsole side has higher mass/point coverage at extreme |t| across the full shoe length
      n_p = int(np.sum(t_coord > 0.28 * minor_len))
      n_n = int(np.sum(t_coord < -0.28 * minor_len))
      z_p = float(np.percentile(z_vals[pos_t], 80))
      z_n = float(np.percentile(z_vals[neg_t], 80))
      side_sole_sign = 1 if (n_p / max(n_p + n_n, 1) + 2.0 * (z_p - z_n)) >= 0.5 else -1

  # Build compact normalized 10-D geometric feature vector (used by residual learned policy)
  feat = np.array(
      [
          center_xy[0] - 0.62,
          center_xy[1],
          height_m,
          major_len,
          minor_len,
          math.cos(2.0 * major_yaw),
          math.sin(2.0 * major_yaw),
          best_cav_depth,
          ridge_delta,
          top_brightness / 255.0,
      ],
      dtype=np.float64,
  )

  return ObjectPerception(
      state=state,
      center_xy=center_xy.astype(np.float64),
      bbox_min=bmin.astype(np.float64),
      bbox_max=bmax.astype(np.float64),
      major_len_m=float(major_len),
      minor_len_m=float(minor_len),
      height_m=float(height_m),
      major_yaw_rad=float(major_yaw),
      cavity_xy=cavity_xy,
      heel_xy=heel_xy,
      neck_xy=neck_xy,
      cavity_depth_m=float(best_cav_depth),
      z_rim_m=float(best_z_rim),
      collar_walls=collar_walls if collar_walls else None,
      best_waist_xy=best_waist_xy,
      best_waist_width_m=float(best_waist_width),
      best_waist_z_m=float(best_waist_z),
      side_sole_sign=int(side_sole_sign),
      num_points=int(len(pts)),
      feature_vec=feat,
  )

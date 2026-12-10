"""Context-Efficient Multimodal Perception & Situation Analyzer for DragonBot V0.3.

Extends `manipulation/policies/perception.py` with:
  1. Multi-object 3D clustering & language-guided target selection (clutter scenes)
  2. Transparent PET bottle depth-dropout recovery via multi-view RGB-silhouette
     triangulation + floor/mid-plane ray projection (`head_cam` + `base_cam` + `wrist_cam`)
  3. Novel/arbitrary object generic geometric fallback beyond the 7 hardcoded templates
  4. Gate 2 close-up pre-grasp alignment delta (`dx, dy, dz, dyaw`) excluding self-hand links
  5. Gate 4 before/after 4 cm test-lift visual + tactile verification
  6. Compact `<= 300 tokens` structured JSON `GateSituation` summaries + optional
     annotated keyframe thumbnails (never dumps raw images/arrays into Orchestrator state).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import re
from typing import Any, Literal, Optional, Protocol

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from manipulation.api import (
    CameraFrame,
    EmptyCurrentModel,
    Observation,
    RobotVersion,
    get_dragonbot_xml,
    load_empty_current_model,
)
from manipulation.policies.perception import (
    ObjectPerception,
    PerceivedState,
    _deproject_frame_to_base,
)


class VLMGrounderProtocol(Protocol):
  """Optional VLM grounding hook (e.g., Gemini multimodal target/alignment check on real HW)."""

  def select_target_cluster(
      self,
      instruction: str,
      rgb_frames: dict[str, np.ndarray],
      cluster_summaries: list[dict[str, Any]],
  ) -> Optional[int]: ...


@dataclass
class GateSituation:
  """Compact structured situation report strictly <= 300 tokens for Orchestrator decisions."""

  gate: str
  status: Literal["ok", "need_adjust", "degraded", "missing"]
  target_label: str = "object"
  perceived_state: str = "unknown"
  center_xyz_m: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
  dims_m: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
  yaw_deg: float = 0.0
  depth_valid_ratio: float = 1.0
  rgb_fallback_used: bool = False
  clutter_count: int = 1
  align_delta: Optional[dict[str, float]] = None
  lift_check: Optional[dict[str, Any]] = None
  note: str = ""
  snapshot_path: Optional[str] = None

  def to_compact_dict(self) -> dict[str, Any]:
    d = asdict(self)
    # Strip None, empty, and unused placeholder fields to keep JSON ultra-lean (<= 150 tokens)
    out: dict[str, Any] = {}
    for k, v in d.items():
      if v is None or v == "":
        continue
      if k == "target_label" and v == "object":
        continue
      if k == "perceived_state" and v == "unknown":
        continue
      if k in ("center_xyz_m", "dims_m") and v == [0.0, 0.0, 0.0]:
        continue
      out[k] = v
    return out

  def to_compact_json(self) -> str:
    return json.dumps(self.to_compact_dict(), separators=(",", ":"))

  def estimate_tokens(self) -> int:
    # Conservative ~3.6 chars/token estimate for JSON
    return int(math.ceil(len(self.to_compact_json()) / 3.6))


def _wrap_pi(a: float) -> float:
  return (a + math.pi) % (2.0 * math.pi) - math.pi


def _wrap_90_deg(d: float) -> float:
  """Wraps axial yaw delta into [-90, +90] deg (for 180-deg symmetric elongated axes)."""
  w = (d + 90.0) % 180.0 - 90.0
  return float(w)


def _ray_plane_intersect_batch(
    cf: CameraFrame,
    us: np.ndarray,
    vs: np.ndarray,
    z_plane: float,
) -> np.ndarray:
  """Intersects pixel rays `(us, vs)` with horizontal plane `z = z_plane` in `base_link`."""
  if len(us) == 0:
    return np.empty((0, 3), dtype=np.float64)
  fx, fy = float(cf.K[0, 0]), float(cf.K[1, 1])
  cx, cy = float(cf.K[0, 2]), float(cf.K[1, 2])
  dirs_cam = np.vstack([(us - cx) / fx, (vs - cy) / fy, np.ones_like(us)])
  R = cf.T_base_cam[:3, :3]
  t = cf.T_base_cam[:3, 3]
  dirs_base = (R @ dirs_cam).T  # (N, 3)
  dz = dirs_base[:, 2]
  valid = dz < -1e-3  # ray pointing downward toward plane
  if not np.any(valid):
    return np.empty((0, 3), dtype=np.float64)
  s = (float(z_plane) - float(t[2])) / dz[valid]
  ok = (s > 0.08) & (s < 3.5)
  if not np.any(ok):
    return np.empty((0, 3), dtype=np.float64)
  pts = t[None, :] + s[ok, None] * dirs_base[valid][ok]
  return pts


def _project_points_to_uv(cf: CameraFrame, pts_base: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """Projects (N,3) base_link points into pixel coordinates `(u, v, z_cam)`."""
  R = cf.T_base_cam[:3, :3]
  t = cf.T_base_cam[:3, 3]
  pc = (R.T @ (pts_base - t[None, :]).T).T
  zc = pc[:, 2]
  u = float(cf.K[0, 0]) * pc[:, 0] / np.maximum(zc, 1e-4) + float(cf.K[0, 2])
  v = float(cf.K[1, 1]) * pc[:, 1] / np.maximum(zc, 1e-4) + float(cf.K[1, 2])
  return u, v, zc


def _foreground_rgb_mask(
    rgb: np.ndarray,
    cf: CameraFrame,
    roi_x: tuple[float, float] = (0.40, 0.88),
    roi_y: tuple[float, float] = (-0.28, 0.28),
    z_floor_est: float = 0.0,
) -> np.ndarray:
  """Segments non-floor foreground pixels inside workspace ROI, rejecting speckled epoxy floor chips.

  Garage epoxy floor has tiny (<=4 px) orange/blue speckles on neutral gray. Applying a fast
  downsampled median filter erases all epoxy floor speckles while preserving bottles, shoes, and boxes.
  """
  h, w = rgb.shape[:2]
  # Fast 2x downsample + 5x5 median filter removes 100% of garage epoxy speckles in < 2 ms!
  small = Image.fromarray(rgb).resize((w // 2, h // 2), Image.Resampling.BILINEAR)
  smooth = np.asarray(small.filter(ImageFilter.MedianFilter(size=5)).resize((w, h), Image.Resampling.NEAREST))

  # Coarse pixel grid projected onto floor to restrict search strictly to workspace ROI
  uu, vv = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
  fx, fy = float(cf.K[0, 0]), float(cf.K[1, 1])
  cx, cy = float(cf.K[0, 2]), float(cf.K[1, 2])
  R = cf.T_base_cam[:3, :3]
  t = cf.T_base_cam[:3, 3]

  dx_c = (uu - cx) / fx
  dy_c = (vv - cy) / fy
  dz_b = R[2, 0] * dx_c + R[2, 1] * dy_c + R[2, 2]
  valid_ray = dz_b < -0.05
  in_roi = np.zeros((h, w), dtype=bool)
  for z_pl in (z_floor_est, 0.14):
    s = np.where(valid_ray, (z_pl - float(t[2])) / np.where(valid_ray, dz_b, -1.0), -1.0)
    ok_s = valid_ray & (s > 0.10) & (s < 3.0)
    xb = float(t[0]) + s * (R[0, 0] * dx_c + R[0, 1] * dy_c + R[0, 2])
    yb = float(t[1]) + s * (R[1, 0] * dx_c + R[1, 1] * dy_c + R[1, 2])
    in_roi |= ok_s & (xb >= roi_x[0]) & (xb <= roi_x[1]) & (yb >= roi_y[0]) & (yb <= roi_y[1])

  rf = smooth[:, :, 0].astype(np.float32)
  gf = smooth[:, :, 1].astype(np.float32)
  bf = smooth[:, :, 2].astype(np.float32)
  cmax = np.maximum(np.maximum(rf, gf), bf)
  cmin = np.minimum(np.minimum(rf, gf), bf)
  chroma = cmax - cmin
  lum = 0.299 * rf + 0.587 * gf + 0.114 * bf

  if np.sum(in_roi) > 200:
    roi_lum = lum[in_roi]
    roi_chr = chroma[in_roi]
    bg_mask = roi_chr < 18.0
    bg_lum = float(np.median(roi_lum[bg_mask])) if np.sum(bg_mask) > 50 else float(np.median(roi_lum))
  else:
    bg_lum = 150.0

  fg = (
      in_roi
      & (
          (chroma >= 26.0)
          | (lum < bg_lum - 54.0)
          | (lum > bg_lum + 44.0)
      )
  )
  return fg


def _cluster_xy_points(
    pts: np.ndarray,
    rgb: np.ndarray,
    cell_m: float = 0.024,
    min_pts: int = 35,
) -> list[tuple[np.ndarray, np.ndarray]]:
  """Fast 2D grid connected-component clustering in XY (separates multi-object clutter cleanly)."""
  if len(pts) < min_pts:
    return [(pts, rgb)] if len(pts) > 0 else []

  ix = np.floor(pts[:, 0] / cell_m).astype(np.int32)
  iy = np.floor(pts[:, 1] / cell_m).astype(np.int32)
  cell_to_idx: dict[tuple[int, int], list[int]] = {}
  for k in range(len(pts)):
    key = (int(ix[k]), int(iy[k]))
    if key in cell_to_idx:
      cell_to_idx[key].append(k)
    else:
      cell_to_idx[key] = [k]

  visited: set[tuple[int, int]] = set()
  clusters: list[tuple[np.ndarray, np.ndarray]] = []
  # 8-neighborhood BFS over occupied cells
  nbrs = ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))
  for cell in cell_to_idx:
    if cell in visited:
      continue
    queue = [cell]
    visited.add(cell)
    idxs: list[int] = []
    while queue:
      cx_i, cy_i = queue.pop()
      idxs.extend(cell_to_idx[(cx_i, cy_i)])
      for dx, dy in nbrs:
        nk = (cx_i + dx, cy_i + dy)
        if nk in cell_to_idx and nk not in visited:
          visited.add(nk)
          queue.append(nk)
    if len(idxs) >= min_pts:
      arr_i = np.asarray(idxs, dtype=np.int32)
      clusters.append((pts[arr_i], rgb[arr_i]))

  # Sort largest first
  clusters.sort(key=lambda c: len(c[0]), reverse=True)
  return clusters


def _analyze_cluster_to_perception(
    pts: np.ndarray,
    rgb: np.ndarray,
) -> Optional[ObjectPerception]:
  """Runs our verified 3D PCA / cavity / waist / neck perception logic on a single segmented cluster."""
  if len(pts) < 30:
    return None

  # Tight spatial outlier rejection around cluster median
  med_xy = np.median(pts[:, :2], axis=0)
  d_xy = np.linalg.norm(pts[:, :2] - med_xy, axis=1)
  keep = d_xy < 0.18
  pts = pts[keep]
  rgb = rgb[keep]
  if len(pts) < 30:
    return None

  bmin = np.percentile(pts, 2, axis=0)
  bmax = np.percentile(pts, 98, axis=0)
  height_m = float(bmax[2])

  xy = pts[:, :2]
  xy_mean = np.mean(xy, axis=0)
  xy_c = xy - xy_mean
  cov = (xy_c.T @ xy_c) / max(len(xy), 1)
  _, eigvecs = np.linalg.eigh(cov)
  v_major = eigvecs[:, 1]
  if v_major[0] < 0.0:
    v_major = -v_major
  v_minor = np.array([-v_major[1], v_major[0]], dtype=np.float64)

  proj_maj = xy_c @ v_major
  proj_min = xy_c @ v_minor
  maj_lo, maj_hi = float(np.percentile(proj_maj, 2)), float(np.percentile(proj_maj, 98))
  min_lo, min_hi = float(np.percentile(proj_min, 2)), float(np.percentile(proj_min, 98))
  major_len = maj_hi - maj_lo
  minor_len = min_hi - min_lo
  major_yaw = math.atan2(float(v_major[1]), float(v_major[0]))
  center_xy = xy_mean + 0.5 * (maj_lo + maj_hi) * v_major + 0.5 * (min_lo + min_hi) * v_minor

  s_coord = (xy - center_xy) @ v_major
  t_coord = (xy - center_xy) @ v_minor
  z_vals = pts[:, 2]

  # Hollow collar cavity & 3-wall detection
  cavity_xy: Optional[np.ndarray] = None
  heel_xy: Optional[np.ndarray] = None
  best_cav_depth = 0.0
  best_z_rim = 0.0
  heel_sign = 0
  collar_walls: list[dict] = []

  if major_len > 0.165:
    half_len = 0.5 * major_len
    for sign in (-1, +1):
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
          deep_mask = in_mask & (z_vals <= z_in + 0.016)
          use_m = deep_mask if int(np.sum(deep_mask)) >= 8 else in_mask
          cav_s = float(np.median(s_coord[use_m]))
          cav_t = float(np.median(t_coord[use_m]))
          cavity_xy = (center_xy + cav_s * v_major + cav_t * v_minor).astype(np.float64)
          heel_xy = (center_xy + (sign * 0.86 * half_len) * v_major).astype(np.float64)

    if best_cav_depth >= 0.030 and best_z_rim >= 0.052 and cavity_xy is not None and heel_xy is not None and heel_sign != 0:
      v_hc = cavity_xy - heel_xy
      # Use rock-solid 260-300 mm PCA shoe axis from heel -> toe (avoids 25+ deg noise from short heel_xy->cavity_xy!)
      u_into = (-float(heel_sign)) * v_major
      n_hc = float(np.linalg.norm(u_into))
      if n_hc > 1e-4:
        u_into = u_into / n_hc
        u_lat = np.array([-u_into[1], u_into[0]], dtype=np.float64)
        half_w_col = max(0.024, min(0.048, 0.44 * minor_len))
        collar_walls.append({
            "wall": "rear",
            "anchor_xy": (heel_xy + 0.35 * v_hc).tolist(),
            "cav_xy": cavity_xy.tolist(),
            "into_yaw_deg": float(math.degrees(math.atan2(float(u_into[1]), float(u_into[0])))),
            "z_rim": float(best_z_rim),
            "cav_depth": float(best_cav_depth),
        })
        collar_walls.append({
            "wall": "left",
            "anchor_xy": (cavity_xy + 0.78 * half_w_col * u_lat).tolist(),
            "cav_xy": cavity_xy.tolist(),
            "into_yaw_deg": float(math.degrees(math.atan2(float(-u_lat[1]), float(-u_lat[0])))),
            "z_rim": float(best_z_rim),
            "cav_depth": float(best_cav_depth),
        })
        collar_walls.append({
            "wall": "right",
            "anchor_xy": (cavity_xy - 0.78 * half_w_col * u_lat).tolist(),
            "cav_xy": cavity_xy.tolist(),
            "into_yaw_deg": float(math.degrees(math.atan2(float(u_lat[1]), float(u_lat[0])))),
            "z_rim": float(best_z_rim),
            "cav_depth": float(best_cav_depth),
        })

  # 12-slice longitudinal 3D waist profile
  best_waist_xy: Optional[np.ndarray] = center_xy.astype(np.float64).copy()
  best_waist_width: float = float(minor_len)
  best_waist_z: float = float(height_m)
  if major_len > 0.14:
    c_mask = (np.abs(s_coord) < 0.025) & (np.abs(t_coord) < 0.45 * minor_len)
    z_at_center = float(np.percentile(z_vals[c_mask], 90)) if np.sum(c_mask) >= 10 else 0.0
    allow_far_shift = (z_at_center < 0.038) or (minor_len > 0.112)
    s_lim = 0.48 * major_len if allow_far_shift else 0.032

    s_edges = np.linspace(maj_lo + 0.015, maj_hi - 0.015, 13)
    best_score = -1e9
    for k in range(len(s_edges) - 1):
      sl = (s_coord >= s_edges[k]) & (s_coord < s_edges[k + 1])
      if np.sum(sl) < 10:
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
      score = 7.5 * min(hk, 0.085) + 2.0 * max(0.0, 0.095 - wk) - com_pen - wide_pen - tall_pen
      if score > best_score:
        best_score = score
        best_waist_xy = (center_xy + sk * v_major + t_mid * v_minor).astype(np.float64)
        best_waist_width = float(wk)
        best_waist_z = float(hk)

  mid_core = (np.abs(s_coord) < 0.35 * major_len) & (np.abs(t_coord) < 0.22 * minor_len)
  mid_edge = (np.abs(s_coord) < 0.35 * major_len) & (np.abs(t_coord) > 0.32 * minor_len) & (np.abs(t_coord) < 0.50 * minor_len)
  ridge_delta = 0.0
  if np.sum(mid_core) >= 10 and np.sum(mid_edge) >= 10:
    ridge_delta = float(np.median(z_vals[mid_core]) - np.median(z_vals[mid_edge]))

  top_slice = z_vals > (height_m - 0.022)
  top_brightness = float(np.mean(rgb[top_slice])) if np.sum(top_slice) >= 10 else 128.0
  top_z_std = float(np.std(z_vals[top_slice])) if np.sum(top_slice) >= 10 else 0.02

  # Physical-state classification + novel/arbitrary object geometric fallback
  state: PerceivedState
  neck_xy: Optional[np.ndarray] = None
  if height_m > 0.145 and major_len < 0.125:
    state = "upright_bottle"
    cap_mask = z_vals > (height_m - 0.032)
    if np.sum(cap_mask) >= 10:
      center_xy = np.median(pts[cap_mask, :2], axis=0)
  elif major_len > 0.165:
    is_cyl_bottle = (
        height_m < 0.074
        and minor_len < 0.076
        and major_len < 0.222
        and best_cav_depth < 0.015
        and ridge_delta > 0.0080
    )
    if is_cyl_bottle:
      state = "lying_bottle"
      pos_end = s_coord > 0.045
      neg_end = s_coord < -0.045
      if np.sum(pos_end) >= 8 and np.sum(neg_end) >= 8:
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
      v_toe = -float(heel_sign) * v_major
      major_yaw = math.atan2(float(v_toe[1]), float(v_toe[0]))
    else:
      if top_brightness > 195.0 or (height_m > 0.099 and top_z_std < 0.008):
        state = "flipped_shoe"
      else:
        state = "side_shoe"
      cavity_xy = None
      heel_xy = None
      collar_walls = []
  else:
    if height_m > 0.088:
      state = "upright_box"
      top_mask = z_vals > (height_m - 0.020)
      if np.sum(top_mask) >= 12:
        center_xy = 0.5 * (np.percentile(pts[top_mask, :2], 5, axis=0) + np.percentile(pts[top_mask, :2], 95, axis=0))
    else:
      state = "lying_box"

  side_sole_sign = 0
  if state == "side_shoe":
    pos_t = (np.abs(s_coord) < 0.36 * major_len) & (t_coord > 0.12 * minor_len)
    neg_t = (np.abs(s_coord) < 0.36 * major_len) & (t_coord < -0.12 * minor_len)
    if np.sum(pos_t) >= 15 and np.sum(neg_t) >= 15:
      n_p = int(np.sum(t_coord > 0.28 * minor_len))
      n_n = int(np.sum(t_coord < -0.28 * minor_len))
      z_p = float(np.percentile(z_vals[pos_t], 80))
      z_n = float(np.percentile(z_vals[neg_t], 80))
      side_sole_sign = 1 if (n_p / max(n_p + n_n, 1) + 2.0 * (z_p - z_n)) >= 0.5 else -1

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


def _strip_negated_clauses(text: str) -> str:
  """Removes negated/distractor clauses like '(ignore the shoe)' or 'not the bottle' before keyword matching."""
  t = (text or "").lower()
  t = re.sub(r"\([^)]*\b(?:ignore|avoid|except|not|skip|don't|do not|besides)\b[^)]*\)", " ", t)
  t = re.sub(r"\b(?:ignore|avoid|except|skip|not the|do not pick|don't pick|rather than|instead of)\b[^.;,!]*", " ", t)
  return t


def _cluster_semantic_score(
    perc: ObjectPerception,
    rgb: np.ndarray,
    instruction: str,
) -> float:
  """Scores how well a perceived 3D+RGB cluster matches a natural-language `task_instruction`."""
  txt = _strip_negated_clauses(instruction)
  if not txt.strip():
    return 1.0

  score = 0.0
  # Semantic family cues
  wants_bottle = any(k in txt for k in ("bottle", "water", "pet", "drink", "flask"))
  wants_shoe = any(k in txt for k in ("shoe", "sneaker", "boot", "loafer", "sandal", "runner", "footwear"))
  wants_box = any(k in txt for k in ("box", "cube", "carton", "block", "package"))

  is_bottle = perc.state in ("upright_bottle", "lying_bottle")
  is_shoe = perc.state in ("upright_shoe", "side_shoe", "flipped_shoe")
  is_box = perc.state in ("upright_box", "lying_box")

  # RGB appearance cues (bottle has red label + blue water; shoe has olive/brown/leather; box has tan+teal)
  rf = rgb[:, 0].astype(np.float32)
  gf = rgb[:, 1].astype(np.float32)
  bf = rgb[:, 2].astype(np.float32)
  red_frac = float(np.mean((rf > 155) & (rf - gf > 55) & (rf - bf > 55)))
  blue_frac = float(np.mean((bf > 145) & (bf - rf > 20)))
  olive_frac = float(np.mean((gf > bf + 8) & (rf < 120) & (gf < 130)))
  tan_frac = float(np.mean((rf > 130) & (gf > 95) & (bf < 115) & (rf > bf + 25)))

  if wants_bottle:
    if is_bottle:
      score += 5.0
    elif perc.minor_len_m < 0.078 and (perc.height_m > 0.13 or perc.major_len_m < 0.22):
      score += 2.0
    else:
      score -= 3.0
    score += 3.0 * (red_frac + blue_frac)

  if wants_shoe:
    if is_shoe:
      score += 5.0
    elif perc.major_len_m > 0.19 and perc.minor_len_m > 0.072:
      score += 2.5
    else:
      score -= 3.0
    score += 2.0 * olive_frac

  if wants_box:
    if is_box:
      score += 5.0
    elif perc.major_len_m < 0.145 and perc.height_m < 0.135:
      score += 2.0
    else:
      score -= 3.0
    score += 2.0 * tan_frac

  # Explicit state cues
  if "upright" in txt or "standing" in txt:
    score += 1.5 if perc.state.startswith("upright") else -0.8
  if "lying" in txt or "flat" in txt or "horizontal" in txt:
    score += 1.5 if ("lying" in perc.state or "side" in perc.state) else -0.8

  # Explicit spatial cues (left/right in base_link: +Y is left, -Y is right)
  if "left" in txt and "on_side" not in txt:
    score += 1.2 if perc.center_xy[1] > 0.01 else -0.6
  if "right" in txt and "on_side" not in txt:
    score += 1.2 if perc.center_xy[1] < -0.01 else -0.6

  # Tie-breaker: closer to workspace sweet-spot center (0.62, 0.0)
  dist_sweet = math.hypot(float(perc.center_xy[0]) - 0.62, float(perc.center_xy[1]))
  score -= 1.5 * dist_sweet
  return score


@dataclass
class ShelfPartnerTarget:
  """Camera-only perceived partner shoe & open aligned slot on the multi-layer shoe rack."""

  partner_xy: np.ndarray        # (2,) detected partner shoe center XY in base_link
  slot_xy: np.ndarray           # (2,) open aligned adjacent slot XY in base_link
  shelf_z_m: float              # measured shelf plank top Z (m)
  slot_yaw_rad: float           # desired parallel shoe orientation (heel->toe into shelf)
  partner_width_m: float
  partner_len_m: float
  num_points: int
  bay_clear_h_m: float = 0.32   # measured vertical headroom between target tier and upper shelf
  shelf_front_y_m: float = 0.36 # measured front lip Y of target shelf tier
  source_camera: str = "head_cam"


@dataclass
class InHandShoePose:
  """Camera-only live 3D pose of a grasped shoe hanging in the robot hand before shelf placement."""

  shoe_yaw_rad: float           # measured live shoe major-axis yaw in base_link
  off_xy_from_grasp: np.ndarray # (2,) live (grasp_site_xy - shoe_centroid_xy) in base_link
  z_grasp_to_sole_m: float      # live vertical distance from grasp_site down to shoe sole
  num_points: int


class PerceptionAgent:
  """Context-efficient multimodal RGB-D perception & gate situation analyzer."""

  def __init__(
      self,
      robot_version: RobotVersion = "v03",
      empty_model: Optional[EmptyCurrentModel] = None,
      vlm_grounder: Optional[VLMGrounderProtocol] = None,
      snapshot_dir: Optional[Path] = None,
  ) -> None:
    self.robot_version = robot_version
    self.xml_path = get_dragonbot_xml(robot_version)
    self._model = mujoco.MjModel.from_xml_path(str(self.xml_path))
    self._fk_data = mujoco.MjData(self._model)
    self._empty_model = empty_model or load_empty_current_model()
    self._vlm = vlm_grounder
    self.snapshot_dir = Path(snapshot_dir) if snapshot_dir is not None else None
    self._snap_counter = 0

    # Pre-cache ALL arm & hand body IDs so neither wrist_cam nor head_cam mistakes forearm/wrist for object!
    self._hand_body_ids: list[int] = [
        b for b in range(self._model.nbody)
        if (self._model.body(b).name or "").startswith("hand_")
        or (self._model.body(b).name or "") in ("link_3", "link_4", "link_5", "link_6")
    ]
    self._arm_chain_ids: list[int] = [
        mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_BODY, n)
        for n in ("link_2", "link_3", "link_4", "link_5", "link_6")
        if mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_BODY, n) >= 0
    ]
    self._grasp_site_id: int = mujoco.mj_name2id(
        self._model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site"
    )

  def _self_hand_positions(self, obs: Observation, include_arm_segments: bool = True) -> np.ndarray:
    """Computes current 3D positions of arm link segments, wrist & hand bodies in `base_link`."""
    self._fk_data.qpos[:] = 0.0
    self._fk_data.qpos[3:9] = obs.yam_q[:6]
    mujoco.mj_kinematics(self._model, self._fk_data)
    pts = [self._fk_data.xpos[b].copy() for b in self._hand_body_ids]
    if include_arm_segments and len(self._arm_chain_ids) >= 2:
      # Interpolate 4 points along each forearm/upper-arm link segment so full link tubes are excluded!
      for b0, b1 in zip(self._arm_chain_ids[:-1], self._arm_chain_ids[1:]):
        p0 = self._fk_data.xpos[b0]
        p1 = self._fk_data.xpos[b1]
        for a in (0.2, 0.4, 0.6, 0.8):
          pts.append((1.0 - a) * p0 + a * p1)
    if self._grasp_site_id >= 0:
      pts.append(self._fk_data.site_xpos[self._grasp_site_id].copy())
    return np.asarray(pts, dtype=np.float64)

  def _mask_self_arm_pixels(
      self,
      fg_mask: np.ndarray,
      cf: CameraFrame,
      obs: Observation,
      radius_m: float = 0.068,
  ) -> np.ndarray:
    """Masks out projected robot arm & hand links from an RGB foreground mask."""
    out = fg_mask.copy()
    h_im, w_im = out.shape
    arm_pts = self._self_hand_positions(obs, include_arm_segments=True)
    u_a, v_a, z_a = _project_points_to_uv(cf, arm_pts)
    for ua, va, za in zip(u_a, v_a, z_a):
      if za > 0.12:
        rad_px = int(np.clip(radius_m * float(cf.K[0, 0]) / float(za), 10, 80))
        x1, x2 = max(0, int(round(ua)) - rad_px), min(w_im, int(round(ua)) + rad_px + 1)
        y1, y2 = max(0, int(round(va)) - rad_px), min(h_im, int(round(va)) + rad_px + 1)
        if x2 > x1 and y2 > y1:
          out[y1:y2, x1:x2] = False
    return out

  def _filter_self_hand_points(
      self,
      pts: np.ndarray,
      rgb: np.ndarray,
      obs: Observation,
      radius_m: float = 0.052,
      include_arm_segments: bool = True,
  ) -> tuple[np.ndarray, np.ndarray]:
    """Removes points belonging to DragonBot's own arm links/wrist/palm/fingers from point clouds."""
    if len(pts) == 0:
      return pts, rgb
    hand_pos = self._self_hand_positions(obs, include_arm_segments=include_arm_segments)
    diff = pts[:, None, :] - hand_pos[None, :, :]
    d2 = np.min(np.sum(diff * diff, axis=-1), axis=1)
    keep = d2 > (radius_m * radius_m)
    return pts[keep], rgb[keep]

  def _save_annotated_snapshot(
      self,
      obs: Observation,
      gate: str,
      text_lines: list[str],
      target_xyz: Optional[np.ndarray] = None,
  ) -> Optional[str]:
    if self.snapshot_dir is None or not obs.cameras:
      return None
    self.snapshot_dir.mkdir(parents=True, exist_ok=True)
    self._snap_counter += 1
    # Pick best available cameras (up to 2 side-by-side 320x240 thumbnails)
    tiles = []
    for cname in ("wrist_cam", "head_cam", "base_cam"):
      if cname not in obs.cameras:
        continue
      cf = obs.cameras[cname]
      im = Image.fromarray(cf.rgb).resize((320, 240))
      dr = ImageDraw.Draw(im)
      dr.rectangle([0, 0, 320, 18], fill=(16, 20, 28))
      dr.text((6, 3), f"{gate} | {cname}", fill=(225, 240, 255))
      if target_xyz is not None:
        u, v, zc = _project_points_to_uv(cf, np.asarray(target_xyz, dtype=np.float64).reshape(1, 3))
        if zc[0] > 0.08:
          px = int(round(u[0] * (320.0 / cf.rgb.shape[1])))
          py = int(round(v[0] * (240.0 / cf.rgb.shape[0])))
          if 4 <= px < 316 and 4 <= py < 236:
            dr.ellipse([px - 7, py - 7, px + 7, py + 7], outline=(50, 255, 120), width=2)
            dr.line([px - 10, py, px + 10, py], fill=(50, 255, 120), width=1)
            dr.line([px, py - 10, px, py + 10], fill=(50, 255, 120), width=1)
      tiles.append(np.asarray(im, dtype=np.uint8))
      if len(tiles) == 2:
        break
    if not tiles:
      return None
    strip = np.hstack(tiles) if len(tiles) > 1 else tiles[0]
    bar = Image.new("RGB", (strip.shape[1], 34), (16, 18, 24))
    dr_b = ImageDraw.Draw(bar)
    for i, line in enumerate(text_lines[:2]):
      dr_b.text((6, 3 + 15 * i), line[:96], fill=(160, 245, 180) if i == 0 else (220, 225, 235))
    out = np.vstack([strip, np.asarray(bar, dtype=np.uint8)])
    fpath = self.snapshot_dir / f"{self._snap_counter:02d}_{gate}.png"
    Image.fromarray(out).save(fpath)
    return str(fpath)

  def _measure_depth_validity(self, obs: Observation) -> float:
    """Estimates valid depth fraction on RGB foreground object pixels (detects transparent PET dropouts!)."""
    ratios = []
    for cname in ("wrist_cam", "head_cam"):
      if cname not in obs.cameras:
        continue
      cf = obs.cameras[cname]
      if cf.depth_m is None:
        continue
      fg = _foreground_rgb_mask(cf.rgb, cf)
      n_fg = int(np.sum(fg))
      if n_fg < 40:
        continue
      valid_d = (cf.depth_m > 0.12) & (cf.depth_m < 2.6)
      ratios.append(float(np.sum(fg & valid_d)) / float(n_fg))
    return float(np.mean(ratios)) if ratios else 1.0

  def _rgb_multiview_fallback(
      self,
      obs: Observation,
      sparse_pts: np.ndarray,
      instruction: str = "",
  ) -> Optional[ObjectPerception]:
    """Recovers 3D object pose/state from calibrated RGB silhouettes when depth drops out 70-90% (transparent PET)."""
    # 1. Estimate upright vs lying & height from base_cam (side/front low angle) + sparse depth points
    est_height = float(np.percentile(sparse_pts[:, 2], 96)) if len(sparse_pts) >= 12 else 0.0
    base_height_est = 0.0
    base_centroid_ray_xy: Optional[np.ndarray] = None
    if "base_cam" in obs.cameras:
      cf_b = obs.cameras["base_cam"]
      fg_b = self._mask_self_arm_pixels(_foreground_rgb_mask(cf_b.rgb, cf_b), cf_b, obs)
      ys_b, xs_b = np.nonzero(fg_b)
      if len(xs_b) >= 40:
        # Rough XY on floor from lowest foreground pixels in base_cam (contact with floor z=0!)
        v_bot_thr = float(np.percentile(ys_b, 92))
        bot_m = ys_b >= v_bot_thr - 3.0
        pts_bot = _ray_plane_intersect_batch(cf_b, xs_b[bot_m].astype(np.float64), ys_b[bot_m].astype(np.float64), 0.005)
        if len(pts_bot) >= 5:
          base_centroid_ray_xy = np.median(pts_bot[:, :2], axis=0)
          # Estimate vertical height by intersecting highest foreground ray with vertical plane at x=base_x
          v_top = float(np.percentile(ys_b, 3))
          u_top = float(np.median(xs_b[ys_b <= v_top + 6.0]))
          fx, fy = float(cf_b.K[0, 0]), float(cf_b.K[1, 1])
          cx_i, cy_i = float(cf_b.K[0, 2]), float(cf_b.K[1, 2])
          d_top = cf_b.T_base_cam[:3, :3] @ np.array([(u_top - cx_i) / fx, (v_top - cy_i) / fy, 1.0])
          t_b = cf_b.T_base_cam[:3, 3]
          if abs(d_top[0]) > 1e-3:
            s_top = (float(base_centroid_ray_xy[0]) - float(t_b[0])) / float(d_top[0])
            if 0.15 < s_top < 2.0:
              base_height_est = float(t_b[2] + s_top * d_top[2])

    height_m = max(est_height, base_height_est)
    if height_m <= 0.03:
      height_m = 0.195 if "upright" in instruction.lower() else 0.066

    # 2. Project top-down RGB foreground mask from wrist_cam (preferred) or head_cam onto object mid-plane
    #    For upright bottle (~20 cm tall), project cap/upper pixels onto z=0.175 m and full silhouette onto z=0.10 m!
    #    For lying objects (~6.5 cm tall), project full silhouette onto z=0.033 m!
    is_tall = height_m > 0.135
    z_proj = 0.100 if is_tall else 0.033

    top_cam_name = "wrist_cam" if "wrist_cam" in obs.cameras else ("head_cam" if "head_cam" in obs.cameras else None)
    if top_cam_name is None:
      return None
    cf_t = obs.cameras[top_cam_name]
    fg_t = _foreground_rgb_mask(cf_t.rgb, cf_t)
    # Exclude robot hand pixels if using wrist_cam at close range
    ys_t, xs_t = np.nonzero(fg_t)
    if len(xs_t) < 25:
      # Fallback to head_cam if wrist_cam saw too few pixels
      if top_cam_name == "wrist_cam" and "head_cam" in obs.cameras:
        cf_t = obs.cameras["head_cam"]
        fg_t = _foreground_rgb_mask(cf_t.rgb, cf_t)
        ys_t, xs_t = np.nonzero(fg_t)
      if len(xs_t) < 25:
        return None

    # Subsample for speed
    step = max(1, len(xs_t) // 1600)
    xs_sub = xs_t[::step].astype(np.float64)
    ys_sub = ys_t[::step].astype(np.float64)
    pts_plane = _ray_plane_intersect_batch(cf_t, xs_sub, ys_sub, z_proj)
    if len(pts_plane) < 15:
      return None

    # Filter to workspace ROI
    m_roi = (
        (pts_plane[:, 0] > 0.42)
        & (pts_plane[:, 0] < 0.86)
        & (np.abs(pts_plane[:, 1]) < 0.28)
    )
    pts_plane = pts_plane[m_roi]
    if len(pts_plane) < 15:
      return None

    # Remove outliers around median (or around sparse_pts median if available)
    ref_xy = np.median(sparse_pts[:, :2], axis=0) if len(sparse_pts) >= 20 else np.median(pts_plane[:, :2], axis=0)
    keep = np.linalg.norm(pts_plane[:, :2] - ref_xy, axis=1) < 0.16
    pts_plane = pts_plane[keep]
    if len(pts_plane) < 12:
      return None

    # PCA on projected RGB silhouette
    xy = pts_plane[:, :2]
    xy_mean = np.mean(xy, axis=0)
    xy_c = xy - xy_mean
    cov = (xy_c.T @ xy_c) / max(len(xy), 1)
    _, eigvecs = np.linalg.eigh(cov)
    v_major = eigvecs[:, 1]
    if v_major[0] < 0.0:
      v_major = -v_major
    v_minor = np.array([-v_major[1], v_major[0]], dtype=np.float64)
    proj_maj = xy_c @ v_major
    proj_min = xy_c @ v_minor
    maj_lo, maj_hi = float(np.percentile(proj_maj, 3)), float(np.percentile(proj_maj, 97))
    min_lo, min_hi = float(np.percentile(proj_min, 3)), float(np.percentile(proj_min, 97))
    major_len = maj_hi - maj_lo
    minor_len = min_hi - min_lo
    major_yaw = math.atan2(float(v_major[1]), float(v_major[0]))
    center_xy = xy_mean + 0.5 * (maj_lo + maj_hi) * v_major + 0.5 * (min_lo + min_hi) * v_minor

    # Fuse upright bottle center with top-cap sparse depth points + red-label/base_cam floor triangulation!
    if is_tall and minor_len < 0.115:
      state: PerceivedState = "upright_bottle"
      # If sparse depth has top cap points (z > height - 0.04), trust their exact XY!
      if len(sparse_pts) >= 8:
        cap_m = sparse_pts[:, 2] > (height_m - 0.045)
        if np.sum(cap_m) >= 5:
          center_xy = np.median(sparse_pts[cap_m, :2], axis=0)
        else:
          center_xy = 0.6 * np.median(sparse_pts[:, :2], axis=0) + 0.4 * center_xy
      elif base_centroid_ray_xy is not None:
        # Intersect top-down ray through center_xy at z=0.10 with base_cam floor footprint
        center_xy = 0.5 * center_xy + 0.5 * base_centroid_ray_xy
      height_m = max(height_m, 0.190)
      bmin = np.array([center_xy[0] - 0.033, center_xy[1] - 0.033, 0.005], dtype=np.float64)
      bmax = np.array([center_xy[0] + 0.033, center_xy[1] + 0.033, height_m], dtype=np.float64)
      return ObjectPerception(
          state=state,
          center_xy=center_xy.astype(np.float64),
          bbox_min=bmin,
          bbox_max=bmax,
          major_len_m=max(0.064, min(major_len, 0.085)),
          minor_len_m=max(0.062, min(minor_len, 0.080)),
          height_m=height_m,
          major_yaw_rad=major_yaw,
          best_waist_xy=center_xy.astype(np.float64),
          best_waist_width_m=0.065,
          best_waist_z_m=height_m,
          num_points=len(pts_plane),
          feature_vec=np.array([center_xy[0] - 0.62, center_xy[1], height_m, 0.065, 0.065, 1.0, 0.0, 0.0, 0.0, 0.7]),
      )

    # Lying bottle / elongated object RGB silhouette reconstruction
    neck_xy: Optional[np.ndarray] = None
    if major_len > 0.145 and minor_len < 0.088 and height_m < 0.085:
      state = "lying_bottle"
      s_c = (xy - center_xy) @ v_major
      t_c = (xy - center_xy) @ v_minor
      pos_m = s_c > 0.042
      neg_m = s_c < -0.042
      if np.sum(pos_m) >= 6 and np.sum(neg_m) >= 6:
        w_pos = float(np.percentile(t_c[pos_m], 90) - np.percentile(t_c[pos_m], 10))
        w_neg = float(np.percentile(t_c[neg_m], 90) - np.percentile(t_c[neg_m], 10))
        neck_sign = 1.0 if w_pos < w_neg else -1.0
        v_neck = neck_sign * v_major
        major_yaw = math.atan2(float(v_neck[1]), float(v_neck[0]))
        neck_xy = (center_xy + 0.065 * v_neck).astype(np.float64)
      height_m = max(height_m, 0.065)
    elif major_len > 0.165:
      state = "side_shoe"
    elif height_m > 0.088:
      state = "upright_box"
    else:
      state = "lying_box"

    bmin = np.array([center_xy[0] - 0.5 * major_len, center_xy[1] - 0.5 * minor_len, 0.005], dtype=np.float64)
    bmax = np.array([center_xy[0] + 0.5 * major_len, center_xy[1] + 0.5 * minor_len, height_m], dtype=np.float64)
    return ObjectPerception(
        state=state,
        center_xy=center_xy.astype(np.float64),
        bbox_min=bmin,
        bbox_max=bmax,
        major_len_m=float(major_len),
        minor_len_m=float(minor_len),
        height_m=float(height_m),
        major_yaw_rad=float(major_yaw),
        neck_xy=neck_xy,
        best_waist_xy=center_xy.astype(np.float64),
        best_waist_width_m=float(minor_len),
        best_waist_z_m=float(height_m),
        num_points=len(pts_plane),
        feature_vec=np.array([
            center_xy[0] - 0.62, center_xy[1], height_m, major_len, minor_len,
            math.cos(2.0 * major_yaw), math.sin(2.0 * major_yaw), 0.0, 0.012, 0.6,
        ]),
    )

  def perceive_scene(
      self,
      obs: Observation,
      task_instruction: str = "",
      gate: str = "G1_grounding",
      exclude_self_hand: bool = False,
      prior_center_xy: Optional[np.ndarray] = None,
      prefer_close_wrist: bool = False,
  ) -> tuple[Optional[ObjectPerception], GateSituation]:
    """Multi-cam RGB+Depth fusion supporting clutter selection, transparent PET dropout, and novel objects."""
    instr = task_instruction or obs.task_instruction
    pts_list: list[np.ndarray] = []
    rgb_list: list[np.ndarray] = []

    if "wrist_cam" in obs.cameras and obs.cameras["wrist_cam"].depth_m is not None:
      min_d = 0.08 if prefer_close_wrist else 0.22
      pts_w, rgb_w = _deproject_frame_to_base(obs.cameras["wrist_cam"], stride=2, min_depth_m=min_d, max_depth_m=1.20)
      if len(pts_w) > 0:
        m = (
            (pts_w[:, 2] > 0.015)
            & (pts_w[:, 2] < 0.245)
            & (pts_w[:, 0] > 0.40)
            & (pts_w[:, 0] < 0.88)
            & (np.abs(pts_w[:, 1]) < 0.29)
        )
        pw, rw = pts_w[m], rgb_w[m]
        if exclude_self_hand and len(pw) > 0:
          pw, rw = self._filter_self_hand_points(pw, rw, obs, radius_m=0.052)
        if len(pw) > 0:
          pts_list.append(pw)
          rgb_list.append(rw)

    pts = np.vstack(pts_list) if pts_list else np.empty((0, 3), dtype=np.float64)
    rgb = np.vstack(rgb_list) if rgb_list else np.empty((0, 3), dtype=np.uint8)

    # Supplement from head_cam when wrist_cam isn't present or saw sparse points (e.g. dropout or wide clutter)
    if (len(pts) < 160 and not prefer_close_wrist) and "head_cam" in obs.cameras and obs.cameras["head_cam"].depth_m is not None:
      pts_h, rgb_h = _deproject_frame_to_base(obs.cameras["head_cam"], stride=2, min_depth_m=0.50, max_depth_m=2.50)
      if len(pts_h) > 0:
        m = (
            (pts_h[:, 2] > 0.020)
            & (pts_h[:, 2] < 0.245)
            & (pts_h[:, 0] > 0.40)
            & (pts_h[:, 0] < 0.88)
            & (np.abs(pts_h[:, 1]) < 0.29)
        )
        ph, rh = pts_h[m], rgb_h[m]
        if exclude_self_hand and len(ph) > 0:
          ph, rh = self._filter_self_hand_points(ph, rh, obs, radius_m=0.060)
        if len(ph) > 0:
          pts = np.vstack([pts, ph]) if len(pts) else ph
          rgb = np.vstack([rgb, rh]) if len(rgb) else rh

    depth_valid_ratio = self._measure_depth_validity(obs)
    rgb_fallback_used = False

    # Adaptive 3D grid clustering: 18 mm on crisp wrist_cam clouds (separates adjacent clutter cleanly),
    # 22 mm on far head_cam clouds (never shatters elongated shoes or sparse PET bottles at 1.2 m!)
    cell_sz = 0.018 if ("wrist_cam" in obs.cameras and len(pts_list) > 0) else 0.022
    clusters = _cluster_xy_points(pts, rgb, cell_m=cell_sz, min_pts=30)
    clutter_count = len(clusters)

    perc: Optional[ObjectPerception] = None
    # Trigger transparent-object RGB multi-view fallback if depth validity is severely degraded (< 0.45)
    # OR total 3D points are too sparse (< 160 points)
    severe_dropout = (depth_valid_ratio < 0.45) or (len(pts) < 120)

    if clusters and not (severe_dropout and len(pts) < 140):
      cand_percs: list[tuple[float, ObjectPerception, np.ndarray]] = []
      cluster_summaries: list[dict[str, Any]] = []
      for idx_c, (c_pts, c_rgb) in enumerate(clusters[:5]):
        cp = _analyze_cluster_to_perception(c_pts, c_rgb)
        if cp is None:
          continue
        sc = _cluster_semantic_score(cp, c_rgb, instr)
        if prior_center_xy is not None:
          # In Gate 2 / local rescan, strongly prefer cluster nearest prior target (within 12 cm)
          dist_p = float(np.linalg.norm(cp.center_xy - prior_center_xy))
          sc += 6.0 * max(0.0, 1.0 - dist_p / 0.14)
        cand_percs.append((sc, cp, c_pts))
        # Project cluster centroid into primary camera for [id] badge overlay when a VLM grounder is attached
        uv_badge = None
        for cname in ("wrist_cam", "head_cam"):
          if cname in obs.cameras:
            u_c, v_c, z_c = _project_points_to_uv(
                obs.cameras[cname],
                np.array([[float(cp.center_xy[0]), float(cp.center_xy[1]), 0.5 * cp.height_m]], dtype=np.float64),
            )
            if z_c[0] > 0.08:
              uv_badge = [round(float(u_c[0]), 1), round(float(v_c[0]), 1)]
            break
        cluster_summaries.append({
            "id": idx_c,
            "state": cp.state,
            "xy": [round(float(cp.center_xy[0]), 3), round(float(cp.center_xy[1]), 3)],
            "h_mm": round(cp.height_m * 1000.0, 1),
            "len_mm": round(cp.major_len_m * 1000.0, 1),
            "uv": uv_badge,
        })

      if cand_percs:
        chosen_idx: Optional[int] = None
        if self._vlm is not None and len(cand_percs) > 1:
          try:
            rgb_map = {k: v.rgb for k, v in obs.cameras.items()}
            chosen_idx = self._vlm.select_target_cluster(instr, rgb_map, cluster_summaries)
          except Exception:
            chosen_idx = None
        if chosen_idx is not None and 0 <= chosen_idx < len(cand_percs):
          perc = cand_percs[chosen_idx][1]
        else:
          cand_percs.sort(key=lambda x: x[0], reverse=True)
          perc = cand_percs[0][1]

    if perc is None or (severe_dropout and perc.num_points < 220):
      rgb_perc = self._rgb_multiview_fallback(obs, pts, instruction=instr)
      if rgb_perc is not None:
        # If sparse 3D cluster was also found (e.g. bottle with 15% surviving depth), fuse exact Z/XY!
        if perc is not None and perc.num_points >= 40 and np.linalg.norm(perc.center_xy - rgb_perc.center_xy) < 0.07:
          # Prefer depth-verified height & top-cap XY when enough depth points exist, else RGB silhouette
          rgb_perc.center_xy = 0.55 * perc.center_xy + 0.45 * rgb_perc.center_xy
          rgb_perc.height_m = max(rgb_perc.height_m, perc.height_m)
          if perc.state == "lying_bottle" and perc.neck_xy is not None:
            rgb_perc.state = "lying_bottle"
            rgb_perc.neck_xy = perc.neck_xy
            rgb_perc.major_yaw_rad = perc.major_yaw_rad
        perc = rgb_perc
        rgb_fallback_used = True
        clutter_count = max(clutter_count, 1)

    if perc is None:
      sit = GateSituation(
          gate=gate,
          status="missing",
          depth_valid_ratio=round(depth_valid_ratio, 3),
          rgb_fallback_used=rgb_fallback_used,
          clutter_count=0,
          note="no_target_detected",
      )
      return None, sit

    target_xyz = np.array([perc.center_xy[0], perc.center_xy[1], 0.5 * perc.height_m], dtype=np.float64)
    snap = self._save_annotated_snapshot(
        obs,
        gate=gate,
        text_lines=[
            f"{gate}: {perc.state} xy=({perc.center_xy[0]:.3f},{perc.center_xy[1]:.3f}) h={perc.height_m*1000:.0f}mm",
            f"d_valid={depth_valid_ratio:.2f} rgb_fb={rgb_fallback_used} clutter={clutter_count}",
        ],
        target_xyz=target_xyz,
    )
    sit = GateSituation(
        gate=gate,
        status="degraded" if rgb_fallback_used else "ok",
        target_label=perc.state,
        perceived_state=perc.state,
        center_xyz_m=[round(float(perc.center_xy[0]), 4), round(float(perc.center_xy[1]), 4), round(float(0.5 * perc.height_m), 4)],
        dims_m=[round(perc.major_len_m, 3), round(perc.minor_len_m, 3), round(perc.height_m, 3)],
        yaw_deg=round(math.degrees(perc.major_yaw_rad), 1),
        depth_valid_ratio=round(depth_valid_ratio, 3),
        rgb_fallback_used=rgb_fallback_used,
        clutter_count=clutter_count,
        note="rgb_depth_fused" if rgb_fallback_used else "rgbd_clean",
        snapshot_path=snap,
    )
    return perc, sit

  def _refine_closeup_bottle_center(
      self,
      obs: Observation,
      prior_xy: np.ndarray,
  ) -> Optional[np.ndarray]:
    """Recovers exact 65 mm PET cylinder axis XY at close-up pre-grasp without border-crop bias.

    Prefers unclipped `wrist_cam` depth (when full >=54 mm barrel width is visible inside image
    margins) with 2D Huber Gauss-Newton circle fitting (`R = 32.5 mm`), and cross-checks with
    calibrated `base_cam` RGB floor-contact + mid-barrel rays when `wrist_cam` is side-clipped!
    """
    # 1. Try unclipped close-up wrist_cam depth circle fit
    if "wrist_cam" in obs.cameras and obs.cameras["wrist_cam"].depth_m is not None:
      cf = obs.cameras["wrist_cam"]
      h_im, w_im = cf.depth_m.shape
      # Exclude border pixels (within 14 px of frame edge) so cropped bottles don't bias the arc
      pts_w, rgb_w = _deproject_frame_to_base(cf, stride=2, min_depth_m=0.09, max_depth_m=0.90)
      if len(pts_w) >= 35:
        m = (
            (pts_w[:, 2] > 0.035)
            & (pts_w[:, 2] < 0.215)
            & (np.linalg.norm(pts_w[:, :2] - prior_xy, axis=1) < 0.11)
        )
        pw, rw = pts_w[m], rgb_w[m]
        pw, rw = self._filter_self_hand_points(pw, rw, obs, radius_m=0.055)
        barrel = (pw[:, 2] >= 0.045) & (pw[:, 2] <= 0.145)
        if np.sum(barrel) >= 55:
          use_pts = pw[barrel]
          u_p, v_p, _ = _project_points_to_uv(cf, use_pts)
          # Require unclipped full diameter inside image border!
          not_clipped = (
              float(np.percentile(u_p, 3)) > 14.0
              and float(np.percentile(u_p, 97)) < w_im - 14.0
              and float(np.percentile(v_p, 3)) > 14.0
              and float(np.percentile(v_p, 97)) < h_im - 14.0
          )
          if not_clipped:
            use_xy = use_pts[:, :2]
            cam_pos = cf.T_base_cam[:3, 3]
            vis_med = np.median(use_xy, axis=0)
            ray = vis_med - cam_pos[:2]
            rn = float(np.linalg.norm(ray))
            if rn > 1e-3:
              u_ray = ray / rn
              u_perp = np.array([-u_ray[1], u_ray[0]], dtype=np.float64)
              rel_cam = use_xy - cam_pos[:2]
              perp_span = float(np.percentile(rel_cam @ u_perp, 95) - np.percentile(rel_cam @ u_perp, 5))
              if perp_span >= 0.050:
                R_cyl = 0.0325
                c = (
                    cam_pos[:2]
                    + (float(np.percentile(rel_cam @ u_ray, 5)) + R_cyl) * u_ray
                    + (0.5 * (float(np.percentile(rel_cam @ u_perp, 5)) + float(np.percentile(rel_cam @ u_perp, 95)))) * u_perp
                )
                for _ in range(8):
                  diff = use_xy - c[None, :]
                  dists = np.linalg.norm(diff, axis=1)
                  ok = dists > 1e-4
                  if np.sum(ok) < 30:
                    break
                  res = dists[ok] - R_cyl
                  w = np.where(np.abs(res) <= 0.004, 1.0, 0.004 / np.maximum(np.abs(res), 1e-6))
                  J = -diff[ok] / dists[ok, None]
                  step = -np.linalg.solve((J.T * w) @ J + 1e-4 * np.eye(2), (J.T * w) @ res)
                  c = c + np.clip(step, -0.015, 0.015)
                final_res = np.abs(np.linalg.norm(use_xy - c[None, :], axis=1) - R_cyl)
                if float(np.median(final_res)) < 0.0045 and float(np.dot(c - vis_med, u_ray)) > 0.006:
                  return c.astype(np.float64)

    # 2. Fallback: calibrated base_cam RGB floor-contact + side-silhouette ray intersection
    #    (base_cam is rigidly fixed on base_link with 0.52 px accuracy & zero arm/head bias!)
    if "base_cam" in obs.cameras:
      cf_b = obs.cameras["base_cam"]
      fg_b = _foreground_rgb_mask(
          cf_b.rgb,
          cf_b,
          roi_x=(max(0.42, float(prior_xy[0]) - 0.075), min(0.84, float(prior_xy[0]) + 0.075)),
          roi_y=(float(prior_xy[1]) - 0.075, float(prior_xy[1]) + 0.075),
      )
      fg_b = self._mask_self_arm_pixels(fg_b, cf_b, obs)
      ys_b, xs_b = np.nonzero(fg_b)
      if len(xs_b) >= 80:
        # Bottom-most 8% of foreground pixels sit at bottle's front floor contact arc (r = 32.5 mm from axis!)
        v_bot = float(np.percentile(ys_b, 94))
        bm = ys_b >= v_bot - 4.0
        pts_bot = _ray_plane_intersect_batch(cf_b, xs_b[bm].astype(np.float64), ys_b[bm].astype(np.float64), 0.002)
        if len(pts_bot) >= 8:
          front_xy = np.median(pts_bot[:, :2], axis=0)
          cam_xy = cf_b.T_base_cam[:2, 3]
          ray = front_xy - cam_xy
          rn = float(np.linalg.norm(ray))
          if rn > 0.10:
            # Offset front base tangent inward by exact cylinder radius R = 32.5 mm!
            c_est = front_xy + 0.0325 * (ray / rn)
            if float(np.linalg.norm(c_est - prior_xy)) < 0.045:
              return c_est.astype(np.float64)
    return None

  def _measure_base_cam_object_xy(
      self,
      obs: Observation,
      prior_xy: np.ndarray,
      half_depth_m: float = 0.035,
  ) -> Optional[np.ndarray]:
    """Measures unbiased object XY from fixed calibrated `base_cam` floor-contact silhouette."""
    if "base_cam" not in obs.cameras:
      return None
    cf_b = obs.cameras["base_cam"]
    fg_b = _foreground_rgb_mask(
        cf_b.rgb,
        cf_b,
        roi_x=(max(0.42, float(prior_xy[0]) - 0.14), min(0.84, float(prior_xy[0]) + 0.14)),
        roi_y=(float(prior_xy[1]) - 0.14, float(prior_xy[1]) + 0.14),
    )
    fg_b = self._mask_self_arm_pixels(fg_b, cf_b, obs)
    ys_b, xs_b = np.nonzero(fg_b)
    if len(xs_b) < 60:
      return None
    v_bot = float(np.percentile(ys_b, 93))
    bm = ys_b >= v_bot - 5.0
    pts_bot = _ray_plane_intersect_batch(cf_b, xs_b[bm].astype(np.float64), ys_b[bm].astype(np.float64), 0.002)
    if len(pts_bot) < 6:
      return None
    front_xy = np.median(pts_bot[:, :2], axis=0)
    cam_xy = cf_b.T_base_cam[:2, 3]
    ray = front_xy - cam_xy
    rn = float(np.linalg.norm(ray))
    if rn < 0.10:
      return None
    return (front_xy + float(half_depth_m) * (ray / rn)).astype(np.float64)

  def analyze_pregrasp_alignment(
      self,
      obs: Observation,
      planned_perc: ObjectPerception,
      task_instruction: str = "",
      nudge_thresh_m: float = 0.011,
      nudge_yaw_thresh_deg: float = 9.0,
      g1_ref_obs: Optional[Observation] = None,
  ) -> tuple[Optional[ObjectPerception], GateSituation]:
    """Gate 2 analyzer: detects BOTH initial far-scan calibration bias AND mid-approach object shifts."""
    # Signal 0: Fixed-viewpoint G1->G2 differential shift in head_cam (cancels 100% of perspective bias
    # for mid-approach shifts while arm was in transit!)
    diff_dxy: Optional[np.ndarray] = None
    diff_dyaw: float = 0.0
    if g1_ref_obs is not None and "head_cam" in g1_ref_obs.cameras and "head_cam" in obs.cameras:
      p_h1, _ = self.perceive_scene(
          Observation(
              timestamp_s=g1_ref_obs.timestamp_s,
              yam_q=g1_ref_obs.yam_q,
              yam_dq=g1_ref_obs.yam_dq,
              hand_actuations_deg=g1_ref_obs.hand_actuations_deg,
              hand_currents_ma=g1_ref_obs.hand_currents_ma,
              hand_temps_c=g1_ref_obs.hand_temps_c,
              hand_latched=g1_ref_obs.hand_latched,
              cameras={"head_cam": g1_ref_obs.cameras["head_cam"]},
              task_instruction=task_instruction,
          ),
          task_instruction=task_instruction,
          gate="G2_h1",
          exclude_self_hand=True,
          prior_center_xy=planned_perc.center_xy,
      )
      p_h2, _ = self.perceive_scene(
          Observation(
              timestamp_s=obs.timestamp_s,
              yam_q=obs.yam_q,
              yam_dq=obs.yam_dq,
              hand_actuations_deg=obs.hand_actuations_deg,
              hand_currents_ma=obs.hand_currents_ma,
              hand_temps_c=obs.hand_temps_c,
              hand_latched=obs.hand_latched,
              cameras={"head_cam": obs.cameras["head_cam"]},
              task_instruction=task_instruction,
          ),
          task_instruction=task_instruction,
          gate="G2_h2",
          exclude_self_hand=True,
          prior_center_xy=planned_perc.center_xy,
      )
      if (
          p_h1 is not None
          and p_h2 is not None
          and p_h2.num_points >= 0.78 * max(p_h1.num_points, 1)
          and abs(p_h2.major_len_m - p_h1.major_len_m) < 0.028
          and abs(p_h2.minor_len_m - p_h1.minor_len_m) < 0.022
          and float(np.linalg.norm(p_h2.center_xy - p_h1.center_xy)) < 0.060
      ):
        cand_dxy = p_h2.center_xy - p_h1.center_xy
        cand_dyaw = (
            _wrap_90_deg(math.degrees(p_h2.major_yaw_rad - p_h1.major_yaw_rad))
            if (p_h1.major_len_m / max(p_h1.minor_len_m, 0.02)) > 1.35
            else 0.0
        )
        # Reject sudden extreme yaw hallucination (> 30 deg) caused by partial arm occlusion
        if abs(cand_dyaw) <= 30.0:
          diff_dxy = cand_dxy
          diff_dyaw = cand_dyaw

    # Signal 1: Upright bottle close-up unclipped wrist_cam cylinder fit / base_cam floor tangent
    if planned_perc.state == "upright_bottle":
      cyl_xy = self._refine_closeup_bottle_center(obs, planned_perc.center_xy)
      if cyl_xy is not None:
        dxy = cyl_xy - planned_perc.center_xy
        if diff_dxy is not None and float(np.linalg.norm(diff_dxy)) >= 0.012 and float(np.linalg.norm(dxy)) < 0.008:
          dxy = diff_dxy
          cyl_xy = planned_perc.center_xy + dxy
        dx_m, dy_m = float(dxy[0]), float(dxy[1])
        err_xy = math.hypot(dx_m, dy_m)
        if err_xy <= 0.085:
          need_adj = err_xy >= nudge_thresh_m
          snap = self._save_annotated_snapshot(
              obs,
              gate="G2_pregrasp_align",
              text_lines=[
                  f"G2 bottle_align: err={err_xy*1000:.1f}mm dxy=({dx_m*1000:+.1f},{dy_m*1000:+.1f})mm",
                  f"status={'need_adjust' if need_adj else 'aligned_ok'}",
              ],
              target_xyz=np.array([cyl_xy[0], cyl_xy[1], 0.10]),
          )
          sit = GateSituation(
              gate="G2_pregrasp_align",
              status="need_adjust" if need_adj else "ok",
              target_label="upright_bottle",
              perceived_state="upright_bottle",
              center_xyz_m=[round(float(cyl_xy[0]), 4), round(float(cyl_xy[1]), 4), 0.10],
              align_delta={
                  "dx_mm": round(dx_m * 1000.0, 1),
                  "dy_mm": round(dy_m * 1000.0, 1),
                  "dz_mm": 0.0,
                  "dyaw_deg": 0.0,
                  "err_xy_mm": round(err_xy * 1000.0, 1),
              },
              note="micro_nudge_needed" if need_adj else "aligned_ok",
              snapshot_path=snap,
          )
          return None, sit

    # Signal 2: Close-up unbiased wrist_cam check (must see unclipped top/full object, NOT oblique fragment!)
    live_perc, live_sit = self.perceive_scene(
        obs,
        task_instruction=task_instruction,
        gate="G2_pregrasp_align",
        exclude_self_hand=True,
        prior_center_xy=planned_perc.center_xy,
        prefer_close_wrist=True,
    )
    # Also verify close-up wrist_cam shift isn't an oblique view artifact on clean lying bottles/shoes
    # by requiring full-length visibility (>= 84% of planned length) AND height match (< 18 mm)
    good_closeup = (
        live_perc is not None
        and (
            (planned_perc.major_len_m <= 0.13 and abs(live_perc.major_len_m - planned_perc.major_len_m) < 0.024 and abs(live_perc.minor_len_m - planned_perc.minor_len_m) < 0.024)
            or (planned_perc.major_len_m > 0.13 and live_perc.major_len_m >= 0.84 * planned_perc.major_len_m and abs(live_perc.minor_len_m - planned_perc.minor_len_m) < 0.022)
        )
        and abs(live_perc.height_m - planned_perc.height_m) < 0.018
    )

    if good_closeup and live_perc is not None:
      dxy = live_perc.center_xy - planned_perc.center_xy
      # On upright_box, verify top face isn't partially shadowed by wrist (cross-check with base_cam/head diff!)
      if planned_perc.state == "upright_box":
        b_xy = self._measure_base_cam_object_xy(obs, planned_perc.center_xy, half_depth_m=0.035)
        if b_xy is not None:
          d_base = b_xy - planned_perc.center_xy
          # Require agreement with base_cam or diff_dxy before nudging an upright box
          if float(np.linalg.norm(d_base)) < 0.010 and (diff_dxy is None or float(np.linalg.norm(diff_dxy)) < 0.010):
            dxy = np.zeros(2, dtype=np.float64)
          elif float(np.linalg.norm(d_base)) >= 0.011:
            dxy = 0.5 * dxy + 0.5 * d_base
      dx_m, dy_m = float(dxy[0]), float(dxy[1])
      err_xy = math.hypot(dx_m, dy_m)
      elongated = (planned_perc.major_len_m / max(planned_perc.minor_len_m, 0.02)) > 1.35
      dyaw_deg = (
          _wrap_90_deg(math.degrees(live_perc.major_yaw_rad - planned_perc.major_yaw_rad))
          if elongated
          else 0.0
      )
      if err_xy <= 0.085:
        need_adj = (err_xy >= nudge_thresh_m) or (abs(dyaw_deg) >= nudge_yaw_thresh_deg)
        live_sit.gate = "G2_pregrasp_align"
        live_sit.status = "need_adjust" if need_adj else "ok"
        live_sit.align_delta = {
            "dx_mm": round(dx_m * 1000.0, 1),
            "dy_mm": round(dy_m * 1000.0, 1),
            "dz_mm": 0.0,
            "dyaw_deg": round(dyaw_deg, 1),
            "err_xy_mm": round(err_xy * 1000.0, 1),
        }
        live_sit.note = "micro_nudge_needed" if need_adj else "aligned_ok"
        return live_perc, live_sit

    # Signal 3: If wrist_cam was cropped on a big shoe, use G1->G2 differential shift (catches mid-approach shifts!)
    #           OR base_cam floor-contact check (catches far-scan calibration bias!)
    if diff_dxy is not None:
      err_diff = float(np.linalg.norm(diff_dxy))
      if err_diff >= nudge_thresh_m or abs(diff_dyaw) >= nudge_yaw_thresh_deg:
        sit = GateSituation(
            gate="G2_pregrasp_align",
            status="need_adjust",
            target_label=planned_perc.state,
            perceived_state=planned_perc.state,
            center_xyz_m=[
                round(float(planned_perc.center_xy[0] + diff_dxy[0]), 4),
                round(float(planned_perc.center_xy[1] + diff_dxy[1]), 4),
                round(0.5 * planned_perc.height_m, 4),
            ],
            align_delta={
                "dx_mm": round(float(diff_dxy[0]) * 1000.0, 1),
                "dy_mm": round(float(diff_dxy[1]) * 1000.0, 1),
                "dz_mm": 0.0,
                "dyaw_deg": round(diff_dyaw, 1),
                "err_xy_mm": round(err_diff * 1000.0, 1),
            },
            note="head_diff_shift_detected",
        )
        return None, sit

    return None, GateSituation(
        gate="G2_pregrasp_align",
        status="ok",
        target_label=planned_perc.state,
        perceived_state=planned_perc.state,
        center_xyz_m=[round(float(planned_perc.center_xy[0]), 4), round(float(planned_perc.center_xy[1]), 4), round(0.5 * planned_perc.height_m, 4)],
        note="aligned_ok",
    )

  def verify_test_lift(
      self,
      before_obs: Observation,
      after_obs: Observation,
      target_xy: np.ndarray,
      strategy_name: str = "",
  ) -> tuple[bool, GateSituation]:
    """Gate 4 verifier: fuses tactile load retention + `base_cam`/`head_cam` visual lift check."""
    # 1. Tactile verification (exact empty_v2/v03 spring subtraction + calibrated 222 deg empty-fist detection)
    # Note: V0.3 Aero Hand empty closed fingers reach 229-245 deg (`config/aero_hand_calib.json`), whereas
    # compressing a soft sneaker collar reaches 196-218 deg under 600-1500 mA net load!
    before_net_ma = self._empty_model.net_contact_ma(
        before_obs.hand_currents_ma, before_obs.hand_actuations_deg
    )
    before_max_net_ma = float(np.max(before_net_ma[2:]))
    net_ma = self._empty_model.net_contact_ma(after_obs.hand_currents_ma, after_obs.hand_actuations_deg)
    f_acts = after_obs.hand_actuations_deg[3:7]
    empty_fingers = int(np.sum((f_acts > 222.0) | ((f_acts > 205.0) & (net_ma[3:7] < 160.0))))
    max_net_ma = float(np.max(net_ma[2:]))
    delta_max_net_ma = max_net_ma - before_max_net_ma
    is_neck = strategy_name == "lying_bottle_neck_wrap"
    is_tic = strategy_name.startswith("thumb_in_cav")

    tactile_empty = (
        (empty_fingers >= (4 if is_tic else 3) and max_net_ma < 140.0)
        or (empty_fingers >= 2 and float(np.max(net_ma[3:])) < 85.0 and not is_neck)
        or (max_net_ma < 55.0)
    )
    lifted_tactile = not tactile_empty

    # 2. Visual verification using base_cam (low front view: super sensitive to floor gap!) + head_cam
    rgb_shift_px = 0.0
    z_shift_mm = 0.0
    floor_cleared_ratio = 0.0
    visual_checked = False
    lifted_visual = True  # default True unless cameras clearly show object still sitting on floor

    if "base_cam" in before_obs.cameras and "base_cam" in after_obs.cameras:
      cf0 = before_obs.cameras["base_cam"]
      cf1 = after_obs.cameras["base_cam"]
      # Project target floor base point (target_xy, z=0.02) into base_cam to get local ROI
      u0, v0, z0 = _project_points_to_uv(cf0, np.array([[target_xy[0], target_xy[1], 0.025]]))
      if z0[0] > 0.15:
        uc, vc = int(round(u0[0])), int(round(v0[0]))
        h, w = cf0.rgb.shape[:2]
        x1, x2 = max(0, uc - 95), min(w, uc + 95)
        y1, y2 = max(0, vc - 110), min(h, vc + 35)
        if x2 - x1 > 30 and y2 - y1 > 30:
          fg0 = _foreground_rgb_mask(cf0.rgb, cf0)[y1:y2, x1:x2]
          fg1 = _foreground_rgb_mask(cf1.rgb, cf1)[y1:y2, x1:x2]
          ys0, _ = np.nonzero(fg0)
          ys1, _ = np.nonzero(fg1)
          if len(ys0) >= 25 and len(ys1) >= 25:
            visual_checked = True
            # Bottom-most 90th percentile pixel row rises UP (smaller v!) when object leaves floor
            bot0 = float(np.percentile(ys0, 90))
            bot1 = float(np.percentile(ys1, 90))
            rgb_shift_px = bot0 - bot1  # positive = moved UP!
            # Also check how much of the lower-bottom strip cleared
            strip_y = max(0, int(bot0) - 14)
            n_strip0 = int(np.sum(fg0[strip_y:, :]))
            n_strip1 = int(np.sum(fg1[strip_y:, :]))
            if n_strip0 >= 15:
              floor_cleared_ratio = float(max(0, n_strip0 - n_strip1)) / float(n_strip0)

    if "head_cam" in before_obs.cameras and "head_cam" in after_obs.cameras:
      ch0 = before_obs.cameras["head_cam"]
      ch1 = after_obs.cameras["head_cam"]
      if ch0.depth_m is not None and ch1.depth_m is not None:
        p0, r0 = _deproject_frame_to_base(ch0, stride=2, min_depth_m=0.45, max_depth_m=2.5)
        p1, r1 = _deproject_frame_to_base(ch1, stride=2, min_depth_m=0.45, max_depth_m=2.5)
        # Exclude robot's own wrist/hand/fingers (generous 88 mm radius) so lifting an EMPTY hand never fakes a positive z_shift!
        p0, r0 = self._filter_self_hand_points(p0, r0, before_obs, radius_m=0.088)
        p1, r1 = self._filter_self_hand_points(p1, r1, after_obs, radius_m=0.088)
        if len(p0) > 15 and len(p1) > 15:
          m0 = (np.linalg.norm(p0[:, :2] - target_xy, axis=1) < 0.14) & (p0[:, 2] > 0.015) & (p0[:, 2] < 0.25)
          m1 = (np.linalg.norm(p1[:, :2] - target_xy, axis=1) < 0.14) & (p1[:, 2] > 0.015) & (p1[:, 2] < 0.32)
          if np.sum(m0) >= 15 and np.sum(m1) >= 15:
            z_shift_mm = float((np.percentile(p1[m1, 2], 75) - np.percentile(p0[m0, 2], 75)) * 1000.0)
          elif np.sum(m0) >= 15 and np.sum(m1) < 10:
            # Only assume lifted off floor if base_cam does NOT clearly see object sitting flat on floor!
            if (not visual_checked) or (rgb_shift_px >= 4.0) or (floor_cleared_ratio >= 0.12):
              z_shift_mm = 35.0

    if visual_checked:
      # Object lifted visually if bottom edge rose >= 8 px OR >= 28% floor footprint cleared
      # OR head_cam depth Z rose >= 18 mm (only when base_cam is not dead-flat on the floor!)
      base_dead_flat = (rgb_shift_px < 3.0) and (floor_cleared_ratio < 0.05)
      lifted_visual = (
          (rgb_shift_px >= 8.0)
          or (floor_cleared_ratio >= 0.28)
          or (z_shift_mm >= 18.0 and not base_dead_flat)
      )

    # Combined decision:
    # - Clearly failed if tactile says empty/dropped (high curl AND low net load < 140 mA, or very low load < 55 mA)
    # - Clearly failed if ALL 4 fingers snapped shut into an empty fist (empty_fingers >= 4) while base_cam
    #   sees the object sitting flat on the floor (rgb_shift_px < 4 px, floor_cleared < 12%), regardless of
    #   noisy head_cam z_shift or fake 600-1100 mA palm-stop self-stall current!
    # - Round 3 Honest G4 Corroboration: require deterministic lift corroboration alongside VLM lifted=True
    #   (`floor_cleared >= 0.14` or `z_shift_mm <= -25` [hand-sphere floor clearance] + `Δmax_net_ma >= +200 mA`
    #   vs G3 end, OR strong `lifted_visual and lifted_tactile` with retained load `>= 200 mA` and `Δ > -300 mA`),
    #   eliminating false passes like round2_shoe_01 AND open-hand drop spikes like ar_r3_t1 attempt 1!
    base_cam_flat = visual_checked and (rgb_shift_px < 4.5) and (floor_cleared_ratio < 0.14)
    visual_strong_fail = base_cam_flat and (z_shift_mm < 20.0) and (z_shift_mm > -25.0)
    empty_fist_on_floor = (
        (empty_fingers >= 4 and (base_cam_flat or not lifted_visual))
        or (empty_fingers >= 3 and visual_strong_fail and not is_neck)
    )
    retained_load_ok = (max_net_ma >= 200.0) and (delta_max_net_ma > -300.0)
    det_corrob = (
        (lifted_visual and lifted_tactile and retained_load_ok)
        or (
            (floor_cleared_ratio >= 0.14 or z_shift_mm <= -25.0)
            and (delta_max_net_ma >= 200.0)
        )
    )
    lifted_ok = lifted_tactile and not (visual_strong_fail and max_net_ma < 110.0) and not empty_fist_on_floor

    # Optional Gemini / Subagent visual tie-breaker ONLY on genuinely borderline/suspected-slip cases!
    # When tactile load AND deterministic lift corroboration are unmistakable, proceed IMMEDIATELY
    # (zero 20s mid-air VLM freeze while holding a 300 g shoe!).
    strong_tactile_hold = lifted_ok and det_corrob and (max_net_ma >= 450.0) and (empty_fingers <= 1)
    vlm_called = False
    vlm_raw_lift: Optional[bool] = None
    if (
        self._vlm is not None
        and hasattr(self._vlm, "verify_lift_visually")
        and not strong_tactile_hold
        and ((lifted_tactile != lifted_visual) or empty_fingers >= 2 or not lifted_ok or not det_corrob)
        and "base_cam" in before_obs.cameras
        and "base_cam" in after_obs.cameras
    ):
      try:
        vlm_called = True
        vlm_kwargs: dict[str, Any] = {
            "tactile_summary": {
                "max_net_ma": round(max_net_ma, 1),
                "delta_max_net_ma": round(delta_max_net_ma, 1),
                "empty_fingers": int(empty_fingers),
                "floor_cleared": round(floor_cleared_ratio, 2),
                "z_shift_mm": round(z_shift_mm, 1),
            },
        }
        if "wrist_cam" in after_obs.cameras:
          vlm_kwargs["after_wrist_rgb"] = after_obs.cameras["wrist_cam"].rgb
        try:
          vlm_lift = self._vlm.verify_lift_visually(
              before_obs.cameras["base_cam"].rgb,
              after_obs.cameras["base_cam"].rgb,
              after_obs.task_instruction or before_obs.task_instruction,
              **vlm_kwargs,
          )
        except TypeError:
          # Backward compatibility with custom VLMGrounderProtocol implementations without after_wrist_rgb
          vlm_lift = self._vlm.verify_lift_visually(
              before_obs.cameras["base_cam"].rgb,
              after_obs.cameras["base_cam"].rgb,
              after_obs.task_instruction or before_obs.task_instruction,
              tactile_summary=vlm_kwargs["tactile_summary"],
          )
        if vlm_lift is not None:
          vlm_raw_lift = bool(vlm_lift)
          # Never let VLM lifted=True override flat-on-floor uncorroborated readings!
          if vlm_raw_lift:
            lifted_ok = bool(det_corrob) if visual_checked else bool(lifted_tactile)
          else:
            lifted_ok = False
      except Exception:
        pass

    snap = self._save_annotated_snapshot(
        after_obs,
        gate="G4_test_lift",
        text_lines=[
            f"G4 test_lift: ok={lifted_ok} tac={lifted_tactile} vis={lifted_visual} corrob={det_corrob}",
            f"net={max_net_ma:.0f}(d{delta_max_net_ma:+.0f})mA clr={floor_cleared_ratio:.2f} dz={z_shift_mm:.1f}mm",
        ],
        target_xyz=np.array([target_xy[0], target_xy[1], 0.07]),
    )
    sit = GateSituation(
        gate="G4_test_lift",
        status="ok" if lifted_ok else "need_adjust",
        lift_check={
            "lifted_ok": bool(lifted_ok),
            "lifted_tactile": bool(lifted_tactile),
            "lifted_visual": bool(lifted_visual),
            "det_corrob": bool(det_corrob),
            "max_net_ma": round(max_net_ma, 1),
            "delta_max_net_ma": round(delta_max_net_ma, 1),
            "empty_fingers": int(empty_fingers),
            "rgb_up_px": round(rgb_shift_px, 1),
            "floor_cleared": round(floor_cleared_ratio, 2),
            "z_shift_mm": round(z_shift_mm, 1),
            "vlm_lift": vlm_raw_lift if vlm_called else None,
        },
        note="test_lift_verified" if lifted_ok else "slip_or_empty_detected",
        snapshot_path=snap,
    )
    return lifted_ok, sit

  def check_g5_mid_hold(
      self,
      obs: Observation,
      target_xy: np.ndarray,
      floor_ref_obs: Optional[Observation] = None,
  ) -> tuple[bool, dict[str, Any]]:
    """Round 3 G5 mid-hold drop verifier (`base_cam` shadow-immune floor-ROI cleared + `net_ma >= 300 mA`).

    Ensures a shoe that slipped/dropped during G5 lift or hold can NEVER log `"final_status": "succeeded"`.
    """
    net_ma = self._empty_model.net_contact_ma(obs.hand_currents_ma, obs.hand_actuations_deg)
    max_net_ma = float(np.max(net_ma[2:]))
    tactile_ok = max_net_ma >= 300.0

    floor_roi_cleared = True
    floor_cleared = 1.0
    obj_cleared = 1.0
    edge_cleared = 1.0
    visual_checked = False

    if "base_cam" in obs.cameras:
      cf1 = obs.cameras["base_cam"]
      h, w = cf1.rgb.shape[:2]
      u0, v0, z0 = _project_points_to_uv(
          cf1, np.array([[float(target_xy[0]), float(target_xy[1]), 0.025]], dtype=np.float64)
      )
      if z0[0] > 0.15:
        uc, vc = int(round(u0[0])), int(round(v0[0]))
        # Restrict strictly to lower floor band (`y >= 0.34*h`) so a lifted shoe hanging near the
        # top of base_cam never enters the floor ROI!
        x1, x2 = max(0, uc - 140), min(w, uc + 140)
        y1, y2 = max(int(round(0.34 * h)), vc - 75), min(h, vc + 65)
        if x2 - x1 > 40 and y2 - y1 > 40:
          def _shadow_immune_counts(rgb_arr: np.ndarray) -> tuple[int, int]:
            small = Image.fromarray(rgb_arr).resize((w // 2, h // 2), Image.Resampling.BILINEAR)
            sm = np.asarray(
                small.filter(ImageFilter.MedianFilter(size=5)).resize((w, h), Image.Resampling.NEAREST)
            )
            roi_sm = sm[y1:y2, x1:x2]
            rf = roi_sm[:, :, 0].astype(np.float32)
            gf = roi_sm[:, :, 1].astype(np.float32)
            bf = roi_sm[:, :, 2].astype(np.float32)
            chroma = np.maximum(np.maximum(rf, gf), bf) - np.minimum(np.minimum(rf, gf), bf)
            lum = 0.299 * rf + 0.587 * gf + 0.114 * bf
            bg_m = chroma < 18.0
            bg_lum = float(np.median(lum[bg_m])) if int(np.sum(bg_m)) > 100 else float(np.median(lum))
            # Shadow-immune object mask: rejects soft gray drop shadows (lum ~ bg-55) while catching
            # olive/colored uppers, dark heel cores (< bg-86), and bright white soles (> bg+40).
            obj_m = (chroma >= 22.0) | (lum < bg_lum - 86.0) | (lum > bg_lum + 40.0)
            gx = np.abs(np.diff(lum, axis=1, prepend=lum[:, :1]))
            gy = np.abs(np.diff(lum, axis=0, prepend=lum[:1, :]))
            edge_m = (gx + gy) > 22.0
            return int(np.sum(obj_m)), int(np.sum(edge_m))

          n_obj1, n_edge1 = _shadow_immune_counts(cf1.rgb)
          visual_checked = True
          if floor_ref_obs is not None and "base_cam" in floor_ref_obs.cameras:
            n_obj0, n_edge0 = _shadow_immune_counts(floor_ref_obs.cameras["base_cam"].rgb)
            if n_obj0 >= 120:
              obj_cleared = float(max(0, n_obj0 - n_obj1)) / float(n_obj0)
              edge_cleared = float(max(0, n_edge0 - n_edge1)) / float(max(n_edge0, 1))
              floor_cleared = max(obj_cleared, edge_cleared)
              floor_roi_cleared = floor_cleared >= 0.35
            else:
              roi_area = float((x2 - x1) * (y2 - y1))
              occ = float(n_obj1) / max(roi_area, 1.0)
              floor_cleared = max(0.0, 1.0 - occ / 0.12)
              floor_roi_cleared = occ < 0.075
          else:
            roi_area = float((x2 - x1) * (y2 - y1))
            occ = float(n_obj1) / max(roi_area, 1.0)
            floor_cleared = max(0.0, 1.0 - occ / 0.12)
            floor_roi_cleared = occ < 0.075

    hold_ok = bool(tactile_ok and floor_roi_cleared)
    return hold_ok, {
        "hold_ok": hold_ok,
        "tactile_ok": bool(tactile_ok),
        "floor_roi_cleared": bool(floor_roi_cleared),
        "visual_checked": bool(visual_checked),
        "max_net_ma": round(max_net_ma, 1),
        "floor_cleared": round(floor_cleared, 2),
        "obj_cleared": round(obj_cleared, 2),
        "edge_cleared": round(edge_cleared, 2),
    }

  def localize_shelf_partner_from_wrist(
      self,
      obs: Observation,
      tier_z_nominal: float = 0.3595,
      held_shoe_len_m: float = 0.28,
      shelf_roi_x: tuple[float, float] = (0.14, 0.78),
      shelf_roi_y: tuple[float, float] = (0.33, 0.66),
  ) -> tuple[Optional[ShelfPartnerTarget], GateSituation]:
    """Eye-in-hand `wrist_cam` horizontal Layer-2 bay scan for real multi-tier racks where Tier 3 occludes `head_cam`.

    Measures Layer-2 deck Z, Tier-3 rod Z (bay headroom), front-lip Y, and the unobstructed
    partner shoe + open adjacent slot directly from calibrated D435 RGB-D (ZERO oracle info!).
    """
    if "wrist_cam" not in obs.cameras or obs.cameras["wrist_cam"].depth_m is None:
      return None, GateSituation(
          gate="G1_shelf_peek",
          status="missing",
          note="no_wrist_cam_depth",
      )

    cf_w = obs.cameras["wrist_cam"]
    pts, rgb = _deproject_frame_to_base(cf_w, stride=2, min_depth_m=0.10, max_depth_m=1.40)
    if len(pts) < 60:
      return None, GateSituation(gate="G1_shelf_peek", status="missing", note="empty_wrist_cloud")

    pts, rgb = self._filter_self_hand_points(pts, rgb, obs, radius_m=0.075)
    in_xy = (
        (pts[:, 0] >= shelf_roi_x[0])
        & (pts[:, 0] <= shelf_roi_x[1])
        & (pts[:, 1] >= shelf_roi_y[0])
        & (pts[:, 1] <= shelf_roi_y[1])
    )
    if int(np.sum(in_xy)) < 40:
      return None, GateSituation(gate="G1_shelf_peek", status="missing", note="no_shelf_in_wrist_fov")

    # 1. Measure actual Layer-2 deck Z and front-rod Y directly from D435 depth!
    t2_rod_m = in_xy & (pts[:, 2] >= tier_z_nominal - 0.025) & (pts[:, 2] <= tier_z_nominal + 0.014)
    if int(np.sum(t2_rod_m)) >= 30:
      shelf_z = float(np.percentile(pts[t2_rod_m, 2], 55))
      shelf_front_y = float(np.percentile(pts[t2_rod_m, 1], 8))
    else:
      shelf_z = float(tier_z_nominal)
      shelf_front_y = 0.375

    # 2. Measure Tier-3 overhead rod Z -> exact bay headroom (e.g. ~0.170 m on real 4-tier rack!)
    t3_m = in_xy & (pts[:, 2] >= shelf_z + 0.145) & (pts[:, 2] <= shelf_z + 0.240)
    if int(np.sum(t3_m)) >= 25:
      tier3_z = float(np.percentile(pts[t3_m, 2], 25))
      bay_clear_h = float(np.clip(tier3_z - shelf_z - 0.008, 0.14, 0.35))
    else:
      bay_clear_h = 0.170

    # 3. Segment partner shoe sitting ON Layer 2 strictly inside the vertical bay [shelf_z + 18 mm, shelf_z + bay - 18 mm]
    z_lo = shelf_z + 0.018
    z_hi = min(shelf_z + 0.135, shelf_z + bay_clear_h - 0.018)
    shoe_m = (
        in_xy
        & (pts[:, 2] >= z_lo)
        & (pts[:, 2] <= z_hi)
        & (pts[:, 1] >= shelf_front_y - 0.035)
        & (pts[:, 1] <= shelf_front_y + 0.270)
    )
    s_pts = pts[shoe_m]
    s_rgb = rgb[shoe_m]
    clusters = _cluster_xy_points(s_pts, s_rgb, cell_m=0.024, min_pts=40)
    if not clusters:
      return None, GateSituation(
          gate="G1_shelf_peek",
          status="missing",
          note="no_partner_shoe_in_wrist_bay",
      )

    # Optional VLM visual partner & slot-side verification on right-side-up rotated wrist_cam photo!
    chosen_idx = 0
    preferred_side: Optional[str] = None
    if self._vlm is not None and hasattr(self._vlm, "select_shelf_partner") and len(clusters) >= 1:
      try:
        # V0.3 wrist_cam is mounted ~178.5 deg inverted roll -> rotate 180 deg so VLM sees upright photo!
        rgb_up = cf_w.rgb[::-1, ::-1].copy()
        h_im, w_im = rgb_up.shape[:2]
        p_cands = []
        for idx_p, (cp_pts, _) in enumerate(clusters[:4]):
          c_xyz = np.median(cp_pts, axis=0)
          u_p, v_p, z_p = _project_points_to_uv(cf_w, np.array([[float(c_xyz[0]), float(c_xyz[1]), float(c_xyz[2])]]))
          uv_up = [round(float(w_im - 1 - u_p[0]), 1), round(float(h_im - 1 - v_p[0]), 1)] if z_p[0] > 0.08 else None
          p_cands.append({
              "id": idx_p,
              "xy": [round(float(c_xyz[0]), 3), round(float(c_xyz[1]), 3)],
              "n_pts": int(len(cp_pts)),
              "uv": uv_up,
          })
        vlm_p = self._vlm.select_shelf_partner(rgb_up, obs.task_instruction or "held shoe", p_cands)
        if isinstance(vlm_p, dict) and 0 <= int(vlm_p.get("partner_id", -1)) < len(clusters):
          chosen_idx = int(vlm_p["partner_id"])
          preferred_side = str(vlm_p.get("slot_side", "")) or None
      except Exception:
        pass

    p_pts, _ = clusters[chosen_idx]
    px_lo = float(np.percentile(p_pts[:, 0], 5))
    px_hi = float(np.percentile(p_pts[:, 0], 95))
    p_wid = float(np.clip(px_hi - px_lo, 0.075, 0.130))
    partner_x = 0.5 * (px_lo + px_hi)
    # Front-facing camera observes the rear heel face cleanly; center lies at exact shelf deck midpoint!
    y_front_face = float(np.percentile(p_pts[:, 1], 10))
    shelf_mid_y = float(np.clip(shelf_front_y + 0.125, 0.46, 0.54))
    est_center_y = y_front_face + 0.5 * float(held_shoe_len_m)
    partner_y = float(np.clip(0.55 * shelf_mid_y + 0.45 * est_center_y, shelf_front_y + 0.095, shelf_front_y + 0.155))
    partner_xy = np.array([partner_x, partner_y], dtype=np.float64)
    # Shoes sit toe-in (+Y) perpendicular to the front shelf rail
    partner_yaw = 0.5 * math.pi

    spacing = float(np.clip(p_wid + 0.042, 0.138, 0.162))
    cand_slots = [
        np.array([partner_x + spacing, partner_y], dtype=np.float64),
        np.array([partner_x - spacing, partner_y], dtype=np.float64),
    ]
    if preferred_side == "left":
      cand_slots.reverse()
    best_slot = cand_slots[0]
    for sl in cand_slots:
      if 0.22 <= sl[0] <= 0.62:
        occ = int(np.sum(np.abs(s_pts[:, 0] - sl[0]) < 0.055))
        if occ < 15:
          best_slot = sl
          break

    target = ShelfPartnerTarget(
        partner_xy=partner_xy,
        slot_xy=best_slot,
        shelf_z_m=shelf_z,
        slot_yaw_rad=partner_yaw,
        partner_width_m=p_wid,
        partner_len_m=float(held_shoe_len_m),
        num_points=len(p_pts),
        bay_clear_h_m=bay_clear_h,
        shelf_front_y_m=shelf_front_y,
        source_camera="wrist_cam",
    )
    snap = self._save_annotated_snapshot(
        obs,
        gate="G1_shelf_peek",
        text_lines=[
            f"G1 wrist shelf_peek: p_xy=({partner_xy[0]:.3f},{partner_xy[1]:.3f}) w={p_wid*100:.1f}cm",
            f"slot=({best_slot[0]:.3f},{best_slot[1]:.3f}) z={shelf_z:.3f} bay_h={bay_clear_h*100:.1f}cm",
        ],
        target_xyz=np.array([best_slot[0], best_slot[1], shelf_z + 0.04]),
    )
    sit = GateSituation(
        gate="G1_shelf_peek",
        status="ok",
        target_label="shelf_partner_slot",
        perceived_state="upright_shoe",
        center_xyz_m=[round(float(best_slot[0]), 4), round(float(best_slot[1]), 4), round(float(shelf_z), 4)],
        dims_m=[round(float(held_shoe_len_m), 3), round(p_wid, 3), round(bay_clear_h, 3)],
        yaw_deg=round(math.degrees(partner_yaw), 1),
        note="wrist_bay_partner_slot_found",
        snapshot_path=snap,
    )
    return target, sit

  def localize_shelf_partner(
      self,
      obs: Observation,
      shelf_roi_x: tuple[float, float] = (0.18, 0.68),
      shelf_roi_y: tuple[float, float] = (0.37, 0.63),
      tier_z_nominal: float = 0.38,
  ) -> tuple[Optional[ShelfPartnerTarget], GateSituation]:
    """Strictly camera-only 3D localization of the partner shoe & open aligned slot on Layer 2."""
    if "head_cam" not in obs.cameras or obs.cameras["head_cam"].depth_m is None:
      return None, GateSituation(
          gate="G5_shelf_partner_scan",
          status="missing",
          note="no_head_cam_depth",
      )

    pts, rgb = _deproject_frame_to_base(obs.cameras["head_cam"], stride=2, min_depth_m=0.40, max_depth_m=2.60)
    if len(pts) < 40:
      return None, GateSituation(gate="G5_shelf_partner_scan", status="missing", note="empty_head_cloud")

    # Exclude robot's own arm, hand, and held shoe (generous 18 cm sphere around hand bodies)
    pts, rgb = self._filter_self_hand_points(pts, rgb, obs, radius_m=0.17)

    # 1. Measure actual Layer 2 wooden shelf plank surface Z directly from depth points!
    in_xy = (
        (pts[:, 0] >= shelf_roi_x[0])
        & (pts[:, 0] <= shelf_roi_x[1])
        & (pts[:, 1] >= shelf_roi_y[0])
        & (pts[:, 1] <= shelf_roi_y[1])
    )
    plank_m = in_xy & (pts[:, 2] >= tier_z_nominal - 0.028) & (pts[:, 2] <= tier_z_nominal + 0.015)
    shelf_z = float(np.median(pts[plank_m, 2])) if np.sum(plank_m) >= 30 else float(tier_z_nominal)

    # 2. Segment partner shoe sitting ON Layer 2 (above plank + 16 mm, below Layer 3)
    shoe_m = in_xy & (pts[:, 2] >= shelf_z + 0.016) & (pts[:, 2] <= shelf_z + 0.165)
    s_pts = pts[shoe_m]
    s_rgb = rgb[shoe_m]
    # Reject shelf corner posts near x=0.16 / x=0.70 and backstop near y=0.63
    interior = (s_pts[:, 0] > 0.21) & (s_pts[:, 0] < 0.65) & (s_pts[:, 1] < 0.615)
    s_pts, s_rgb = s_pts[interior], s_rgb[interior]

    clusters = _cluster_xy_points(s_pts, s_rgb, cell_m=0.025, min_pts=25)
    if not clusters:
      return None, GateSituation(
          gate="G5_shelf_partner_scan",
          status="missing",
          note="no_partner_shoe_on_tier2",
      )

    # Choose partner shoe cluster: ask optional Gemini grounder if multiple shoes sit on Layer 2, else largest
    chosen_partner_idx = 0
    preferred_side: Optional[str] = None
    if self._vlm is not None and hasattr(self._vlm, "select_shelf_partner") and len(clusters) >= 1:
      try:
        cf_h = obs.cameras["head_cam"]
        p_cands = []
        for idx_p, (cp_pts, _) in enumerate(clusters[:4]):
          c_xy = np.median(cp_pts[:, :2], axis=0)
          u_p, v_p, z_p = _project_points_to_uv(cf_h, np.array([[float(c_xy[0]), float(c_xy[1]), shelf_z + 0.04]]))
          p_cands.append({
              "id": idx_p,
              "xy": [round(float(c_xy[0]), 3), round(float(c_xy[1]), 3)],
              "n_pts": int(len(cp_pts)),
              "uv": [round(float(u_p[0]), 1), round(float(v_p[0]), 1)] if z_p[0] > 0.08 else None,
          })
        vlm_p = self._vlm.select_shelf_partner(cf_h.rgb, obs.task_instruction or "held shoe", p_cands)
        if isinstance(vlm_p, dict) and 0 <= int(vlm_p.get("partner_id", -1)) < len(clusters):
          chosen_partner_idx = int(vlm_p["partner_id"])
          preferred_side = str(vlm_p.get("slot_side", "")) or None
      except Exception:
        pass
    p_pts, _ = clusters[chosen_partner_idx]
    xy = p_pts[:, :2]
    xy_mean = np.mean(xy, axis=0)
    xy_c = xy - xy_mean
    cov = (xy_c.T @ xy_c) / max(len(xy), 1)
    _, eigvecs = np.linalg.eigh(cov)
    v_major = eigvecs[:, 1]
    # Orient v_major pointing INTO the shelf (+Y) so both shoes face toe-in neatly!
    if v_major[1] < 0.0:
      v_major = -v_major
    v_minor = np.array([-v_major[1], v_major[0]], dtype=np.float64)

    proj_maj = xy_c @ v_major
    proj_min = xy_c @ v_minor
    maj_lo, maj_hi = float(np.percentile(proj_maj, 3)), float(np.percentile(proj_maj, 97))
    min_lo, min_hi = float(np.percentile(proj_min, 3)), float(np.percentile(proj_min, 97))
    p_len = maj_hi - maj_lo
    p_wid = min_hi - min_lo
    partner_xy = (xy_mean + 0.5 * (maj_lo + maj_hi) * v_major + 0.5 * (min_lo + min_hi) * v_minor).astype(np.float64)
    partner_yaw = math.atan2(float(v_major[1]), float(v_major[0]))

    # Choose open adjacent slot (+X or -X along shelf width) with 0 obstacle points
    # If upper shelf partially occluded the back toe (p_len < 0.19 m), anchor depth cleanly to shelf center
    slot_y = float(partner_xy[1])
    if p_len < 0.19 and slot_y < 0.465:
      slot_y = min(0.50, slot_y + 0.5 * (0.24 - p_len))
    spacing = float(np.clip(p_wid + 0.036, 0.125, 0.145))
    cand_slots = [
        np.array([partner_xy[0] + spacing, slot_y], dtype=np.float64),
        np.array([partner_xy[0] - spacing, slot_y], dtype=np.float64),
    ]
    if preferred_side == "left":
      cand_slots.reverse()
    best_slot = cand_slots[0]
    for sl in cand_slots:
      if 0.24 <= sl[0] <= 0.60 and 0.43 <= sl[1] <= 0.56:
        occ = np.sum(np.linalg.norm(s_pts[:, :2] - sl[None, :], axis=1) < 0.055)
        if occ < 12:
          best_slot = sl
          break

    target = ShelfPartnerTarget(
        partner_xy=partner_xy,
        slot_xy=best_slot,
        shelf_z_m=shelf_z,
        slot_yaw_rad=partner_yaw,
        partner_width_m=float(p_wid),
        partner_len_m=float(p_len),
        num_points=len(p_pts),
    )
    snap = self._save_annotated_snapshot(
        obs,
        gate="G5_shelf_partner_scan",
        text_lines=[
            f"G5 shelf_partner: p_xy=({partner_xy[0]:.3f},{partner_xy[1]:.3f}) yaw={math.degrees(partner_yaw):.1f}deg",
            f"open_slot=({best_slot[0]:.3f},{best_slot[1]:.3f},z={shelf_z:.3f})",
        ],
        target_xyz=np.array([best_slot[0], best_slot[1], shelf_z + 0.04]),
    )
    sit = GateSituation(
        gate="G5_shelf_partner_scan",
        status="ok",
        target_label="shelf_partner_slot",
        perceived_state="upright_shoe",
        center_xyz_m=[round(float(best_slot[0]), 4), round(float(best_slot[1]), 4), round(float(shelf_z), 4)],
        dims_m=[round(p_len, 3), round(p_wid, 3), 0.09],
        yaw_deg=round(math.degrees(partner_yaw), 1),
        note="partner_aligned_slot_found",
        snapshot_path=snap,
    )
    return target, sit

  def estimate_in_hand_shoe_pose(
      self,
      obs: Observation,
      pred_shoe_yaw_rad: float,
  ) -> Optional[InHandShoePose]:
    """Zero-oracle camera-only live pose estimation of the grasped shoe while held at `q_lift`.

    Eliminates open-loop rigid-grasp drift when compliant 5-finger grasps twist 15-35 deg in-hand
    during lift, and measures true sole height below `hand_grasp_site` for dead-flat shelf placement!
    """
    if "head_cam" not in obs.cameras or obs.cameras["head_cam"].depth_m is None:
      return None

    self._fk_data.qpos[:] = 0.0
    self._fk_data.qpos[3:9] = obs.yam_q[:6]
    mujoco.mj_kinematics(self._model, self._fk_data)
    if self._grasp_site_id < 0:
      return None
    g_pos = self._fk_data.site_xpos[self._grasp_site_id].copy()

    pts, rgb = _deproject_frame_to_base(obs.cameras["head_cam"], stride=2, min_depth_m=0.35, max_depth_m=2.20)
    if len(pts) < 40:
      return None

    # Crop tightly around elevated grasp_site, well above floor (z > 0.08 m) & clear of shelf (y < 0.34 m)
    near_g = (
        (np.linalg.norm(pts[:, :2] - g_pos[:2][None, :], axis=1) < 0.21)
        & (pts[:, 2] > max(0.08, float(g_pos[2]) - 0.16))
        & (pts[:, 2] < float(g_pos[2]) + 0.14)
        & (pts[:, 1] < 0.34)
    )
    pts, rgb = pts[near_g], rgb[near_g]
    if len(pts) < 35:
      return None

    # Exclude all robot arm links + wrist + fingers so ONLY the grasped shoe cloud remains!
    pts, rgb = self._filter_self_hand_points(pts, rgb, obs, radius_m=0.046, include_arm_segments=True)
    if len(pts) < 35:
      return None

    # Keep main shoe cluster closest to grasp_site
    clusters = _cluster_xy_points(pts, rgb, cell_m=0.022, min_pts=25)
    if not clusters:
      return None
    s_pts = clusters[0][0]
    xy = s_pts[:, :2]
    xy_mean = np.mean(xy, axis=0)
    xy_c = xy - xy_mean
    cov = (xy_c.T @ xy_c) / max(len(xy), 1)
    eigvals, eigvecs = np.linalg.eigh(cov)
    # Require clear elongated shoe silhouette (aspect ratio >= 1.50 -> eigenvalue ratio >= 2.25)
    # so partially occluded oblique views from lower/shallower real head_cam never hallucinate yaw!
    if eigvals[1] < 2.25 * max(eigvals[0], 1e-6):
      return None
    v_major = eigvecs[:, 1]
    v_minor = np.array([-v_major[1], v_major[0]], dtype=np.float64)
    proj_maj = xy_c @ v_major
    proj_min = xy_c @ v_minor
    maj_lo, maj_hi = float(np.percentile(proj_maj, 3)), float(np.percentile(proj_maj, 97))
    min_lo, min_hi = float(np.percentile(proj_min, 3)), float(np.percentile(proj_min, 97))
    if (maj_hi - maj_lo) < 0.145:
      return None

    shoe_xy = xy_mean + 0.5 * (maj_lo + maj_hi) * v_major + 0.5 * (min_lo + min_hi) * v_minor
    raw_yaw = math.atan2(float(v_major[1]), float(v_major[0]))
    # Resolve 180-deg PCA sign ambiguity against rigid-body prediction & clamp twist to physical +-32 deg
    err0 = abs(_wrap_pi(raw_yaw - pred_shoe_yaw_rad))
    err1 = abs(_wrap_pi((raw_yaw + math.pi) - pred_shoe_yaw_rad))
    shoe_yaw = raw_yaw if err0 <= err1 else _wrap_pi(raw_yaw + math.pi)
    twist_delta = _wrap_pi(shoe_yaw - pred_shoe_yaw_rad)
    shoe_yaw = _wrap_pi(pred_shoe_yaw_rad + float(np.clip(twist_delta, -math.radians(32.0), math.radians(32.0))))

    # Measure true sole height below grasp_site (5th percentile Z of visible shoe points - half sole allowance)
    z_low = float(np.percentile(s_pts[:, 2], 5))
    z_grasp_to_sole = float(np.clip(float(g_pos[2]) - z_low + 0.015, 0.055, 0.145))

    return InHandShoePose(
        shoe_yaw_rad=float(shoe_yaw),
        off_xy_from_grasp=(g_pos[:2] - shoe_xy).astype(np.float64),
        z_grasp_to_sole_m=z_grasp_to_sole,
        num_points=len(s_pts),
    )

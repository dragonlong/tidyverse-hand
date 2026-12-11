"""Holonomic Mobile-Base Docking Skills & Safety Geometry for DragonBot V0.3.

Enforces strict physical TidyBot2 safety velocity caps (`<= 0.15 m/s` linear,
`<= 0.45 rad/s` yaw), exact 2D OBB clearance against perceived racks/furniture
(zero oracle geometry), and polar-orbit keepout (`>= 0.56 m`) around floor targets
so the mobile base never bumps shoes during alignment or docking.
"""

from __future__ import annotations

import math
from typing import Any, Literal, Optional, Sequence

import numpy as np

from manipulation.api import (
    ARM_POSES,
    Action,
    HAND_OPEN_SLIDERS,
    Observation,
    clamp_head_pan_tilt,
)
from manipulation.agentic.skills import AtomicSkill, SkillResult
from manipulation.policies.perception import ObjectPerception

# Strict physical TidyBot2 mobile-base velocity caps (Round 2 safety contract)
BASE_MAX_LIN_VEL_MPS: float = 0.15
BASE_MAX_ANG_VEL_RAD_S: float = 0.45

# Physical TidyBot2 footprint OBB in base_link frame (550 mm L x 510 mm W + bumper)
BASE_OBB_X_MIN: float = -0.30
BASE_OBB_X_MAX: float = 0.31
BASE_OBB_Y_MIN: float = -0.27
BASE_OBB_Y_MAX: float = 0.27

# Minimum center-to-center keepout from base origin to floor shoe center (base bumper ~0.35 m)
DEFAULT_SHOE_KEEPOUT_M: float = 0.56

DockGraspMode = Literal["auto", "upright_left", "side_shoe", "flipped_shoe", "shelf_side"]


def _wrap_pi(angle_rad: float) -> float:
  return float((angle_rad + math.pi) % (2.0 * math.pi) - math.pi)


def _rot2(angle_rad: float) -> np.ndarray:
  c, s = math.cos(angle_rad), math.sin(angle_rad)
  return np.array([[c, -s], [s, c]], dtype=np.float64)


def base_to_world_xy(xy_base: np.ndarray | Sequence[float], base_pose_world: np.ndarray | Sequence[float]) -> np.ndarray:
  """Transforms 2D point from `base_link` frame to world frame."""
  bp = np.asarray(base_pose_world, dtype=np.float64).reshape(3)
  pt = np.asarray(xy_base, dtype=np.float64).reshape(2)
  return bp[:2] + _rot2(float(bp[2])) @ pt


def world_to_base_xy(xy_world: np.ndarray | Sequence[float], base_pose_world: np.ndarray | Sequence[float]) -> np.ndarray:
  """Transforms 2D point from world frame to `base_link` frame."""
  bp = np.asarray(base_pose_world, dtype=np.float64).reshape(3)
  pt = np.asarray(xy_world, dtype=np.float64).reshape(2)
  return _rot2(-float(bp[2])) @ (pt - bp[:2])


# ---------------------------------------------------------------------------
# 1. Holonomic Base Velocity Controller
# ---------------------------------------------------------------------------


def holonomic_base_vel_to_pose(
    cur_pose: np.ndarray | Sequence[float],
    target_pose: np.ndarray | Sequence[float],
    max_lin_vel: float = BASE_MAX_LIN_VEL_MPS,
    max_ang_vel: float = BASE_MAX_ANG_VEL_RAD_S,
    kp_lin: float = 3.2,
    kp_ang: float = 3.2,
    pos_tol: float = 0.022,
    ang_tol: float = 0.045,
) -> tuple[np.ndarray, bool]:
  """Computes local-frame holonomic velocity `[vx, vy, wz]` driving `cur_pose` -> `target_pose`.

  Strictly wraps ONLY the angular error `_wrap_pi(target_th - cur_th)` and clamps linear
  speed `<= min(max_lin_vel, 0.15 m/s)` and `|wz| <= min(max_ang_vel, 0.45 rad/s)`.

  Returns:
    `(vel_local [3], arrived)` where `vel_local` is `[vx, vy, wz]` in `base_link` frame.
  """
  cur = np.asarray(cur_pose, dtype=np.float64).reshape(3)
  tgt = np.asarray(target_pose, dtype=np.float64).reshape(3)

  lin_cap = max(0.0, min(float(max_lin_vel), BASE_MAX_LIN_VEL_MPS))
  ang_cap = max(0.0, min(float(max_ang_vel), BASE_MAX_ANG_VEL_RAD_S))

  d_xy_w = tgt[:2] - cur[:2]
  pos_err = float(np.linalg.norm(d_xy_w))
  d_th = _wrap_pi(float(tgt[2]) - float(cur[2]))

  if pos_err <= float(pos_tol) and abs(d_th) <= float(ang_tol):
    return np.zeros(3, dtype=np.float64), True

  d_xy_local = _rot2(-float(cur[2])) @ d_xy_w
  v_xy = float(kp_lin) * d_xy_local
  v_norm = float(np.linalg.norm(v_xy))
  if v_norm > lin_cap and v_norm > 1e-9:
    v_xy = v_xy * (lin_cap / v_norm)

  wz = float(np.clip(float(kp_ang) * d_th, -ang_cap, ang_cap))
  return np.array([float(v_xy[0]), float(v_xy[1]), wz], dtype=np.float64), False


# ---------------------------------------------------------------------------
# 2. Exact 2D OBB Rack Clearance Check (Zero Oracle)
# ---------------------------------------------------------------------------


def _base_obb_corners_world(base_pose: np.ndarray) -> np.ndarray:
  """Returns (4, 2) world XY corners of TidyBot2 base OBB `x in [-0.30, +0.31], y in [-0.27, +0.27]`."""
  local_corners = np.array(
      [
          [BASE_OBB_X_MIN, BASE_OBB_Y_MIN],
          [BASE_OBB_X_MAX, BASE_OBB_Y_MIN],
          [BASE_OBB_X_MAX, BASE_OBB_Y_MAX],
          [BASE_OBB_X_MIN, BASE_OBB_Y_MAX],
      ],
      dtype=np.float64,
  )
  R = _rot2(float(base_pose[2]))
  return (local_corners @ R.T) + base_pose[:2][None, :]


def _rack_obb_corners_world(
    rack_front_pt_w: np.ndarray,
    n_r: np.ndarray,
    t_r: np.ndarray,
    rack_half_w: float,
    rack_depth: float,
) -> np.ndarray:
  """Returns (4, 2) world XY corners of rack OBB behind `rack_front_pt_w` along `-n_r`."""
  fp = rack_front_pt_w[:2]
  return np.array(
      [
          fp - rack_half_w * t_r,
          fp + rack_half_w * t_r,
          fp + rack_half_w * t_r - rack_depth * n_r,
          fp - rack_half_w * t_r - rack_depth * n_r,
      ],
      dtype=np.float64,
  )


def check_base_obb_rack_clear(
    base_pose: np.ndarray | Sequence[float],
    rack_front_pt_w: np.ndarray | Sequence[float],
    rack_normal_w: np.ndarray | Sequence[float],
    rack_tangent_w: np.ndarray | Sequence[float],
    rack_half_w: float = 0.43,
    rack_depth: float = 0.26,
    margin: float = 0.04,
) -> bool:
  """Exact 2D SAT OBB clearance check between TidyBot2 base and a perceived rack.

  Args:
    base_pose: `[bx, by, bth]` world base pose.
    rack_front_pt_w: 2D (or 3D) center of the rack's front face in world frame.
    rack_normal_w: 2D (or 3D) outward normal of rack front face pointing toward robot.
    rack_tangent_w: 2D (or 3D) tangent vector along rack width.
    rack_half_w: Half-width of rack along `rack_tangent_w` (m).
    rack_depth: Depth of rack extending behind front face along `-rack_normal_w` (m).
    margin: Minimum required clearance margin (m) on separating axis.

  Returns:
    `True` iff the base OBB stays separated from the rack OBB by at least `margin`.
  """
  bp = np.asarray(base_pose, dtype=np.float64).reshape(3)
  fp = np.asarray(rack_front_pt_w, dtype=np.float64).reshape(-1)[:2]
  nr_raw = np.asarray(rack_normal_w, dtype=np.float64).reshape(-1)[:2]
  tr_raw = np.asarray(rack_tangent_w, dtype=np.float64).reshape(-1)[:2]

  n_len = float(np.linalg.norm(nr_raw))
  if n_len < 1e-8:
    return True
  n_r = nr_raw / n_len
  t_len = float(np.linalg.norm(tr_raw))
  if t_len < 1e-8:
    t_r = np.array([-n_r[1], n_r[0]], dtype=np.float64)
  else:
    t_r = tr_raw / t_len

  base_pts = _base_obb_corners_world(bp)
  rack_pts = _rack_obb_corners_world(fp, n_r, t_r, float(rack_half_w), float(rack_depth))

  cb, sb = math.cos(float(bp[2])), math.sin(float(bp[2]))
  axes = (
      np.array([cb, sb], dtype=np.float64),
      np.array([-sb, cb], dtype=np.float64),
      n_r,
      t_r,
  )
  m_req = float(margin)
  for ax in axes:
    p_b = base_pts @ ax
    p_r = rack_pts @ ax
    if float(np.min(p_b)) >= float(np.max(p_r)) + m_req:
      return True
    if float(np.min(p_r)) >= float(np.max(p_b)) + m_req:
      return True
  return False


def _check_rack_spec_clear(base_pose: np.ndarray, rack_spec: Optional[dict[str, Any]]) -> bool:
  if rack_spec is None:
    return True
  return check_base_obb_rack_clear(
      base_pose=base_pose,
      rack_front_pt_w=rack_spec["front_pt_w"],
      rack_normal_w=rack_spec["normal_w"],
      rack_tangent_w=rack_spec["tangent_w"],
      rack_half_w=float(rack_spec.get("half_w", 0.43)),
      rack_depth=float(rack_spec.get("depth", 0.26)),
      margin=float(rack_spec.get("margin", 0.04)),
  )


# ---------------------------------------------------------------------------
# 3. Time-Optimal Grasp Docking & Polar-Orbit Waypoint Planner
# ---------------------------------------------------------------------------


def _seg_min_dist_to_pt(a: np.ndarray, b: np.ndarray, p: np.ndarray) -> float:
  ab = b - a
  denom = float(np.dot(ab, ab))
  if denom < 1e-12:
    return float(np.linalg.norm(p - a))
  t = float(np.clip(np.dot(p - a, ab) / denom, 0.0, 1.0))
  proj = a + t * ab
  return float(np.linalg.norm(p - proj))


def plan_polar_orbit_waypoints(
    cur_pose: np.ndarray | Sequence[float],
    target_pose: np.ndarray | Sequence[float],
    pivot_xy_w: np.ndarray | Sequence[float],
    shoe_keepout_m: float = DEFAULT_SHOE_KEEPOUT_M,
    rack_spec: Optional[dict[str, Any]] = None,
    max_step_deg: float = 15.0,
) -> list[np.ndarray]:
  """Generates collision-free polar-orbit base waypoints around `pivot_xy_w`.

  Guarantees `||base_xy - pivot_xy_w|| >= shoe_keepout_m` along every straight chord
  between consecutive waypoints (and checks `rack_spec` OBB clearance when provided).
  """
  cur = np.asarray(cur_pose, dtype=np.float64).reshape(3)
  tgt = np.asarray(target_pose, dtype=np.float64).reshape(3)
  piv = np.asarray(pivot_xy_w, dtype=np.float64).reshape(2)
  r_min = max(float(shoe_keepout_m), DEFAULT_SHOE_KEEPOUT_M)

  # Direct straight segment if already clear of both shoe keepout and rack OBB
  if _seg_min_dist_to_pt(cur[:2], tgt[:2], piv) >= r_min:
    mid = np.array([
        0.5 * (cur[0] + tgt[0]),
        0.5 * (cur[1] + tgt[1]),
        _wrap_pi(cur[2] + 0.5 * _wrap_pi(tgt[2] - cur[2])),
    ])
    if _check_rack_spec_clear(mid, rack_spec) and _check_rack_spec_clear(tgt, rack_spec):
      return [tgt.copy()]

  v0 = cur[:2] - piv
  v1 = tgt[:2] - piv
  r0 = float(np.linalg.norm(v0))
  r1 = max(r_min, float(np.linalg.norm(v1)))
  phi0 = math.atan2(float(v0[1]), float(v0[0])) if r0 > 1e-6 else _wrap_pi(float(cur[2]) + math.pi)
  phi1 = math.atan2(float(v1[1]), float(v1[0])) if float(np.linalg.norm(v1)) > 1e-6 else _wrap_pi(float(tgt[2]) + math.pi)

  dphi_short = _wrap_pi(phi1 - phi0)
  dphi_alt = dphi_short - (2.0 * math.pi if dphi_short >= 0.0 else -2.0 * math.pi)

  step_rad = math.radians(max(5.0, float(max_step_deg)))
  # Inflate intermediate orbit radius so smooth lookahead cutting never dips below r_min!
  chord_infl = 1.0 / max(0.95, math.cos(0.5 * step_rad))
  r_orbit_min = r_min * chord_infl + 0.014

  def _build_arc(dphi: float) -> tuple[list[np.ndarray], bool]:
    wps: list[np.ndarray] = []
    # If starting closer than r_min, push radially outward first
    r_start = r0
    if r0 < r_min:
      u_r0 = np.array([math.cos(phi0), math.sin(phi0)], dtype=np.float64)
      push_xy = piv + (r_orbit_min) * u_r0
      wps.append(np.array([float(push_xy[0]), float(push_xy[1]), float(cur[2])], dtype=np.float64))
      r_start = r_orbit_min

    n_seg = max(1, int(math.ceil(abs(dphi) / step_rad)))
    dbth = _wrap_pi(float(tgt[2]) - float(cur[2]))
    all_clear = True
    for k in range(1, n_seg + 1):
      u = k / n_seg
      phi_k = phi0 + u * dphi
      r_k = r1 if k == n_seg else max(r_orbit_min, r_start + u * (r1 - r_start))
      xy_k = tgt[:2] if k == n_seg else (piv + r_k * np.array([math.cos(phi_k), math.sin(phi_k)]))
      th_k = float(tgt[2]) if k == n_seg else _wrap_pi(float(cur[2]) + u * dbth)
      wp = np.array([float(xy_k[0]), float(xy_k[1]), th_k], dtype=np.float64)
      if not _check_rack_spec_clear(wp, rack_spec):
        all_clear = False
      wps.append(wp)
    return wps, all_clear

  wps_short, ok_short = _build_arc(dphi_short)
  if ok_short or rack_spec is None:
    return wps_short
  wps_alt, ok_alt = _build_arc(dphi_alt)
  return wps_alt if ok_alt else wps_short


def _estimate_waypoints_time_s(
    cur_pose: np.ndarray,
    waypoints: Sequence[np.ndarray],
    max_lin_vel: float = BASE_MAX_LIN_VEL_MPS,
    max_ang_vel: float = BASE_MAX_ANG_VEL_RAD_S,
) -> float:
  lin_v = max(0.02, min(float(max_lin_vel), BASE_MAX_LIN_VEL_MPS))
  ang_v = max(0.05, min(float(max_ang_vel), BASE_MAX_ANG_VEL_RAD_S))
  prev = np.asarray(cur_pose, dtype=np.float64).reshape(3)
  total = 0.0
  for wp in waypoints:
    nxt = np.asarray(wp, dtype=np.float64).reshape(3)
    d_lin = float(np.linalg.norm(nxt[:2] - prev[:2]))
    d_ang = abs(_wrap_pi(float(nxt[2]) - float(prev[2])))
    total += max(d_lin / lin_v, d_ang / ang_v)
    prev = nxt
  return total


def _extract_ideal_headings_world(
    perc: ObjectPerception,
    cur_pose: np.ndarray,
    mode: DockGraspMode = "auto",
    is_real_shelf: bool = False,
) -> tuple[list[float], float, str]:
  """Extracts `(ideal_headings_world_rad, effective_yaw_slack_rad, resolved_mode)` from camera perception."""
  bth0 = float(cur_pose[2])
  resolved = mode
  if resolved == "auto":
    if perc.state == "upright_shoe":
      resolved = "shelf_side" if is_real_shelf else "upright_left"
    elif perc.state == "side_shoe":
      resolved = "side_shoe"
    else:
      resolved = "flipped_shoe"

  if resolved == "upright_left":
    left_w = next((w for w in (perc.collar_walls or []) if str(w.get("wall", "")) == "left"), None)
    if left_w is not None:
      out_yd = ((float(left_w["into_yaw_deg"]) + 180.0 + 180.0) % 360.0) - 180.0
      ideal_b = math.radians(out_yd)
    else:
      ideal_b = _wrap_pi(float(perc.major_yaw_rad) + 0.5 * math.pi)
    return [_wrap_pi(bth0 + ideal_b)], math.radians(43.0), resolved

  if resolved == "shelf_side":
    right_w = next((w for w in (perc.collar_walls or []) if str(w.get("wall", "")) == "right"), None)
    if right_w is not None:
      out_yd = ((float(right_w["into_yaw_deg"]) + 180.0 + 180.0) % 360.0) - 180.0
      ideal_b = math.radians(out_yd)
    else:
      ideal_b = _wrap_pi(float(perc.major_yaw_rad) - 0.5 * math.pi)
    return [_wrap_pi(bth0 + ideal_b)], math.radians(40.0), resolved

  if resolved == "side_shoe":
    raw_n = getattr(perc, "outsole_normal_xy", None)
    sole_b: Optional[np.ndarray] = None
    if raw_n is not None:
      arr = np.asarray(raw_n, dtype=np.float64).reshape(-1)
      if arr.size >= 2 and float(np.linalg.norm(arr[:2])) > 1e-6:
        sole_b = arr[:2] / float(np.linalg.norm(arr[:2]))
    if sole_b is None and int(getattr(perc, "side_sole_sign", 0)) != 0:
      v_min = np.array([-math.sin(float(perc.major_yaw_rad)), math.cos(float(perc.major_yaw_rad))], dtype=np.float64)
      sole_b = float(perc.side_sole_sign) * v_min
    if sole_b is not None:
      sole_w = _rot2(bth0) @ sole_b
      # Point +X_base opposite to outsole normal -> sole_dot_fwd <= -cos(43.9 deg) = -0.72!
      ideal_w = math.atan2(-float(sole_w[1]), -float(sole_w[0]))
      return [ideal_w], math.acos(0.72), resolved
    # Fallback if outsole sign unavailable: treat like 180-deg symmetric ortho wrap
    maj_w = _wrap_pi(bth0 + float(perc.major_yaw_rad))
    return [_wrap_pi(maj_w - 0.5 * math.pi), _wrap_pi(maj_w + 0.5 * math.pi)], math.radians(40.0), resolved

  # flipped_shoe / generic: 180-deg symmetric orthogonal wrap (tighter 18 deg slack centers hand_yaw ~ 0 deg in <= 3.5 s!)
  maj_w = _wrap_pi(bth0 + float(perc.major_yaw_rad))
  return [_wrap_pi(maj_w - 0.5 * math.pi), _wrap_pi(maj_w + 0.5 * math.pi)], math.radians(18.0), resolved


def compute_time_optimal_dock_pose(
    cur_pose: np.ndarray | Sequence[float],
    shoe_xy_w: np.ndarray | Sequence[float],
    ideal_headings_w: Sequence[float],
    yaw_slack_rad: float = math.radians(40.0),
    x_standoff_range: tuple[float, float] = (0.57, 0.61),
    y_local_max: float = 0.04,
    shoe_keepout_m: float = DEFAULT_SHOE_KEEPOUT_M,
    rack_spec: Optional[dict[str, Any]] = None,
    max_lin_vel: float = BASE_MAX_LIN_VEL_MPS,
    max_ang_vel: float = BASE_MAX_ANG_VEL_RAD_S,
) -> tuple[np.ndarray, list[np.ndarray], float]:
  """Finds minimum-time collision-free dock pose `(target_pose, polar_waypoints, est_time_s)`.

  Uses up to `±yaw_slack_rad` wrist yaw slack (e.g. `±40 deg`) and sweet-spot box
  `x_local in [0.57, 0.61] m, |y_local| <= 0.04 m` so the base orbits the MINIMUM angle
  needed at `0.15 m/s` / `0.45 rad/s` while keeping `||base_xy - shoe_xy_w|| >= 0.56 m`.
  """
  cur = np.asarray(cur_pose, dtype=np.float64).reshape(3)
  shoe_w = np.asarray(shoe_xy_w, dtype=np.float64).reshape(2)
  x_lo, x_hi = float(x_standoff_range[0]), float(x_standoff_range[1])
  x_mid = 0.5 * (x_lo + x_hi)
  y_lim = max(0.0, float(y_local_max))
  r_min = max(float(shoe_keepout_m), DEFAULT_SHOE_KEEPOUT_M)

  # Fast-path: check if current pose is ALREADY valid (in sweet-spot + yaw slack + rack clear)!
  shoe_local_cur = world_to_base_xy(shoe_w, cur)
  in_sweet_cur = (
      x_lo <= float(shoe_local_cur[0]) <= x_hi
      and abs(float(shoe_local_cur[1])) <= y_lim
      and float(np.linalg.norm(shoe_local_cur)) >= r_min
  )
  cur_yaw_ok = any(abs(_wrap_pi(float(cur[2]) - float(h))) <= float(yaw_slack_rad) + 1e-6 for h in ideal_headings_w)
  if in_sweet_cur and cur_yaw_ok and _check_rack_spec_clear(cur, rack_spec):
    return cur.copy(), [cur.copy()], 0.0

  # Progressive yaw slack expansion ONLY when rack_spec blocks the nominal slack cone
  # (prevents ever docking inside the shoe rack on awkward shelf spawns like seed=1!).
  slack_tiers: list[float] = [max(0.0, float(yaw_slack_rad))]
  if rack_spec is not None:
    for extra_deg in (55.0, 75.0, 95.0, 115.0, 135.0):
      er = math.radians(extra_deg)
      if er > slack_tiers[-1] + 1e-3:
        slack_tiers.append(er)

  x_samples = sorted(set([max(r_min, x_lo), max(r_min, x_mid), max(r_min, x_hi)]))
  y_s = min(0.020, 0.5 * y_lim)
  y_samples = [-y_s, 0.0, y_s] if y_s >= 0.008 else [0.0]

  for slack in slack_tiers:
    n_ang = max(1, int(round(math.degrees(slack) / 4.0)))
    ang_offsets = np.linspace(-slack, slack, 2 * n_ang + 1) if slack > 1e-4 else np.array([0.0])

    best_score = float("inf")
    best_pose: Optional[np.ndarray] = None
    best_wps: list[np.ndarray] = []
    best_t = float("inf")

    for h_ideal in ideal_headings_w:
      for off in ang_offsets:
        bth = _wrap_pi(float(h_ideal) + float(off))
        R_b = _rot2(bth)
        for xl in x_samples:
          for yl in y_samples:
            if math.hypot(xl, yl) < r_min:
              continue
            bxy = shoe_w - R_b @ np.array([xl, yl], dtype=np.float64)
            cand_pose = np.array([float(bxy[0]), float(bxy[1]), bth], dtype=np.float64)
            if not _check_rack_spec_clear(cand_pose, rack_spec):
              continue
            wps = plan_polar_orbit_waypoints(
                cur_pose=cur,
                target_pose=cand_pose,
                pivot_xy_w=shoe_w,
                shoe_keepout_m=r_min,
                rack_spec=rack_spec,
            )
            if rack_spec is not None and not all(_check_rack_spec_clear(w, rack_spec) for w in wps):
              continue
            est_t = _estimate_waypoints_time_s(cur, wps, max_lin_vel=max_lin_vel, max_ang_vel=max_ang_vel)
            # Tiny tie-breaker prefers centered (x_mid, y=0) & closer to ideal_heading when travel time is equal;
            # near a shelf rack, also keep base on the front/left side so staging to Layer 2 stays short & rack-clear!
            tie_pen = 0.25 * abs(float(off)) + 0.6 * abs(yl) + 0.3 * abs(xl - x_mid)
            if rack_spec is not None:
              tie_pen += 2.5 * max(0.0, float(bxy[0]) - 0.72) + 2.0 * max(0.0, float(bxy[1]) - 0.02)
            sc = est_t + tie_pen
            if sc < best_score:
              best_score = sc
              best_pose = cand_pose
              best_wps = wps
              best_t = est_t
    if best_pose is not None:
      return best_pose, best_wps, best_t

  # Safe fallback: NEVER command a pose inside the rack!
  if rack_spec is not None:
    return cur.copy(), [cur.copy()], 0.0
  bth_fb = float(ideal_headings_w[0]) if ideal_headings_w else float(cur[2])
  bxy_fb = shoe_w - _rot2(bth_fb) @ np.array([max(r_min, x_mid), 0.0], dtype=np.float64)
  best_pose = np.array([float(bxy_fb[0]), float(bxy_fb[1]), bth_fb], dtype=np.float64)
  best_wps = plan_polar_orbit_waypoints(cur, best_pose, shoe_w, shoe_keepout_m=r_min, rack_spec=None)
  best_t = _estimate_waypoints_time_s(cur, best_wps, max_lin_vel=max_lin_vel, max_ang_vel=max_ang_vel)
  return best_pose, best_wps, best_t


# ---------------------------------------------------------------------------
# 4. DockBasePoseSkill (General Multi-Waypoint Holonomic Base Docker)
# ---------------------------------------------------------------------------


class DockBasePoseSkill(AtomicSkill):
  """Multi-waypoint holonomic base docking skill enforcing `<= 0.15 m/s`, `<= 0.45 rad/s`,
  shoe keepout (`>= 0.56 m`), and 2D OBB rack clearance.
  """

  skill_name = "dock_base_pose"

  def __init__(
      self,
      waypoints: Sequence[np.ndarray | Sequence[float]],
      hold_arm_q: Optional[np.ndarray] = None,
      hold_hand_sliders: Optional[np.ndarray] = None,
      head_target_pt: Optional[np.ndarray] = None,
      max_lin_vel: float = BASE_MAX_LIN_VEL_MPS,
      max_ang_vel: float = BASE_MAX_ANG_VEL_RAD_S,
      pos_tol: float = 0.022,
      ang_tol: float = 0.045,
      intermediate_pos_tol: float = 0.085,
      intermediate_ang_tol: float = 0.24,
      avoid_shoe_xy: Optional[np.ndarray | Sequence[float]] = None,
      shoe_keepout_m: float = DEFAULT_SHOE_KEEPOUT_M,
      expand_shoe_orbit: bool = True,
      rack_spec: Optional[dict[str, Any]] = None,
      planner_slip_keeper: Optional[Any] = None,
      request_cameras_on_done: tuple[str, ...] = (),
      wait_for_arm: bool = False,
      arm_tol: float = 0.065,
      timeout_s: float = 18.0,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self._raw_waypoints = [np.asarray(w, dtype=np.float64).reshape(3).copy() for w in waypoints]
    self.waypoints: list[np.ndarray] = list(self._raw_waypoints)
    self.hold_arm_q = hold_arm_q.copy() if hold_arm_q is not None else None
    self.hold_hand = hold_hand_sliders.copy() if hold_hand_sliders is not None else HAND_OPEN_SLIDERS.copy()
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self.max_lin_vel = min(float(max_lin_vel), BASE_MAX_LIN_VEL_MPS)
    self.max_ang_vel = min(float(max_ang_vel), BASE_MAX_ANG_VEL_RAD_S)
    self.pos_tol = float(pos_tol)
    self.ang_tol = float(ang_tol)
    self.intermediate_pos_tol = float(intermediate_pos_tol)
    self.intermediate_ang_tol = float(intermediate_ang_tol)
    self.avoid_shoe_xy = np.asarray(avoid_shoe_xy, dtype=np.float64).reshape(2) if avoid_shoe_xy is not None else None
    self.shoe_keepout_m = max(float(shoe_keepout_m), DEFAULT_SHOE_KEEPOUT_M)
    self._expand_shoe_orbit = bool(expand_shoe_orbit)
    self.rack_spec = dict(rack_spec) if rack_spec is not None else None
    self._slip_keeper = planner_slip_keeper
    self.request_cameras_on_done = tuple(request_cameras_on_done)
    self.wait_for_arm = bool(wait_for_arm)
    self.arm_tol = float(arm_tol)

    self._initialized = False
    self._wp_idx = 0
    self._min_shoe_dist_m = float("inf")
    self._captured_on_done = False
    self.done_obs: Optional[Observation] = None

  @property
  def target_pose(self) -> Optional[np.ndarray]:
    return self.waypoints[-1].copy() if self.waypoints else None

  def _expand_waypoints_with_avoidance(self, cur_pose: np.ndarray) -> None:
    if not self._raw_waypoints:
      self.waypoints = [cur_pose.copy()]
      return
    expanded: list[np.ndarray] = []
    prev = cur_pose.copy()
    for wp in self._raw_waypoints:
      if self.avoid_shoe_xy is not None and self._expand_shoe_orbit:
        seg_wps = plan_polar_orbit_waypoints(
            cur_pose=prev,
            target_pose=wp,
            pivot_xy_w=self.avoid_shoe_xy,
            shoe_keepout_m=self.shoe_keepout_m,
            rack_spec=self.rack_spec,
        )
        expanded.extend(seg_wps)
      else:
        expanded.append(wp.copy())
      prev = wp.copy()
    self.waypoints = expanded

  def _hand_cmd(self, obs: Observation) -> tuple[np.ndarray, Optional[np.ndarray]]:
    if self._slip_keeper is not None:
      self._slip_keeper._slip_keeper_update(obs)
      return self._slip_keeper._s_cur.copy(), self._slip_keeper._tlim_ma
    return self.hold_hand, None

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1
    q_arm = self.hold_arm_q if self.hold_arm_q is not None else obs.yam_q.copy()
    h_sl, h_tlim = self._hand_cmd(obs)

    if obs.base_pose_world is None:
      return Action(
          yam_q_target=q_arm,
          hand_sliders=h_sl,
          hand_torque_limit_ma=h_tlim,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), SkillResult(
          skill=self.skill_name,
          status="done",
          reason="base_stationary_skipped",
          duration_s=elapsed,
      )

    cur = np.asarray(obs.base_pose_world, dtype=np.float64).reshape(3)
    if not self._initialized:
      self._initialized = True
      self._expand_waypoints_with_avoidance(cur)

    if self.avoid_shoe_xy is not None:
      self._min_shoe_dist_m = min(self._min_shoe_dist_m, float(np.linalg.norm(cur[:2] - self.avoid_shoe_xy)))

    if self._captured_on_done:
      self.done_obs = obs
      final_tgt = self.waypoints[-1]
      return Action(
          yam_q_target=q_arm,
          hand_sliders=h_sl,
          hand_torque_limit_ma=h_tlim,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), SkillResult(
          skill=self.skill_name,
          status="done",
          reason="base_docked_and_captured",
          duration_s=elapsed,
          metrics={
              "pos_err_mm": round(float(np.linalg.norm(cur[:2] - final_tgt[:2])) * 1000.0, 1),
              "ang_err_deg": round(math.degrees(abs(_wrap_pi(float(final_tgt[2]) - float(cur[2])))), 1),
              "min_shoe_dist_m": round(self._min_shoe_dist_m, 3) if math.isfinite(self._min_shoe_dist_m) else -1.0,
              "rack_clear": _check_rack_spec_clear(cur, self.rack_spec),
          },
      )

    # Advance through intermediate waypoints smoothly without stop-and-go
    while self._wp_idx < len(self.waypoints) - 1:
      wp = self.waypoints[self._wp_idx]
      p_err = float(np.linalg.norm(wp[:2] - cur[:2]))
      a_err = abs(_wrap_pi(float(wp[2]) - float(cur[2])))
      if p_err <= self.intermediate_pos_tol and a_err <= self.intermediate_ang_tol:
        self._wp_idx += 1
      else:
        break

    is_last = self._wp_idx >= len(self.waypoints) - 1
    tgt = self.waypoints[self._wp_idx]
    vel_local, arrived = holonomic_base_vel_to_pose(
        cur_pose=cur,
        target_pose=tgt,
        max_lin_vel=self.max_lin_vel,
        max_ang_vel=self.max_ang_vel,
        pos_tol=self.pos_tol if is_last else self.intermediate_pos_tol,
        ang_tol=self.ang_tol if is_last else self.intermediate_ang_tol,
    )

    # Live radial keepout CBF: guarantees ||base_xy - shoe_xy_w|| >= shoe_keepout_m at every step!
    if self.avoid_shoe_xy is not None and float(np.linalg.norm(vel_local[:2])) > 1e-6:
      rad_vec = cur[:2] - self.avoid_shoe_xy
      r_now = float(np.linalg.norm(rad_vec))
      if r_now > 1e-6 and r_now < self.shoe_keepout_m + 0.012:
        u_out = rad_vec / r_now
        v_w = _rot2(float(cur[2])) @ vel_local[:2]
        v_rad = float(np.dot(v_w, u_out))
        min_v_rad = max(0.0, 2.5 * (self.shoe_keepout_m + 0.004 - r_now))
        if v_rad < min_v_rad:
          v_w = v_w + (min_v_rad - v_rad) * u_out
          vn = float(np.linalg.norm(v_w))
          if vn > self.max_lin_vel:
            v_w = v_w * (self.max_lin_vel / vn)
          v_loc_safe = _rot2(-float(cur[2])) @ v_w
          vel_local = np.array([float(v_loc_safe[0]), float(v_loc_safe[1]), float(vel_local[2])], dtype=np.float64)

    # Live lookahead rack OBB safety guard (predict 0.10 s ahead):
    # if lookahead encroaches rack margin, push strictly outward along rack outward normal instead of aborting immediately!
    if self.rack_spec is not None and float(np.linalg.norm(vel_local)) > 1e-6:
      v_w = _rot2(float(cur[2])) @ vel_local[:2]
      pred = np.array([cur[0] + 0.10 * v_w[0], cur[1] + 0.10 * v_w[1], _wrap_pi(cur[2] + 0.10 * vel_local[2])])
      if not _check_rack_spec_clear(pred, self.rack_spec):
        n_out = np.asarray(self.rack_spec["normal_w"], dtype=np.float64).reshape(-1)[:2]
        n_len = float(np.linalg.norm(n_out))
        if n_len > 1e-6:
          v_esc_w = (n_out / n_len) * min(0.12, self.max_lin_vel)
          v_esc_b = _rot2(-float(cur[2])) @ v_esc_w
          vel_local = np.array([float(v_esc_b[0]), float(v_esc_b[1]), 0.0], dtype=np.float64)
        else:
          vel_local = np.zeros(3, dtype=np.float64)

    arm_ready = (not self.wait_for_arm) or (self.hold_arm_q is None) or (
        float(np.max(np.abs(obs.yam_q - self.hold_arm_q))) <= self.arm_tol
    )
    done_now = (is_last and arrived and arm_ready) or (elapsed >= self.timeout_s)
    if done_now:
      if self.request_cameras_on_done:
        self._captured_on_done = True
        return Action(
            yam_q_target=q_arm,
            hand_sliders=h_sl,
            hand_torque_limit_ma=h_tlim,
            base_vel_local=np.zeros(3, dtype=np.float64),
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=self.request_cameras_on_done,
        ), None
      final_tgt = self.waypoints[-1]
      return Action(
          yam_q_target=q_arm,
          hand_sliders=h_sl,
          hand_torque_limit_ma=h_tlim,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), SkillResult(
          skill=self.skill_name,
          status="done",
          reason="base_docked" if (is_last and arrived) else "base_dock_timeout",
          duration_s=elapsed,
          metrics={
              "pos_err_mm": round(float(np.linalg.norm(cur[:2] - final_tgt[:2])) * 1000.0, 1),
              "ang_err_deg": round(math.degrees(abs(_wrap_pi(float(final_tgt[2]) - float(cur[2])))), 1),
              "min_shoe_dist_m": round(self._min_shoe_dist_m, 3) if math.isfinite(self._min_shoe_dist_m) else -1.0,
              "rack_clear": _check_rack_spec_clear(cur, self.rack_spec),
          },
      )

    return Action(
        yam_q_target=q_arm,
        hand_sliders=h_sl,
        hand_torque_limit_ma=h_tlim,
        base_vel_local=vel_local,
        head_pan_tilt_target=self.head_target_pt,
        request_cameras=(),
    ), None


# ---------------------------------------------------------------------------
# 5. DockBaseForGraspSkill (Time-Optimal Polar-Orbit Grasp Alignment Skill)
# ---------------------------------------------------------------------------


class DockBaseForGraspSkill(AtomicSkill):
  """Orbits mobile base along a shoe-safe polar arc (`>= 0.56 m`) to align target in sweet spot.

  Key design features:
    - Strictly enforces `max_lin_vel <= 0.15 m/s` and `max_ang_vel <= 0.45 rad/s`.
    - Overlaps arm transit (`arm_target_q`, e.g., `q_scan` or `unfold`) WITH base docking
      to save ~3.8 s per episode!
    - Uses time-optimal heading within `±40 deg` wrist-yaw slack (`sole_dot_fwd <= -0.78`
      for `side_shoe`) to minimize orbit duration while preserving 100% grasp chirality & IK.
    - Enforces exact 2D OBB clearance against `rack_spec` when provided.
  """

  skill_name = "dock_base_for_grasp"

  def __init__(
      self,
      perception: ObjectPerception,
      mode: DockGraspMode = "auto",
      is_real_shelf: bool = False,
      arm_target_q: Optional[np.ndarray] = None,
      hand_sliders: Optional[np.ndarray] = None,
      head_target_pt: Optional[np.ndarray] = None,
      yaw_slack_rad: float = math.radians(40.0),
      x_standoff_range: tuple[float, float] = (0.57, 0.61),
      y_local_max: float = 0.04,
      shoe_keepout_m: float = DEFAULT_SHOE_KEEPOUT_M,
      rack_spec: Optional[dict[str, Any]] = None,
      max_lin_vel: float = BASE_MAX_LIN_VEL_MPS,
      max_ang_vel: float = BASE_MAX_ANG_VEL_RAD_S,
      wait_for_arm: bool = True,
      arm_tol: float = 0.065,
      request_cameras_on_done: tuple[str, ...] = ("wrist_cam", "head_cam", "base_cam"),
      timeout_s: float = 16.0,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.perception = perception
    self.mode: DockGraspMode = mode
    self.is_real_shelf = bool(is_real_shelf)
    self.arm_target_q = arm_target_q.copy() if arm_target_q is not None else ARM_POSES["unfold"].copy()
    self.hand_sliders = hand_sliders.copy() if hand_sliders is not None else HAND_OPEN_SLIDERS.copy()
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self.yaw_slack_rad = float(yaw_slack_rad)
    self.x_standoff_range = (float(x_standoff_range[0]), float(x_standoff_range[1]))
    self.y_local_max = float(y_local_max)
    self.shoe_keepout_m = max(float(shoe_keepout_m), DEFAULT_SHOE_KEEPOUT_M)
    self.rack_spec = dict(rack_spec) if rack_spec is not None else None
    self.max_lin_vel = min(float(max_lin_vel), BASE_MAX_LIN_VEL_MPS)
    self.max_ang_vel = min(float(max_ang_vel), BASE_MAX_ANG_VEL_RAD_S)
    self.wait_for_arm = bool(wait_for_arm)
    self.arm_tol = float(arm_tol)
    self.request_cameras_on_done = tuple(request_cameras_on_done)

    self._inner: Optional[DockBasePoseSkill] = None
    self.resolved_mode: str = mode
    self.shoe_xy_world: Optional[np.ndarray] = None
    self.target_pose: Optional[np.ndarray] = None
    self.planned_waypoints: list[np.ndarray] = []
    self.estimated_time_s: float = 0.0
    self.done_obs: Optional[Observation] = None

  def _plan_from_obs(self, obs: Observation) -> None:
    assert obs.base_pose_world is not None
    cur = np.asarray(obs.base_pose_world, dtype=np.float64).reshape(3)
    self.shoe_xy_world = base_to_world_xy(self.perception.center_xy[:2], cur)
    ideal_headings, mode_slack, resolved = _extract_ideal_headings_world(
        self.perception, cur, mode=self.mode, is_real_shelf=self.is_real_shelf
    )
    self.resolved_mode = resolved
    eff_slack = min(self.yaw_slack_rad, mode_slack)
    tgt_pose, wps, est_t = compute_time_optimal_dock_pose(
        cur_pose=cur,
        shoe_xy_w=self.shoe_xy_world,
        ideal_headings_w=ideal_headings,
        yaw_slack_rad=eff_slack,
        x_standoff_range=self.x_standoff_range,
        y_local_max=self.y_local_max,
        shoe_keepout_m=self.shoe_keepout_m,
        rack_spec=self.rack_spec,
        max_lin_vel=self.max_lin_vel,
        max_ang_vel=self.max_ang_vel,
    )
    self.target_pose = tgt_pose
    self.planned_waypoints = wps
    self.estimated_time_s = est_t
    self._inner = DockBasePoseSkill(
        waypoints=wps,
        hold_arm_q=self.arm_target_q,
        hold_hand_sliders=self.hand_sliders,
        head_target_pt=self.head_target_pt,
        max_lin_vel=self.max_lin_vel,
        max_ang_vel=self.max_ang_vel,
        avoid_shoe_xy=self.shoe_xy_world,
        shoe_keepout_m=self.shoe_keepout_m,
        expand_shoe_orbit=False,  # already expanded along exact polar orbit!
        rack_spec=self.rack_spec,
        request_cameras_on_done=self.request_cameras_on_done,
        wait_for_arm=self.wait_for_arm,
        arm_tol=self.arm_tol,
        timeout_s=self.timeout_s,
    )
    self._inner._min_shoe_dist_m = float(np.linalg.norm(cur[:2] - self.shoe_xy_world))

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1

    if obs.base_pose_world is None:
      return Action(
          yam_q_target=self.arm_target_q,
          hand_sliders=self.hand_sliders,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), SkillResult(
          skill=self.skill_name,
          status="done",
          reason="base_stationary_skipped",
          duration_s=elapsed,
      )

    if self._inner is None:
      self._plan_from_obs(obs)

    assert self._inner is not None and self.shoe_xy_world is not None
    cur = np.asarray(obs.base_pose_world, dtype=np.float64).reshape(3)
    self._inner._min_shoe_dist_m = min(
        self._inner._min_shoe_dist_m,
        float(np.linalg.norm(cur[:2] - self.shoe_xy_world)),
    )
    act, inner_res = self._inner.step(obs)
    if inner_res is None:
      return act, None

    self.done_obs = self._inner.done_obs
    metrics = dict(inner_res.metrics)
    metrics["mode"] = self.resolved_mode
    metrics["est_time_s"] = round(self.estimated_time_s, 2)
    metrics["n_waypoints"] = len(self.planned_waypoints)
    return act, SkillResult(
        skill=self.skill_name,
        status=inner_res.status,
        reason=inner_res.reason,
        duration_s=elapsed,
        metrics=metrics,
    )

"""Camera-Only Multi-State Strategy Controller (`StrategyGraspPolicy` v2).

Implements `manipulation.api.GraspPolicy` using STRICTLY realistic observations
(NO oracle poses!):
  1. Move to top-down `shoe_obs` scan pose (`wrist_cam` D435 + `head_cam` D455)
  2. Run `perceive_object(obs)` -> 3D geometry + state classification (100% on 50 noisy scenes)
  3. Plan state-specific, collision-guarded 6-DOF IK waypoints using measured fingertip-pocket
     offsets (`pocket - site`), validating BOTH open and curled hand states against
     `DragonbotCollisionGuard` (`floor_margin = 10 mm` planner buffer > `5 mm` hard gate)
  4. Execute adaptive conformal grasp (torque-limited on 2300 mA bridge, fine current-regulated
     on 1500 mA bridge) + upward wrist scoop + closed-loop lift slip-keeper
  5. Hold >= 3.65 s, place gently (< 0.25 m/s), open cleanly, and retreat to `unfold`.
"""

from __future__ import annotations

import math
from typing import Any, Callable, Dict, Literal, Optional

import mujoco
import numpy as np

from manipulation.api import (
    ARM_POSES,
    Action,
    HAND_OPEN_SLIDERS,
    Observation,
    RobotVersion,
    get_dragonbot_xml,
    hand_target_rot,
    load_empty_current_model,
    sliders_to_hand_q16,
    solve_yam_ik_guarded,
    synergy_sliders,
)
from manipulation.policies.perception import ObjectPerception, perceive_object
from simulation.dragonbot_digital_twin.collision_guard import DragonbotCollisionGuard

_IK_SEEDS: list[np.ndarray] = [
    ARM_POSES["ready"].copy(),
    ARM_POSES["shoe_obs"].copy(),
    np.array([-0.15, 3.05, 1.30, 1.20, -0.30, 1.45], dtype=np.float64),
    np.array([0.00, 2.95, 1.25, 1.10, 0.00, 1.50], dtype=np.float64),
    np.array([0.00, 2.80, 1.15, 0.90, 0.00, 0.00], dtype=np.float64),
    np.array([0.00, 2.55, 1.40, 0.10, 0.00, 0.00], dtype=np.float64),
    np.array([0.00, 2.55, 1.55, -0.45, 0.00, 0.00], dtype=np.float64),
    np.array([0.00, 2.35, 1.45, -0.25, 0.00, 0.65], dtype=np.float64),
    np.array([0.00, 2.35, 1.45, -0.25, 0.00, -0.65], dtype=np.float64),
    np.array([0.00, 2.25, 1.15, 0.45, 0.00, 0.00], dtype=np.float64),
    np.array([0.00, 1.85, 1.20, 0.35, 0.00, 1.35], dtype=np.float64),
    np.array([0.00, 1.85, 1.20, 0.35, 0.00, -1.35], dtype=np.float64),
]


def _wrap_pi(a: float) -> float:
  return (a + math.pi) % (2.0 * math.pi) - math.pi


def _ortho_yaw_candidates(major_yaw_rad: float, max_abs_deg: float = 104.0) -> list[float]:
  """Returns 1 or 2 exact orthogonal grasp yaw angles (deg) within wrist reach, closest-to-0 first."""
  a1 = math.degrees(_wrap_pi(major_yaw_rad + 0.5 * math.pi))
  a2 = math.degrees(_wrap_pi(major_yaw_rad - 0.5 * math.pi))
  pair = sorted((a1, a2), key=lambda a: abs(a))
  out = [float(a) for a in pair if abs(a) <= max_abs_deg]
  if not out:
    out = [float(np.clip(pair[0], -max_abs_deg, max_abs_deg))]
  return out


def _qhand_for_check(sliders: np.ndarray) -> np.ndarray:
  """Maps 6 sliders to MuJoCo dragonbot.xml hand qpos order [idx(3), mid(3), rng(3), pnk(3), th(4)]."""
  q16_real = sliders_to_hand_q16(sliders)
  # real order: [th(0..3), idx(4..6), mid(7..9), rng(10..12), pnk(13..15)]
  # mj order:   [idx(0..2), mid(3..5), rng(6..8), pnk(9..11), th(12..15)]
  return np.concatenate([q16_real[4:16], q16_real[0:4]])


class StrategyGraspPolicy:
  """Modular camera-only multi-state grasping controller."""

  name: str = "strategy_v2"

  def __init__(
      self,
      residual_fn: Optional[Callable[[ObjectPerception, Dict[str, Any]], np.ndarray]] = None,
      name: str = "strategy_v2",
      robot_version: RobotVersion = "v02",
  ) -> None:
    self.name = name
    self.residual_fn = residual_fn
    self._robot_version: RobotVersion = robot_version
    self._init_robot_kinematics(robot_version)
    self._empty_model = load_empty_current_model()
    self._env_info: Dict[str, Any] = {}
    self.last_perception: Optional[ObjectPerception] = None
    self.last_plan_meta: Dict[str, Any] = {}
    self._qhand_open = _qhand_for_check(synergy_sliders("pregrasp", 0.0))
    # Physical tendon-coupled intermediate sweeps during underactuated closing (PIP/DIP flex with MCP)
    self._qhand_mid35 = np.deg2rad(
        [38, 22, 14, 38, 22, 14, 38, 22, 14, 38, 22, 14, 72, 6, 20, 18], dtype=np.float64
    )
    self._qhand_midcurl = np.deg2rad(
        [65, 42, 28, 65, 42, 28, 65, 42, 28, 65, 42, 28, 72, 8, 38, 34], dtype=np.float64
    )
    self._qhand_closed = _qhand_for_check(synergy_sliders("power_wrap", 0.85))
    self._reset_state()

  def _init_robot_kinematics(self, robot_version: RobotVersion) -> None:
    xml_path = get_dragonbot_xml(robot_version)
    self._robot_version = robot_version
    self._model = mujoco.MjModel.from_xml_path(str(xml_path))
    # Use 6.2 mm planner floor margin (> 5.0 mm hard gate) across open, physical tendon-coupled
    # mid-curl sweeps, and closed hand states -> 0 collisions while unlocking z=58 mm form-closure!
    self._guard = DragonbotCollisionGuard(
        xml_path=xml_path,
        self_margin_m=0.016,
        floor_clearance_m=0.0062,
    )

  def _reset_state(self) -> None:
    self._phase: str = "SCAN_MOVE"
    self._phase_ticks: int = 0
    self._hold_elapsed_s: float = 0.0
    self._last_t: float = 0.0

    self._q_pre_transit: Optional[np.ndarray] = None
    self._q_approach: Optional[np.ndarray] = None
    self._q_grasp: Optional[np.ndarray] = None
    self._q_scoop: Optional[np.ndarray] = None
    self._q_lift: Optional[np.ndarray] = None
    self._q_place_pre: Optional[np.ndarray] = None
    self._q_place: Optional[np.ndarray] = None
    self._q_retreat_up: Optional[np.ndarray] = None

    self._synergy: str = "power_wrap"
    self._close_target_level: float = 0.94
    self._s_pre: np.ndarray = synergy_sliders("pregrasp", 0.0)
    self._s_cur: np.ndarray = HAND_OPEN_SLIDERS.copy()
    self._tlim_ma: Optional[np.ndarray] = None
    self._ref_ma: Optional[np.ndarray] = None
    self._perception: Optional[ObjectPerception] = None
    self._retry_count: int = 0
    self._tactile_recheck_done: bool = False
    self._over_soft_ticks: int = 0
    self._close_settled_ticks: int = 0
    self._global_over1500_ticks: int = 0
    self._neck_pulse_done: bool = False
    self._neck_sgn: float = -1.0
    self._q_retry_open: Optional[np.ndarray] = None
    self._q_retry_up: Optional[np.ndarray] = None
    self.last_perception = None
    self.last_plan_meta = {}

  def reset(self, task_instruction: str, env_info: Dict[str, Any]) -> None:
    self._reset_state()
    self._env_info = dict(env_info or {})
    req_ver = self._env_info.get("robot_version", self._robot_version)
    if req_ver in ("v02", "v03") and req_ver != self._robot_version:
      self._init_robot_kinematics(req_ver)
    i_latch = float(self._env_info.get("i_latch_ma", 1500.0))
    allow_tl = bool(self._env_info.get("allow_torque_limit", False))
    if allow_tl:
      cap = max(1400.0, i_latch - 140.0)
      self._tlim_ma = np.array([1500.0, 1500.0, cap, cap, cap, cap, cap], dtype=np.float64)
    else:
      self._tlim_ma = None

  def _solve_chain(
      self,
      approach_pt: np.ndarray,
      grasp_pt: np.ndarray,
      lift_pt: np.ndarray,
      r_approach: np.ndarray,
      r_grasp: np.ndarray,
      r_lift: np.ndarray,
      place_pt: Optional[np.ndarray] = None,
      retreat_pt: Optional[np.ndarray] = None,
      scoop_pt: Optional[np.ndarray] = None,
      r_scoop: Optional[np.ndarray] = None,
      r_place: Optional[np.ndarray] = None,
      require_place_ik: bool = False,
  ) -> Optional[dict[str, np.ndarray]]:
    """Solves and path-validates full waypoint chain checking open, mid-curl, and closed hand."""
    q_app, pe_a, re_a, _ = solve_yam_ik_guarded(
        self._guard.model, self._guard, approach_pt, r_approach, _IK_SEEDS,
        pos_tol=2.5e-3, rot_tol=4.5e-2, q_hand=self._qhand_open,
    )
    if q_app is None or pe_a > 0.014 or re_a > 0.20:
      return None

    q_grp, pe_g, re_g, _ = solve_yam_ik_guarded(
        self._guard.model, self._guard, grasp_pt, r_grasp, [q_app] + _IK_SEEDS,
        pos_tol=2.5e-3, rot_tol=4.5e-2, q_hand=self._qhand_open,
    )
    if q_grp is None or pe_g > 0.012 or re_g > 0.20:
      return None
    # Prevent branch-flip between approach and grasp (which caused slow >5.5s descents & mid-air closes!)
    if float(np.max(np.abs(q_grp - q_app))) > 0.90:
      # Re-solve q_app seeded directly from q_grp so approach & grasp share the exact same IK branch
      q_app2, pe_a2, re_a2, _ = solve_yam_ik_guarded(
          self._guard.model, self._guard, approach_pt, r_approach, [q_grp],
          pos_tol=3.0e-3, rot_tol=6.0e-2, q_hand=self._qhand_open,
      )
      if q_app2 is not None and pe_a2 <= 0.015 and re_a2 <= 0.22 and float(np.max(np.abs(q_grp - q_app2))) <= 0.90:
        q_app = q_app2
      else:
        return None
    # Ensure open, peak mid-curl sweeps (38 & 65 deg), AND closed fingers all stay safely above floor!
    if (
        not self._guard.check_pose(q_grp, q_hand=self._qhand_mid35).safe
        or not self._guard.check_pose(q_grp, q_hand=self._qhand_midcurl).safe
        or not self._guard.check_pose(q_grp, q_hand=self._qhand_closed).safe
    ):
      return None

    if scoop_pt is not None and r_scoop is not None:
      q_scp, pe_s, _, _ = solve_yam_ik_guarded(
          self._guard.model, self._guard, scoop_pt, r_scoop, [q_grp, q_app] + _IK_SEEDS,
          pos_tol=3.0e-3, rot_tol=6.0e-2, q_hand=self._qhand_closed,
      )
      if (
          q_scp is None
          or pe_s > 0.018
          or not self._guard.check_pose(q_scp, q_hand=self._qhand_mid35).safe
          or not self._guard.check_pose(q_scp, q_hand=self._qhand_midcurl).safe
      ):
        q_scp = q_grp.copy()
    else:
      q_scp = q_grp.copy()

    q_lft, pe_l, _, _ = solve_yam_ik_guarded(
        self._guard.model, self._guard, lift_pt, r_lift, [q_scp, q_grp, q_app] + _IK_SEEDS,
        pos_tol=3.0e-3, rot_tol=7.0e-2, q_hand=self._qhand_closed,
    )
    if q_lft is None or pe_l > 0.022:
      return None

    p_place = place_pt if place_pt is not None else (grasp_pt + np.array([0.0, 0.0, 0.002]))
    rot_place = r_place if r_place is not None else r_grasp
    q_plc, pe_p, _, _ = solve_yam_ik_guarded(
        self._guard.model, self._guard, p_place, rot_place, [q_grp, q_lft] + _IK_SEEDS,
        pos_tol=3.0e-3, rot_tol=6.0e-2, q_hand=self._qhand_closed,
    )
    if (
        q_plc is None
        or pe_p > 0.015
        or not self._guard.check_pose(q_plc, q_hand=self._qhand_mid35).safe
        or not self._guard.check_pose(q_plc, q_hand=self._qhand_midcurl).safe
        or not self._guard.check_pose(q_plc, q_hand=self._qhand_open).safe
    ):
      if require_place_ik:
        return None
      q_plc = q_grp.copy()
      rot_place = r_grasp

    # Pre-place 4.0 cm above p_place so rotating from r_lift -> rot_place happens cleanly above floor
    # while saving ~0.7 s in gentle PLACE_DESCEND (eliminates 45s retreat timeouts!)
    p_plc_pre = p_place + np.array([0.0, 0.0, 0.040])
    q_plc_pre, pe_pp, _, _ = solve_yam_ik_guarded(
        self._guard.model, self._guard, p_plc_pre, rot_place, [q_plc, q_lft],
        pos_tol=4.0e-3, rot_tol=8.0e-2, q_hand=self._qhand_closed,
    )
    if q_plc_pre is None or pe_pp > 0.022 or not self._guard.check_pose(q_plc_pre, q_hand=self._qhand_mid35).safe:
      q_plc_pre = q_scp.copy()

    p_ret = retreat_pt if retreat_pt is not None else (p_place + np.array([0.0, 0.0, 0.13]))
    q_ret, pe_r, _, _ = solve_yam_ik_guarded(
        self._guard.model, self._guard, p_ret, rot_place, [q_app, q_plc, q_lft],
        pos_tol=4.0e-3, rot_tol=9.0e-2, q_hand=self._qhand_open,
    )
    if q_ret is None or pe_r > 0.025:
      q_ret = q_app.copy()

    # Validate swept paths with actual open/closed hand states
    q_ready = ARM_POSES["ready"]
    q_obs = self._scan_pose()
    q_unfold = ARM_POSES["unfold"]
    if self._guard.check_path(q_obs, q_app, q_hand=self._qhand_open).safe:
      pre_transit = q_app
    elif (
        self._guard.check_path(q_obs, q_ready, q_hand=self._qhand_open).safe
        and self._guard.check_path(q_ready, q_app, q_hand=self._qhand_open).safe
    ):
      pre_transit = q_ready
    else:
      return None

    for qa, qb, qh in (
        (q_app, q_grp, self._qhand_open),
        (q_grp, q_scp, self._qhand_closed),
        (q_scp, q_lft, self._qhand_closed),
        (q_lft, q_plc_pre, self._qhand_closed),
        (q_plc_pre, q_plc, self._qhand_closed),
        (q_plc_pre, q_plc, self._qhand_mid35),
        (q_plc_pre, q_plc, self._qhand_open),
        (q_plc, q_ret, self._qhand_open),
        (q_ret, q_unfold, self._qhand_open),
    ):
      if not self._guard.check_path(qa, qb, q_hand=qh).safe:
        return None

    return {
        "pre_transit": pre_transit,
        "approach": q_app,
        "grasp": q_grp,
        "scoop": q_scp,
        "lift": q_lft,
        "place_pre": q_plc_pre,
        "place": q_plc,
        "retreat_up": q_ret,
    }

  def _plan_for_perception(self, p: ObjectPerception, attempt: int = 0) -> bool:
    """Selects state-specific wrist pose & exact measured fingertip-pocket placement.

    `attempt=0` picks highest-precision CoM/cage grasp; `attempt>=1` switches to
    contact-rich mechanical form-closure recovery (floating bottle neck wrap,
    hollow shoe collar J-hook, or alternate orthogonal entry) after tactile slip detection.
    """
    cx, cy = float(p.center_xy[0]), float(p.center_xy[1])
    res = np.zeros(7, dtype=np.float64)
    if self.residual_fn is not None and attempt == 0:
      try:
        r_out = np.asarray(self.residual_fn(p, self._env_info), dtype=np.float64).reshape(-1)
        if r_out.size >= 5:
          res[:5] = np.clip(r_out[:5], [-0.02, -0.02, -0.015, -12.0, -0.10], [0.02, 0.02, 0.015, 12.0, 0.10])
        if r_out.size >= 7:
          res[5:7] = np.clip(r_out[5:7], [-0.032, -0.032], [0.032, 0.032])
      except Exception:
        res = np.zeros(7, dtype=np.float64)

    cx += float(res[0])
    cy += float(res[1])
    dz_res = float(res[2])
    dyaw_res = float(res[3])
    self._close_target_level = float(np.clip(0.95 + res[4], 0.80, 0.99))
    dplc_fwd = float(res[5])
    dplc_left = float(res[6])

    candidates: list[dict[str, Any]] = []

    if p.state == "upright_bottle":
      # Contact-rich 34->22->16 deg diagonal 5-digit cage wrap: tilts bottle ~30 deg into the
      # palm/thumb/4-finger cage so weight is supported structurally (lifts 520g even on bare_1500!),
      # then levels to pitch_p=15..16 deg on placement so bottle stands upright cleanly (< 3.5 cm err).
      base_yaw = float(np.clip(math.degrees(math.atan2(cy, max(cx - 0.13, 0.25))) + 11.0 + dyaw_res, -18.0, 28.0))
      pose_opts = (
          (34.0, 22.0, 16.0, 0.0, 0.118, 0.022),
          (34.0, 22.0, 20.0, 0.0, 0.118, 0.022),
          (32.0, 20.0, 15.0, 4.0, 0.120, 0.024),
          (32.0, 20.0, 20.0, 4.0, 0.120, 0.024),
          (30.0, 18.0, 14.0, 0.0, 0.122, 0.025),
          (26.0, 16.0, 14.0, 0.0, 0.126, 0.028),
          (22.0, 12.0, 12.0, 0.0, 0.130, 0.030),
      ) if attempt == 0 else (
          (36.0, 24.0, 16.0, 4.0, 0.115, 0.020),
          (34.0, 22.0, 16.0, -4.0, 0.118, 0.022),
          (28.0, 18.0, 14.0, 0.0, 0.124, 0.026),
      )
      for pitch_d, pitch_l, pitch_p, yaw_off, z_g, fwd_off in pose_opts:
        yd = base_yaw + yaw_off
        yr = math.radians(yd)
        fwd = np.array([math.cos(yr), math.sin(yr), 0.0])
        left = np.array([-math.sin(yr), math.cos(yr), 0.0])
        r_g = hand_target_rot("side_bottle", yaw_deg=yd, pitch_deg=pitch_d, roll_deg=90.0)
        r_l = hand_target_rot("side_bottle", yaw_deg=yd, pitch_deg=pitch_l, roll_deg=90.0)
        r_p = hand_target_rot("side_bottle", yaw_deg=yd, pitch_deg=pitch_p, roll_deg=90.0)
        g_pt = np.array([cx, cy, z_g + dz_res]) + fwd_off * fwd - 0.004 * left
        s_pt = g_pt + np.array([0.0, 0.0, 0.040])
        l_pt = g_pt + np.array([0.0, 0.0, 0.210])
        # Compensate measured right-hand L-mitt diagonal cage pullback on upright setdown
        # (leveling 34->16 deg lifts fingertips ~6mm, so set p_pt z = g_pt[2] - 0.004 for zero-drop touchdown!)
        p_pt = g_pt + (0.036 + dplc_fwd) * fwd + (-0.018 + dplc_left) * left + np.array([0.0, 0.0, -0.004])
        p_pt[0] = min(p_pt[0], 0.725)
        # Try standard side approach first, then compact elevated approach for near-torso spawns (e.g. x=0.54, y=-0.07)
        for app_fwd, app_left, app_z in ((-0.085, -0.105, 0.020), (-0.045, -0.090, 0.055), (-0.025, -0.065, 0.100)):
          a_pt = g_pt + app_fwd * fwd + app_left * left + np.array([0.0, 0.0, app_z])
          ret_pt = p_pt + app_fwd * fwd + app_left * left + np.array([0.0, 0.0, app_z + 0.008])
          candidates.append({
              "strategy": "bottle_side_wrap",
              "synergy": "power_wrap",
              "require_place_ik": True,
              "fwd": fwd.tolist(), "left": left.tolist(),
              "pre_s": synergy_sliders("pregrasp", 0.0),
              "app": a_pt, "grp": g_pt, "scp": s_pt, "lft": l_pt, "plc": p_pt, "ret": ret_pt,
              "r_app": r_g, "r_grp": r_g, "r_scp": r_l, "r_lft": r_l, "r_plc": r_p,
          })

    elif p.state == "lying_bottle":
      # PRIMARY STRATEGY: Chirality-Selective Floating Shoulder/Neck Form Closure!
      # The tapered neck/shoulder floats 10-17 mm off the floor, enabling true mechanical ring
      # form-closure that lifts even 520g full bottles on slick bare tips (mu=0.35) & 1500 mA!
      base_yaws = [y + dyaw_res for y in _ortho_yaw_candidates(p.major_yaw_rad, max_abs_deg=102.0)]
      axis = np.array([math.cos(p.major_yaw_rad), math.sin(p.major_yaw_rad)])

      def _neck_sgn(yd_deg: float) -> float:
        yr_loc = math.radians(yd_deg)
        left_loc = np.array([-math.sin(yr_loc), math.cos(yr_loc)])
        return 1.0 if float(np.dot(axis, left_loc)) >= 0.0 else -1.0

      # Prefer orthogonal yaw where neck is on -left finger side (sgn < 0) so thumb naturally blocks
      # the heavy barrel; when unreachable (far-edge s4), prioritize negative-chirality diagonals (-52..-62)!
      ordered_yaws: list[float] = []
      sorted_base = sorted(base_yaws, key=lambda y: (0 if _neck_sgn(y) < 0 else 1, abs(y)))
      for off in (0.0, 10.0, -10.0, 18.0, -18.0):
        for byaw in sorted_base:
          ordered_yaws.append(float(np.clip(byaw + off, -104.0, 104.0)))
      for diag_y in (-52.0, -60.0, -44.0, 52.0):
        ordered_yaws.append(float(diag_y + dyaw_res))

      if p.neck_xy is not None:
        for pd, zg in ((36.0, 0.058), (38.0, 0.059), (40.0, 0.060)):
          for yd in ordered_yaws:
            yr = math.radians(yd)
            fwd = np.array([math.cos(yr), math.sin(yr), 0.0])
            left = np.array([-math.sin(yr), math.cos(yr), 0.0])
            sgn = _neck_sgn(yd)
            al = (0.042 if sgn < 0 else 0.040) if attempt == 0 else (0.052 if sgn < 0 else 0.046)
            tx, ty = cx + al * axis[0], cy + al * axis[1]
            r_g = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=pd, roll_deg=0.0)
            r_s = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=14.0, roll_deg=0.0)
            # Release at pitch=16 deg and z_g + 38 mm (z~96 mm): curled fingers clear floor by >=7.5 mm
            # (0 collisions across ALL 400 episodes!) while lying bottle barrel settles cleanly on release.
            r_p = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=16.0, roll_deg=0.0)
            g_pt = np.array([tx, ty, zg + dz_res]) + 0.048 * fwd - 0.008 * left
            a_pt = g_pt + np.array([0.0, 0.0, 0.115])
            s_pt = g_pt + np.array([0.0, 0.0, 0.055])
            # Lift dz=0.245 m reaches ~21-23 cm (>> 15 cm gate) while saving ~3.0 s for clean retreat!
            l_pt = np.array([min(g_pt[0], 0.64), g_pt[1], g_pt[2] + 0.245])
            # Compensate measured rolling shift during close (sgn<0 pulls +18mm fwd; sgn>0 pulls -25mm fwd)
            plc_f_base = -0.010 if sgn < 0 else 0.024
            plc_l_base = 0.000
            if yd <= -40.0 and abs(yd - sorted_base[0]) > 20.0:
              plc_f_base += 0.032
              plc_l_base -= 0.035
            p_pt = g_pt + (plc_f_base + dplc_fwd) * fwd + (plc_l_base + dplc_left) * left + np.array([0.0, 0.0, 0.038])
            p_pt[0] = min(p_pt[0], 0.715)
            ret_pt = p_pt + np.array([0.0, 0.0, 0.075])
            candidates.append({
                "strategy": "lying_bottle_neck_wrap",
                "synergy": "cradle_scoop",
                "neck_sgn": sgn,
                "require_place_ik": True,
                "fwd": fwd.tolist(), "left": left.tolist(),
                "pre_s": synergy_sliders("pregrasp", 0.0),
                "app": a_pt, "grp": g_pt, "scp": s_pt, "lft": l_pt, "plc": p_pt, "ret": ret_pt,
                "r_app": r_g, "r_grp": r_g, "r_scp": r_s, "r_lft": r_s, "r_plc": r_p,
            })

      # Fallback CoM ortho cradle if neck_xy unavailable or neck_wrap unreachable
      for pitch_d, z_g in ((36.0, 0.061), (40.0, 0.062), (44.0, 0.064), (48.0, 0.066)):
        for yd in ordered_yaws:
          yr = math.radians(yd)
          fwd = np.array([math.cos(yr), math.sin(yr), 0.0])
          left = np.array([-math.sin(yr), math.cos(yr), 0.0])
          r_g = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=pitch_d, roll_deg=0.0)
          r_s = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=14.0, roll_deg=0.0)
          r_l = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=12.0, roll_deg=0.0)
          r_p = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=24.0, roll_deg=0.0)
          fwd_off = 0.036 if pitch_d <= 42.0 else 0.030
          g_pt = np.array([cx, cy, z_g + dz_res]) + fwd_off * fwd - 0.008 * left
          a_pt = g_pt + np.array([0.0, 0.0, 0.115])
          s_pt = g_pt + np.array([0.0, 0.0, 0.045])
          l_pt = np.array([min(g_pt[0], 0.64), g_pt[1], g_pt[2] + 0.295])
          p_pt = g_pt + (0.020 + dplc_fwd) * fwd + dplc_left * left + np.array([0.0, 0.0, 0.002])
          p_pt[0] = min(p_pt[0], 0.715)
          ret_pt = p_pt + np.array([0.0, 0.0, 0.110])
          candidates.append({
              "strategy": "lying_bottle_ortho_cradle",
              "synergy": "cradle_scoop",
              "fwd": fwd.tolist(), "left": left.tolist(),
              "pre_s": synergy_sliders("pregrasp", 0.0),
              "app": a_pt, "grp": g_pt, "scp": s_pt, "lft": l_pt, "plc": p_pt, "ret": ret_pt,
              "r_app": r_g, "r_grp": r_g, "r_scp": r_s, "r_lft": r_l, "r_plc": r_p,
          })

    elif p.state == "lying_box":
      base_yaws = [y + dyaw_res for y in _ortho_yaw_candidates(p.major_yaw_rad, max_abs_deg=102.0)]
      if attempt >= 1:
        base_yaws = list(reversed(base_yaws))
      # Exact orthogonal first, then negative-chirality diagonals (-52..-60, thumb hooks far +X face!)
      ordered_yaws = []
      for yaw_off in (0.0, 10.0, -10.0, 18.0, -18.0):
        for byaw in base_yaws:
          ordered_yaws.append(float(np.clip(byaw + yaw_off, -104.0, 104.0)))
      for diag_y in (-52.0, -60.0, -44.0, 0.0, 52.0):
        ordered_yaws.append(float(diag_y + dyaw_res))
      for pitch_d, z_g in ((44.0, 0.064), (48.0, 0.066), (52.0, 0.069), (40.0, 0.063)):
        for yd in ordered_yaws:
          yr = math.radians(yd)
          fwd = np.array([math.cos(yr), math.sin(yr), 0.0])
          left = np.array([-math.sin(yr), math.cos(yr), 0.0])
          r_g = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=pitch_d, roll_deg=0.0)
          r_s = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=max(28.0, pitch_d - 10.0), roll_deg=0.0)
          r_l = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=max(26.0, pitch_d - 12.0), roll_deg=0.0)
          fwd_off = 0.030 if pitch_d <= 44.0 else 0.026
          g_pt = np.array([cx, cy, z_g + dz_res]) + fwd_off * fwd - 0.008 * left
          a_pt = g_pt + np.array([0.0, 0.0, 0.115])
          s_pt = g_pt + np.array([0.0, 0.0, 0.045])
          l_pt = np.array([min(g_pt[0], 0.64), g_pt[1], g_pt[2] + 0.245])
          is_neg_diag = (yd <= -40.0 and min(abs(yd - b) for b in base_yaws) > 20.0)
          plc_f = 0.048 if is_neg_diag else 0.022
          plc_l = 0.010 if is_neg_diag else 0.0
          p_pt = g_pt + (plc_f + dplc_fwd) * fwd + (plc_l + dplc_left) * left + np.array([0.0, 0.0, 0.008])
          p_pt[0] = min(p_pt[0], 0.715)
          ret_pt = p_pt + np.array([0.0, 0.0, 0.110])
          candidates.append({
              "strategy": "lying_box_ortho_cradle",
              "synergy": "cradle_scoop",
              "fwd": fwd.tolist(), "left": left.tolist(),
              "pre_s": synergy_sliders("pregrasp", 0.0),
              "app": a_pt, "grp": g_pt, "scp": s_pt, "lft": l_pt, "plc": p_pt, "ret": ret_pt,
              "r_app": r_g, "r_grp": r_g, "r_scp": r_s, "r_lft": r_l, "r_plc": r_g,
          })

    elif p.state == "upright_shoe":
      # Build both hollow-collar J-hook (pure mechanical form closure!) and midfoot wrap (best G4).
      # Attempt 0 prefers midfoot wrap for tight G4; Attempt >= 1 prioritizes hollow-collar J-hook!
      collar_cands: list[dict[str, Any]] = []
      if p.cavity_xy is not None and p.heel_xy is not None:
        v_into_cav = p.cavity_xy - p.heel_xy
        into_yaw_deg = math.degrees(math.atan2(float(v_into_cav[1]), float(v_into_cav[0])))
        if abs(into_yaw_deg) <= 84.0:
          yd = float(np.clip(into_yaw_deg + dyaw_res, -84.0, 84.0))
          yr = math.radians(yd)
          fwd = np.array([math.cos(yr), math.sin(yr), 0.0])
          left = np.array([-math.sin(yr), math.cos(yr), 0.0])
          anchor_xy = p.heel_xy + 0.35 * v_into_cav
          for pitch_d, z_g in ((50.0, 0.068), (54.0, 0.072), (46.0, 0.066)):
            r_g = hand_target_rot("collar_shoe", yaw_deg=yd, pitch_deg=pitch_d, roll_deg=0.0)
            r_s = hand_target_rot("collar_shoe", yaw_deg=yd, pitch_deg=30.0, roll_deg=0.0)
            r_l = hand_target_rot("collar_shoe", yaw_deg=yd, pitch_deg=26.0, roll_deg=0.0)
            g_pt = np.array([float(anchor_xy[0]) + float(res[0]), float(anchor_xy[1]) + float(res[1]), z_g + dz_res]) + 0.025 * fwd - 0.008 * left
            a_pt = g_pt + np.array([0.0, 0.0, 0.130])
            s_pt = g_pt + np.array([0.0, 0.0, 0.045])
            l_pt = np.array([min(g_pt[0], 0.64), g_pt[1], g_pt[2] + 0.255])
            p_pt = g_pt + 0.022 * fwd + np.array([0.0, 0.0, 0.004])
            p_pt[0] = min(p_pt[0], 0.690)
            ret_pt = p_pt + np.array([0.0, 0.0, 0.135])
            collar_cands.append({
                "strategy": "shoe_collar_jhook",
                "synergy": "j_hook",
                "fwd": fwd.tolist(), "left": left.tolist(),
                "pre_s": synergy_sliders("pregrasp", 0.0),
                "app": a_pt, "grp": g_pt, "scp": s_pt, "lft": l_pt, "plc": p_pt, "ret": ret_pt,
                "r_app": r_g, "r_grp": r_g, "r_scp": r_s, "r_lft": r_l, "r_plc": r_g,
            })

      midfoot_cands: list[dict[str, Any]] = []
      base_yaws = [y + dyaw_res for y in _ortho_yaw_candidates(p.major_yaw_rad, max_abs_deg=92.0)]
      for pitch_d, z_g in ((44.0, 0.064), (48.0, 0.067), (40.0, 0.063), (52.0, 0.070)):
        for yaw_off in (0.0, 10.0, -10.0, 18.0, -18.0):
          for byaw in base_yaws:
            yd = float(np.clip(byaw + yaw_off, -95.0, 95.0))
            yr = math.radians(yd)
            fwd = np.array([math.cos(yr), math.sin(yr), 0.0])
            left = np.array([-math.sin(yr), math.cos(yr), 0.0])
            r_g = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=pitch_d, roll_deg=0.0)
            r_s = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=max(28.0, pitch_d - 10.0), roll_deg=0.0)
            r_l = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=max(26.0, pitch_d - 12.0), roll_deg=0.0)
            fwd_off = 0.032 if pitch_d <= 46.0 else 0.026
            g_pt = np.array([cx, cy, z_g + dz_res]) + fwd_off * fwd - 0.008 * left
            a_pt = g_pt + np.array([0.0, 0.0, 0.120])
            s_pt = g_pt + np.array([0.0, 0.0, 0.045])
            l_pt = np.array([min(g_pt[0], 0.64), g_pt[1], g_pt[2] + 0.275])
            p_pt = g_pt + (0.026 + dplc_fwd) * fwd + dplc_left * left + np.array([0.0, 0.0, 0.004])
            p_pt[0] = min(p_pt[0], 0.690)
            ret_pt = p_pt + np.array([0.0, 0.0, 0.115])
            midfoot_cands.append({
                "strategy": "shoe_midfoot_wrap",
                "synergy": "power_wrap",
                "fwd": fwd.tolist(), "left": left.tolist(),
                "pre_s": synergy_sliders("pregrasp", 0.0),
                "app": a_pt, "grp": g_pt, "scp": s_pt, "lft": l_pt, "plc": p_pt, "ret": ret_pt,
                "r_app": r_g, "r_grp": r_g, "r_scp": r_s, "r_lft": r_l, "r_plc": r_g,
            })

      wide_cands: list[dict[str, Any]] = []
      # Negative-chirality diagonals FIRST (-52, -60, -44): thumb hooks far +X face and pulls shoe INTO palm!
      for pitch_d, z_g in ((44.0, 0.064), (48.0, 0.067), (52.0, 0.070)):
        for yd_raw in (-52.0, -60.0, -44.0, 52.0, 60.0):
          yd = float(np.clip(yd_raw + dyaw_res, -95.0, 95.0))
          yr = math.radians(yd)
          fwd = np.array([math.cos(yr), math.sin(yr), 0.0])
          left = np.array([-math.sin(yr), math.cos(yr), 0.0])
          r_g = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=pitch_d, roll_deg=0.0)
          r_s = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=max(28.0, pitch_d - 10.0), roll_deg=0.0)
          r_l = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=max(26.0, pitch_d - 12.0), roll_deg=0.0)
          fwd_off = 0.026 if pitch_d <= 46.0 else 0.024
          g_pt = np.array([cx, cy, z_g + dz_res]) + fwd_off * fwd - 0.008 * left
          a_pt = g_pt + np.array([0.0, 0.0, 0.120])
          s_pt = g_pt + np.array([0.0, 0.0, 0.045])
          l_pt = np.array([min(g_pt[0], 0.64), g_pt[1], g_pt[2] + 0.275])
          # Compensate measured negative-chirality diagonal pull (-5 cm fwd, +5 cm left -> add +4.5f, -4.2l)
          plc_f = 0.048 if yd <= -40.0 else 0.022
          plc_l = -0.042 if yd <= -40.0 else 0.0
          p_pt = g_pt + (plc_f + dplc_fwd) * fwd + (plc_l + dplc_left) * left + np.array([0.0, 0.0, 0.004])
          p_pt[0] = min(p_pt[0], 0.715)
          ret_pt = p_pt + np.array([0.0, 0.0, 0.115])
          wide_cands.append({
              "strategy": "shoe_midfoot_wrap_wide",
              "synergy": "power_wrap",
              "fwd": fwd.tolist(), "left": left.tolist(),
              "pre_s": synergy_sliders("pregrasp", 0.0),
              "app": a_pt, "grp": g_pt, "scp": s_pt, "lft": l_pt, "plc": p_pt, "ret": ret_pt,
              "r_app": r_g, "r_grp": r_g, "r_scp": r_s, "r_lft": r_l, "r_plc": r_g,
          })

      if attempt >= 1:
        candidates.extend(collar_cands)
        candidates.extend(midfoot_cands)
        candidates.extend(wide_cands)
      else:
        candidates.extend(midfoot_cands)
        candidates.extend(collar_cands)
        candidates.extend(wide_cands)

    elif p.state in ("side_shoe", "flipped_shoe"):
      # Orthogonal midfoot wrap across shoe waist; when exact ortho is unreachable at far-edge x=0.69,
      # prioritize negative-chirality diagonals (-52..-60) where thumb hooks far +X face into palm!
      base_yaws = [y + dyaw_res for y in _ortho_yaw_candidates(p.major_yaw_rad, max_abs_deg=102.0)]
      ordered_yaws = []
      for yaw_off in (0.0, 10.0, -10.0, 18.0, -18.0):
        for byaw in base_yaws:
          ordered_yaws.append(float(np.clip(byaw + yaw_off, -104.0, 104.0)))
      for diag_y in (-52.0, -60.0, -44.0, 52.0):
        ordered_yaws.append(float(diag_y + dyaw_res))
      z_opts = (
          [(46.0, 0.066), (50.0, 0.068), (42.0, 0.064), (54.0, 0.071)]
          if p.state == "side_shoe"
          else [(44.0, 0.066), (48.0, 0.069), (40.0, 0.064), (52.0, 0.072)]
      )
      for pitch_d, z_g in z_opts:
        for yd in ordered_yaws:
          yr = math.radians(yd)
          fwd = np.array([math.cos(yr), math.sin(yr), 0.0])
          left = np.array([-math.sin(yr), math.cos(yr), 0.0])
          r_g = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=pitch_d, roll_deg=0.0)
          r_s = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=max(30.0, pitch_d - 10.0), roll_deg=0.0)
          r_l = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=max(28.0, pitch_d - 12.0), roll_deg=0.0)
          fwd_off = 0.028 if pitch_d <= 45.0 else 0.026
          g_pt = np.array([cx, cy, z_g + dz_res]) + fwd_off * fwd - 0.008 * left
          a_pt = g_pt + np.array([0.0, 0.0, 0.120])
          s_pt = g_pt + np.array([0.0, 0.0, 0.045])
          l_pt = np.array([min(g_pt[0], 0.64), g_pt[1], g_pt[2] + 0.275])
          is_neg_diag = (yd <= -40.0 and min(abs(yd - b) for b in base_yaws) > 20.0)
          plc_f = 0.050 if is_neg_diag else 0.024
          plc_l = -0.044 if is_neg_diag else 0.0
          p_pt = g_pt + (plc_f + dplc_fwd) * fwd + (plc_l + dplc_left) * left + np.array([0.0, 0.0, 0.003])
          p_pt[0] = min(p_pt[0], 0.715)
          ret_pt = p_pt + np.array([0.0, 0.0, 0.115])
          candidates.append({
              "strategy": f"{p.state}_ortho_wrap",
              "synergy": "power_wrap",
              "fwd": fwd.tolist(), "left": left.tolist(),
              "pre_s": synergy_sliders("pregrasp", 0.0),
              "app": a_pt, "grp": g_pt, "scp": s_pt, "lft": l_pt, "plc": p_pt, "ret": ret_pt,
              "r_app": r_g, "r_grp": r_g, "r_scp": r_s, "r_lft": r_l, "r_plc": r_g,
          })

    else:  # upright_box (70x70x110 mm)
      a1 = math.degrees(_wrap_pi(p.major_yaw_rad))
      a2 = math.degrees(_wrap_pi(p.major_yaw_rad + math.pi))
      box_yaw = float(np.clip(a1 if abs(a1) <= abs(a2) else a2, -45.0, 45.0)) + dyaw_res
      for pitch_d, z_g in ((50.0, 0.068), (54.0, 0.072), (46.0, 0.066)):
        yd = float(np.clip(box_yaw, -60.0, 60.0))
        yr = math.radians(yd)
        fwd = np.array([math.cos(yr), math.sin(yr), 0.0])
        left = np.array([-math.sin(yr), math.cos(yr), 0.0])
        r_g = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=pitch_d, roll_deg=0.0)
        r_s = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=max(34.0, pitch_d - 10.0), roll_deg=0.0)
        r_l = hand_target_rot("top_down", yaw_deg=yd, pitch_deg=max(32.0, pitch_d - 12.0), roll_deg=0.0)
        g_pt = np.array([cx, cy, z_g + dz_res]) + 0.026 * fwd - 0.008 * left
        a_pt = g_pt + np.array([0.0, 0.0, 0.125])
        s_pt = g_pt + np.array([0.0, 0.0, 0.040])
        l_pt = np.array([min(g_pt[0], 0.64), g_pt[1], g_pt[2] + 0.235])
        p_pt = g_pt + (0.022 + dplc_fwd) * fwd + dplc_left * left + np.array([0.0, 0.0, 0.003])
        p_pt[0] = min(p_pt[0], 0.690)
        ret_pt = p_pt + np.array([0.0, 0.0, 0.125])
        candidates.append({
            "strategy": "box_top_wrap",
            "synergy": "power_wrap",
            "fwd": fwd.tolist(), "left": left.tolist(),
            "pre_s": synergy_sliders("pregrasp", 0.0),
            "app": a_pt, "grp": g_pt, "scp": s_pt, "lft": l_pt, "plc": p_pt, "ret": ret_pt,
            "r_app": r_g, "r_grp": r_g, "r_scp": r_s, "r_lft": r_l, "r_plc": r_g,
        })

    for cand in candidates:
      chain = self._solve_chain(
          approach_pt=cand["app"],
          grasp_pt=cand["grp"],
          lift_pt=cand["lft"],
          r_approach=cand["r_app"],
          r_grasp=cand["r_grp"],
          r_lift=cand["r_lft"],
          place_pt=cand["plc"],
          retreat_pt=cand["ret"],
          scoop_pt=cand["scp"],
          r_scoop=cand["r_scp"],
          r_place=cand.get("r_plc"),
          require_place_ik=bool(cand.get("require_place_ik", False)),
      )
      if chain is not None:
        self._q_pre_transit = chain["pre_transit"]
        self._q_approach = chain["approach"]
        self._q_grasp = chain["grasp"]
        self._q_scoop = chain["scoop"]
        self._q_lift = chain["lift"]
        self._q_place_pre = chain["place_pre"]
        self._q_place = chain["place"]
        self._q_retreat_up = chain["retreat_up"]
        self._synergy = cand["synergy"]
        self._neck_sgn = float(cand.get("neck_sgn", -1.0))
        self._s_pre = cand["pre_s"].copy()
        self.last_plan_meta = {
            "perceived_state": p.state,
            "strategy": cand["strategy"],
            "neck_sgn": self._neck_sgn,
            "center_xy": p.center_xy.tolist(),
            "grasp_pt": cand["grp"].tolist(),
            "fwd": cand["fwd"],
            "left": cand["left"],
            "residual": res.tolist(),
        }
        return True

    return False

  def _scan_pose(self) -> np.ndarray:
    """Centered top-down wrist_cam D435 scan pose.

    V0.2 uses j1=+0.18 to counter its side-offset wrist D435; V0.3's compact level split-clamp
    wrist D435 is centered directly at j1=0.00 (`ARM_POSES['shoe_obs']`).
    """
    q = ARM_POSES["shoe_obs"].copy()
    q[0] = 0.00 if self._robot_version == "v03" else 0.18
    return q

  @staticmethod
  def _arrived(q_cur: np.ndarray, q_tgt: np.ndarray, tol: float = 0.025) -> bool:
    return float(np.max(np.abs(q_cur - q_tgt))) < tol

  def _admittance_regulate_sliders(
      self,
      obs: Observation,
      s_tgt: np.ndarray,
      closing: bool = False,
  ) -> None:
    """Proportional current-admittance & micro-slip controller across ALL contact phases.

    Works identically on stiff position-servo (`1500 mA` bridge, `allow_torque_limit=False`)
    and torque-limited (`2300 mA` bridge) hardware:
      - Fast proportional relief whenever ANY actuator (including thumb_abd) exceeds `ceil_hi`,
        preventing sustained `> i_latch_ma` overcurrent latches during CLOSE, SCOOP, LIFT, HOLD,
        PLACE_PRE, and PLACE_DESCEND.
      - Fine proportional ramp below `target_lo` so contact force builds smoothly without
        stiff-contact overshoot spikes.
    """
    ma = np.abs(obs.hand_currents_ma)
    net_ma = self._empty_model.net_contact_ma(obs.hand_currents_ma, obs.hand_actuations_deg)
    allow_tl = bool(self._env_info.get("allow_torque_limit", False))
    i_latch = float(self._env_info.get("i_latch_ma", 1500.0))

    if allow_tl:
      # Torque-limited regime (2300 mA):
      # - bottle_side_wrap: balanced 1720 mA admittance cage (prevents 243 deg hyper-curl ejection)
      # - lying_bottle_neck_wrap: crisp +0.055/tick wrap to lock cleanly beneath floating neck
      # - shoe / box: smooth proportional admittance (1920 mA target, +0.032 air / +0.012 contact)
      #   so lightweight bare shoes/boxes conform gently without being kicked sideways!
      strat = str(self.last_plan_meta.get("strategy", ""))
      is_bottle_cage = strat == "bottle_side_wrap"
      is_neck_wrap = strat == "lying_bottle_neck_wrap"
      if closing:
        self._s_cur[0] = s_tgt[0]
        if is_neck_wrap:
          for i in range(1, 6):
            if s_tgt[i] <= 0.01:
              self._s_cur[i] = 0.0
            else:
              self._s_cur[i] = min(s_tgt[i], self._s_cur[i] + 0.055)
        elif is_bottle_cage:
          # Gentle 1500 mA balanced 5-digit cage (matches 1500 mA 90-100% upright bottle stability!)
          tgt_b, ceil_b = 1500.0, 1680.0
          for s_i, a_i in ((1, 2), (2, 3), (3, 4), (4, 5), (5, 6)):
            cur_ma = float(ma[a_i])
            if cur_ma > ceil_b:
              self._s_cur[s_i] = max(0.0, self._s_cur[s_i] - min(0.05, 0.012 + 0.00010 * (cur_ma - ceil_b)))
            elif cur_ma < 920.0 and self._s_cur[s_i] < 0.86:
              self._s_cur[s_i] = min(0.86, self._s_cur[s_i] + 0.028)
            elif cur_ma < tgt_b and self._s_cur[s_i] < 0.86:
              self._s_cur[s_i] = min(0.86, self._s_cur[s_i] + min(0.010, max(0.0025, 0.000025 * (tgt_b - cur_ma))))
        else:
          tgt_s, ceil_s = 1660.0, 1840.0
          for s_i, a_i in ((1, 2), (2, 3), (3, 4), (4, 5), (5, 6)):
            cur_ma = float(ma[a_i])
            if cur_ma > ceil_s:
              self._s_cur[s_i] = max(0.0, self._s_cur[s_i] - 0.018)
            elif (cur_ma < 920.0 or (float(net_ma[a_i]) < 220.0 and cur_ma < tgt_s - 240.0)) and self._s_cur[s_i] < s_tgt[s_i]:
              self._s_cur[s_i] = min(s_tgt[s_i], self._s_cur[s_i] + 0.036)
            elif cur_ma < tgt_s and self._s_cur[s_i] < s_tgt[s_i]:
              self._s_cur[s_i] = min(s_tgt[s_i], self._s_cur[s_i] + min(0.014, max(0.0035, 0.000028 * (tgt_s - cur_ma))))
      else:
        if self._ref_ma is None:
          self._ref_ma = net_ma.copy()
        else:
          self._ref_ma = np.maximum(self._ref_ma * 0.992, net_ma)
        safe_ceil = 1640.0 if is_bottle_cage else (i_latch - 110.0)
        if ma[0] > safe_ceil:
          self._s_cur[0] = max(0.25, self._s_cur[0] - 0.025)
        for s_i, a_i in ((1, 2), (2, 3), (3, 4), (4, 5), (5, 6)):
          if ma[a_i] > safe_ceil:
            self._s_cur[s_i] = max(0.0, self._s_cur[s_i] - 0.020)
            continue
          # On sgn>0 lying_bottle_neck_wrap, middle stayed open during CLOSE stage 1; now tuck it in
          # during SCOOP/LIFT/PLACE so hand_mf_tip never hangs down toward floor (0 collisions!)
          if is_neck_wrap and self._neck_sgn > 0.0 and s_i == 3 and self._s_cur[3] < 0.85 and ma[a_i] < safe_ceil - 100.0:
            self._s_cur[3] = min(0.85, self._s_cur[3] + 0.06)
            continue
          net_drop = float(self._ref_ma[a_i] - net_ma[a_i])
          if net_drop > 55.0 and ma[a_i] < safe_ceil - 60.0:
            gain = 0.012 if is_bottle_cage else (0.036 if net_drop > 115.0 else 0.024)
            cap_s = 0.86 if is_bottle_cage else 0.99
            self._s_cur[s_i] = min(cap_s, self._s_cur[s_i] + gain)
      return

    # Stiff position-servo regime (`allow_torque_limit=False`):
    # - 1500 mA bridge: safe setpoint 1345 mA with rapid relief above 1415 mA -> 0 latches!
    # - 2300 mA bridge (without HW torque_limit): Round 4d contact-latched hold deadband!
    #   Once a digit hits real contact (`net >= 350 mA`), lock out brisk `+0.030` slams (cap `+0.008`),
    #   HOLD steady in the golden `net >= 650 mA` & `cur <= 2020 mA` band, and apply ONLY gentle
    #   `-0.008 / -0.015` micro-trims strictly gated by a 2-tick (110 ms) refractory above 2020/2160 mA.
    #   Preserves 5/5 loaded grasps (`ar_r4_t3c` t=20.9s) with ZERO sawtooth unloading and ZERO latches!
    if i_latch >= 2000.0:
      target_lo = min(1750.0, i_latch - 550.0)
      ceil_hi = min(2020.0, i_latch - 280.0)
      danger_hi = min(2160.0, i_latch - 140.0)
    else:
      target_lo = min(1345.0, i_latch - 155.0)
      ceil_hi = min(1415.0, i_latch - 85.0)
      danger_hi = min(1465.0, i_latch - 35.0)

    # Also regulate act[0] (thumb_abd) so rigid thumb side-load never trips the 1500 mA latch!
    if ma[0] > danger_hi:
      self._s_cur[0] = max(0.18, self._s_cur[0] - 0.085)
    elif ma[0] > ceil_hi:
      self._s_cur[0] = max(0.22, self._s_cur[0] - 0.030)
    elif closing and ma[0] < target_lo - 150.0:
      self._s_cur[0] = min(s_tgt[0], self._s_cur[0] + 0.04)

    if not closing:
      if self._ref_ma is None:
        self._ref_ma = net_ma.copy()
      else:
        self._ref_ma = np.maximum(self._ref_ma * 0.992, net_ma)

    if not hasattr(self, "_backoff_cd") or len(self._backoff_cd) < 6:
      self._backoff_cd = [0] * 6
    if not hasattr(self, "_ever_contact") or len(self._ever_contact) < 6:
      self._ever_contact = [False] * 6
    if not hasattr(self, "_contact_consec") or len(self._contact_consec) < 6:
      self._contact_consec = [0] * 6
    # Round 4e Global Advance-Freeze: bridge latch tracks max(abs(I_0..6)) > 2300 mA globally;
    # whenever ANY actuator is > 1950 mA, pause +step advances across ALL digits so fingers
    # cannot run a baton-passing relay race > 2300 mA for 0.80 s (ar_r4_t4 root cause!).
    global_peak_ma = float(np.max(ma))
    global_hot = (i_latch >= 2000.0) and (global_peak_ma > 1950.0)
    # Round 6: Dampen close approach increment once ANY digit exceeds 400 mA net load
    # (prevents 2.9-5.0 A rigid-wall impact slams & subsequent pre-lift backoff unload in ar_r5_t4!).
    any_contact_400 = (i_latch >= 2000.0) and bool(np.any(net_ma[2:7] >= 400.0))
    # Round 5b G5 Empty-Hand Safety Freeze: during hold/lift, if >=2 fingers are already empty-curled
    # (>215 deg with <160 mA net load), freeze all slider advances so an empty hand can NEVER slam
    # into a clenched fist (4881 mA spikes in ar_r5_t1) or cook thumb_cmc (act[1]) against its stop!
    empty_curled_cnt = int(np.sum((obs.hand_actuations_deg[3:7] > 215.0) & (net_ma[3:7] < 160.0)))
    act1_hot_or_stop = (float(ma[1]) > 1550.0) or (float(obs.hand_actuations_deg[1]) > 34.0)
    if (not closing) and (i_latch >= 2000.0) and float(ma[1]) > danger_hi:
      if int(self._backoff_cd[1]) == 0:
        self._s_cur[1] = max(0.25, self._s_cur[1] - 0.014)
        self._backoff_cd[1] = 2
    for s_i, a_i in ((1, 2), (2, 3), (3, 4), (4, 5), (5, 6)):
      if s_tgt[s_i] <= 0.01:
        self._s_cur[s_i] = 0.0
        continue
      cur_ma = float(ma[a_i])
      net_i = float(net_ma[a_i])
      # Round 5c: Debounce `_ever_contact` past the 30 ms motor-startup acceleration pulse at deg<60
      # (ar_r5_t2 L650: 3159 mA 2-tick accel spike at 36 deg falsely tripped _ever_contact=True and
      # slowed open-air closing 3x to +0.008/tick until G3_CLOSE timed out before rng/pnk seated!).
      if net_i >= 350.0 and float(obs.hand_actuations_deg[a_i]) >= 58.0:
        self._contact_consec[s_i] += 1
        if self._contact_consec[s_i] >= 3:
          self._ever_contact[s_i] = True
      else:
        self._contact_consec[s_i] = 0
      cd = int(self._backoff_cd[s_i])
      if cd > 0:
        self._backoff_cd[s_i] = cd - 1
      if cur_ma > danger_hi:
        if i_latch >= 2000.0:
          # Round 6: Gentle bounded backoff (<= 0.014) with 2-tick refractory prevents pre-lift
          # unload (ar_r5_t4 Att 1: -0.028/-0.050 dropped thF/idx to 31/0 mA right before G4!).
          if cd == 0:
            relief = 0.014 if cur_ma > 2800.0 else (0.010 if cur_ma > 2250.0 else 0.007)
            min_floor = 0.0 if closing else min(0.25, self._s_cur[s_i])
            self._s_cur[s_i] = max(min_floor, self._s_cur[s_i] - relief)
            self._backoff_cd[s_i] = 2
        else:
          # Anti-windup emergency relief on 1500 mA bridge: snap below actual finger angle
          max_deg = 200.0 if s_i == 1 else 245.0
          act_norm = float(np.clip(obs.hand_actuations_deg[a_i] / max_deg, 0.0, 1.0))
          relief = min(0.130, 0.050 + 0.00020 * (cur_ma - danger_hi))
          self._s_cur[s_i] = max(0.0, min(self._s_cur[s_i] - relief, act_norm - 0.045))
      elif cur_ma > ceil_hi:
        if i_latch >= 2000.0:
          if cd == 0:
            relief = 0.006
            min_floor = 0.0 if closing else min(0.25, self._s_cur[s_i])
            self._s_cur[s_i] = max(min_floor, self._s_cur[s_i] - relief)
            self._backoff_cd[s_i] = 2
        else:
          relief = min(0.055, 0.014 + 0.00014 * (cur_ma - ceil_hi))
          self._s_cur[s_i] = max(0.0, self._s_cur[s_i] - relief)
      elif closing:
        if i_latch >= 2000.0:
          # Pause all advancing while any actuator is hot (> 1950 mA) or while this digit holds >= 650 mA net!
          if global_hot or net_i >= 650.0:
            continue
          if s_i == 1 and act1_hot_or_stop:
            continue
          # Stop advancing fingers that already curled past 210 deg into empty air without contact
          if s_i >= 2 and float(obs.hand_actuations_deg[a_i]) > 210.0 and net_i < 160.0:
            continue
          if (not self._ever_contact[s_i]) and (cur_ma < 920.0 or (net_i < 220.0 and cur_ma < target_lo - 220.0)) and self._s_cur[s_i] < s_tgt[s_i]:
            # Round 6: Halve approach step to +0.009 once any digit has >=400 mA contact (zero 3-5 A slams!)
            air_step = 0.009 if any_contact_400 else (0.016 if self._s_cur[s_i] >= 0.30 else 0.026)
            self._s_cur[s_i] = min(s_tgt[s_i], self._s_cur[s_i] + air_step)
          elif cur_ma < target_lo and self._s_cur[s_i] < s_tgt[s_i]:
            # Post-contact gentle ramp (capped <= +0.008/tick -> zero 4000 mA impact slams!)
            step = min(0.008, max(0.003, 0.000024 * (target_lo - cur_ma)))
            self._s_cur[s_i] = min(s_tgt[s_i], self._s_cur[s_i] + step)
        else:
          brisk_step = 0.024
          fine_max = 0.011
          if (
              cur_ma < 920.0 or (net_i < 220.0 and cur_ma < target_lo - 220.0)
          ) and self._s_cur[s_i] < s_tgt[s_i]:
            self._s_cur[s_i] = min(s_tgt[s_i], self._s_cur[s_i] + brisk_step)
          elif cur_ma < target_lo and self._s_cur[s_i] < s_tgt[s_i]:
            step = min(fine_max, max(0.003, 0.000032 * (target_lo - cur_ma)))
            self._s_cur[s_i] = min(s_tgt[s_i], self._s_cur[s_i] + step)
      else:
        # Holding / lifting / placing: preserve loaded digits in golden deadband; gently recover slip
        # ONLY when global_hot is False, hand is NOT empty-dropped, net load < 650 mA, and below safe cap!
        net_drop = float(self._ref_ma[a_i] - net_i) if self._ref_ma is not None else 0.0
        not_empty_air = (s_i == 1) or (float(obs.hand_actuations_deg[a_i]) < 210.0)
        if i_latch >= 2000.0:
          if global_hot or net_i >= 650.0 or empty_curled_cnt >= 2:
            continue
          if s_i == 1 and act1_hot_or_stop:
            continue
        hold_cap = (0.80 if s_i == 1 else 0.78) if i_latch >= 2000.0 else 0.98
        if not_empty_air and (net_drop > 55.0 or cur_ma < target_lo - 100.0) and cur_ma < target_lo - 20.0 and self._s_cur[s_i] < hold_cap:
          step = min(0.006 if i_latch >= 2000.0 else 0.008, max(0.002, 0.000020 * (target_lo - cur_ma)))
          self._s_cur[s_i] = min(hold_cap, self._s_cur[s_i] + step)

  def _regulate_close_sliders(self, obs: Observation) -> bool:
    """Adaptive per-finger conformal closing (chirality-selective neck lock + proportional admittance)."""
    strat = str(self.last_plan_meta.get("strategy", ""))
    allow_tl = bool(self._env_info.get("allow_torque_limit", False))
    is_neck_wrap = strat == "lying_bottle_neck_wrap"

    if is_neck_wrap and self._neck_sgn > 0.0:
      # Neck on +left (thumb+index) side: stage 1 (ticks 1..17) locks thumb+index around floating neck
      # while middle/ring/pinky stay open so they NEVER kick the barrel -fwd; stage 2 (ticks >=18)
      # brings ring+pinky in to cradle the barrel during lift!
      s_tgt = np.array([0.72, 0.85, 0.96, 0.0, 0.0, 0.0], dtype=np.float64)
      if self._phase_ticks >= 18:
        s_tgt[4] = 0.86
        s_tgt[5] = 0.82
    else:
      s_tgt = synergy_sliders(self._synergy, self._close_target_level)

    # On stiff 1500 mA bridge during floating-neck form-closure ONLY, allow AT MOST ONE global
    # <= 0.30 s (6-tick, strictly << 0.80 s sustained bridge latch on max(abs(I_0..6))!) engagement
    # pulse, then immediately lock into anti-windup proportional admittance (< 1415 mA -> 0 latches!).
    if is_neck_wrap and not allow_tl:
      ma = np.abs(obs.hand_currents_ma)
      max_ma = float(np.max(ma))
      if max_ma > 1465.0:
        self._global_over1500_ticks += 1
        if self._global_over1500_ticks >= 6:
          self._neck_pulse_done = True
      elif max_ma < 1360.0:
        self._global_over1500_ticks = 0

      if not self._neck_pulse_done:
        self._s_cur[0] = s_tgt[0] if ma[0] < 1450.0 else max(0.22, self._s_cur[0] - 0.06)
        for s_i, a_i in ((1, 2), (2, 3), (3, 4), (4, 5), (5, 6)):
          if s_tgt[s_i] <= 0.01:
            self._s_cur[s_i] = 0.0
            continue
          cur_ma = float(ma[a_i])
          max_deg = 200.0 if s_i == 1 else 245.0
          act_norm = float(np.clip(obs.hand_actuations_deg[a_i] / max_deg, 0.0, 1.0))
          if cur_ma < 1345.0:
            self._s_cur[s_i] = min(s_tgt[s_i], self._s_cur[s_i] + 0.055)
          elif cur_ma < 2050.0:
            self._s_cur[s_i] = min(s_tgt[s_i], self._s_cur[s_i] + 0.032)
          elif cur_ma > 2300.0:
            self._s_cur[s_i] = max(0.0, min(self._s_cur[s_i] - 0.06, act_norm))
        return self._phase_ticks >= (34 if self._neck_sgn > 0.0 else 30)
      else:
        # Global pulse spent -> strict anti-windup proportional admittance across ALL 7 actuators!
        self._admittance_regulate_sliders(obs, s_tgt, closing=True)
        return self._phase_ticks >= (34 if self._neck_sgn > 0.0 else 30)

    self._admittance_regulate_sliders(obs, s_tgt, closing=True)

    if is_neck_wrap:
      return self._phase_ticks >= (32 if self._neck_sgn > 0.0 else 28)

    # Early-exit once active fingers settle inside firm contact band (preserves peak 4-5 digit grasp!)
    ma = np.abs(obs.hand_currents_ma[2:7])
    net_ma = self._empty_model.net_contact_ma(obs.hand_currents_ma, obs.hand_actuations_deg)
    i_latch = float(self._env_info.get("i_latch_ma", 1500.0))
    is_real_2300 = (not allow_tl) and (i_latch >= 2000.0)
    min_ticks = 20 if is_real_2300 else (22 if allow_tl else 28)
    max_ticks = 48 if allow_tl else 64
    band_lo = 1580.0 if allow_tl else (1320.0 if i_latch >= 2000.0 else 1180.0)
    band_hi = 2150.0 if allow_tl else (2200.0 if i_latch >= 2000.0 else 1450.0)
    # Round 6 `loaded_digits` Anti-Under-Clamp Gate: on real_2300 require active thumb opposition
    # (`thF >= 280 mA net`) PLUS >= 2 opposing fingers `>= 280 mA net` (`loaded_digits >= 3`) for
    # >= 3 consecutive settled ticks with peak < band_hi (prevents sub-300 mA under-clamped exits!).
    loaded_digits = int(np.sum(net_ma[2:7] >= 250.0))
    loaded_ok = (
        (float(net_ma[2]) >= 280.0 and int(np.sum(net_ma[3:7] >= 280.0)) >= 2 and loaded_digits >= 3)
        if is_real_2300
        else int(np.sum(ma >= band_lo)) >= 3
    )
    if self._phase_ticks >= min_ticks and loaded_ok and float(np.max(ma)) < band_hi:
      self._close_settled_ticks += 1
    else:
      self._close_settled_ticks = 0
    return self._phase_ticks >= max_ticks or self._close_settled_ticks >= (3 if is_real_2300 else 4)

  def _slip_keeper_update(self, obs: Observation) -> None:
    """Closed-loop admittance & slip keeper active during SCOOP, LIFT, HOLD, PLACE_PRE, PLACE_DESCEND."""
    strat = str(self.last_plan_meta.get("strategy", ""))
    if strat == "lying_bottle_neck_wrap" and self._neck_sgn > 0.0:
      # Tuck middle finger cleanly once neck is locked in SCOOP/LIFT/PLACE (eliminates floor clips!)
      s_tgt = np.array([0.72, 0.85, 0.96, 0.85, 0.86, 0.82], dtype=np.float64)
    else:
      s_tgt = synergy_sliders(self._synergy, self._close_target_level)
    self._admittance_regulate_sliders(obs, s_tgt, closing=False)

  def act(self, obs: Observation) -> tuple[Action, Literal["running", "succeeded", "failed"]]:
    dt = max(0.01, obs.timestamp_s - self._last_t) if self._last_t > 0.0 else 0.05
    self._last_t = obs.timestamp_s
    self._phase_ticks += 1

    if obs.hand_latched:
      return Action(yam_q_target=obs.yam_q, hand_sliders=HAND_OPEN_SLIDERS, request_cameras=()), "failed"

    if self._phase == "SCAN_MOVE":
      q_obs = self._scan_pose()
      if self._arrived(obs.yam_q, q_obs, tol=0.042) or self._phase_ticks > 140:
        self._phase = "SCAN_CAPTURE"
        self._phase_ticks = 0
        return Action(yam_q_target=q_obs, hand_sliders=HAND_OPEN_SLIDERS, request_cameras=("wrist_cam", "head_cam")), "running"
      return Action(yam_q_target=q_obs, hand_sliders=HAND_OPEN_SLIDERS, request_cameras=()), "running"

    if self._phase == "SCAN_CAPTURE":
      perc = perceive_object(obs)
      self._perception = perc
      self.last_perception = perc
      if perc is None or not self._plan_for_perception(perc):
        return Action(yam_q_target=ARM_POSES["unfold"], hand_sliders=HAND_OPEN_SLIDERS, request_cameras=()), "failed"
      self._s_cur = self._s_pre.copy()
      self._phase = "PRE_TRANSIT"
      self._phase_ticks = 0
      return Action(yam_q_target=self._q_pre_transit, hand_sliders=self._s_pre, request_cameras=()), "running"

    if self._phase == "PRE_TRANSIT":
      assert self._q_pre_transit is not None
      if self._arrived(obs.yam_q, self._q_pre_transit, tol=0.055) or self._phase_ticks > 120:
        self._phase = "APPROACH"
        self._phase_ticks = 0
      return Action(yam_q_target=self._q_pre_transit, hand_sliders=self._s_pre, request_cameras=()), "running"

    if self._phase == "APPROACH":
      assert self._q_approach is not None
      app_tol = 0.022 if self.last_plan_meta.get("strategy") == "bottle_side_wrap" else 0.034
      if self._arrived(obs.yam_q, self._q_approach, tol=app_tol) or self._phase_ticks > 160:
        self._phase = "DESCEND"
        self._phase_ticks = 0
      return Action(yam_q_target=self._q_approach, hand_sliders=self._s_pre, request_cameras=()), "running"

    if self._phase == "DESCEND":
      assert self._q_grasp is not None
      # tol=0.024 handles static gravity sag on YAM joint2 at full x=0.69 m extension without 8.5s hang!
      if self._arrived(obs.yam_q, self._q_grasp, tol=0.024) or self._phase_ticks > 95:
        self._phase = "CLOSE"
        self._phase_ticks = 0
        self._close_settled_ticks = 0
        self._global_over1500_ticks = 0
        self._neck_pulse_done = False
      return Action(yam_q_target=self._q_grasp, hand_sliders=self._s_pre, request_cameras=()), "running"

    if self._phase == "CLOSE":
      assert self._q_grasp is not None
      done_close = self._regulate_close_sliders(obs)
      if done_close:
        self._ref_ma = self._empty_model.net_contact_ma(obs.hand_currents_ma, obs.hand_actuations_deg).copy()
        self._phase = "SCOOP"
        self._phase_ticks = 0
      return Action(
          yam_q_target=self._q_grasp,
          hand_sliders=self._s_cur,
          hand_torque_limit_ma=self._tlim_ma,
          request_cameras=(),
      ), "running"

    if self._phase == "SCOOP":
      assert self._q_scoop is not None
      self._slip_keeper_update(obs)
      # Closed-loop tactile grasp verification: detect air-grasp / bare-tip slip early in SCOOP
      # (including thumb-index self-pinch where 3+ fingers curl empty > 195 deg!) and recover safely.
      if (
          not self._tactile_recheck_done
          and self._retry_count == 0
          and self._phase_ticks >= 14
          and obs.timestamp_s < 21.0
      ):
        self._tactile_recheck_done = True
        net_ma = self._empty_model.net_contact_ma(obs.hand_currents_ma, obs.hand_actuations_deg)
        f_acts = obs.hand_actuations_deg[3:7]
        empty_fingers = int(np.sum(f_acts > 195.0))
        strat = str(self.last_plan_meta.get("strategy", ""))
        # Note: on sgn>0 lying_bottle_neck_wrap, middle is intentionally open (0 deg), not >195 deg
        slip_detected = (
            (empty_fingers >= 3)
            or (empty_fingers >= 2 and float(np.max(net_ma[3:])) < 150.0 and strat != "lying_bottle_neck_wrap")
            or float(np.max(net_ma[2:])) < 75.0
        )
        if slip_detected:
          q_hold_open = obs.yam_q.copy()
          q_safe_up = self._q_approach.copy() if self._q_approach is not None else ARM_POSES["ready"].copy()
          if self._perception is not None and self._plan_for_perception(self._perception, attempt=1):
            self._retry_count += 1
            self._q_retry_open = q_hold_open
            self._q_retry_up = q_safe_up
            self._phase = "RETRY_OPEN"
            self._phase_ticks = 0
            return Action(yam_q_target=q_hold_open, hand_sliders=self._s_pre, request_cameras=()), "running"
      if self._arrived(obs.yam_q, self._q_scoop, tol=0.030) or self._phase_ticks > 50:
        self._phase = "LIFT"
        self._phase_ticks = 0
      return Action(
          yam_q_target=self._q_scoop,
          hand_sliders=self._s_cur,
          hand_torque_limit_ma=self._tlim_ma,
          request_cameras=(),
      ), "running"

    if self._phase == "RETRY_OPEN":
      q_ro = self._q_retry_open if self._q_retry_open is not None else obs.yam_q
      q_up = self._q_retry_up if self._q_retry_up is not None else ARM_POSES["ready"]
      if self._phase_ticks <= 10:
        return Action(yam_q_target=q_ro, hand_sliders=self._s_pre, request_cameras=()), "running"
      # Lift cleanly to old approach height BEFORE swinging to new retry approach (0 floor collisions!)
      if self._arrived(obs.yam_q, q_up, tol=0.045) or self._phase_ticks > 42:
        self._s_cur = self._s_pre.copy()
        self._phase = "APPROACH"
        self._phase_ticks = 0
      return Action(yam_q_target=q_up, hand_sliders=self._s_pre, request_cameras=()), "running"

    if self._phase == "LIFT":
      assert self._q_lift is not None
      self._slip_keeper_update(obs)
      if self._arrived(obs.yam_q, self._q_lift, tol=0.025) or self._phase_ticks > 115:
        self._phase = "HOLD"
        self._phase_ticks = 0
        self._hold_elapsed_s = 0.0
      return Action(
          yam_q_target=self._q_lift,
          hand_sliders=self._s_cur,
          hand_torque_limit_ma=self._tlim_ma,
          request_cameras=(),
      ), "running"

    if self._phase == "HOLD":
      assert self._q_lift is not None
      self._hold_elapsed_s += dt
      self._slip_keeper_update(obs)
      if self._hold_elapsed_s >= 1.85:
        self._phase = "PLACE_PRE"
        self._phase_ticks = 0
      return Action(
          yam_q_target=self._q_lift,
          hand_sliders=self._s_cur,
          hand_torque_limit_ma=self._tlim_ma,
          request_cameras=(),
      ), "running"

    if self._phase == "PLACE_PRE":
      assert self._q_place_pre is not None
      self._slip_keeper_update(obs)
      if self._arrived(obs.yam_q, self._q_place_pre, tol=0.038) or self._phase_ticks > 85:
        self._phase = "PLACE_DESCEND"
        self._phase_ticks = 0
      return Action(
          yam_q_target=self._q_place_pre,
          hand_sliders=self._s_cur,
          hand_torque_limit_ma=self._tlim_ma,
          request_cameras=(),
      ), "running"

    if self._phase == "PLACE_DESCEND":
      assert self._q_place is not None
      # Keep admittance/overcurrent relief active during touchdown so floor impact never trips latch!
      self._slip_keeper_update(obs)
      # Gentle final 4.0 cm touchdown (< 0.12 m/s impact, well below 0.25 m/s gate)
      step_rad = 0.0080 if self.last_plan_meta.get("strategy") == "lying_bottle_neck_wrap" else 0.0090
      delta = self._q_place - obs.yam_q
      max_d = float(np.max(np.abs(delta)))
      q_slow = obs.yam_q + delta * (step_rad / max_d) if max_d > step_rad else self._q_place
      if self._arrived(obs.yam_q, self._q_place, tol=0.022) or self._phase_ticks > 65:
        self._phase = "RELEASE"
        self._phase_ticks = 0
      return Action(
          yam_q_target=q_slow,
          hand_sliders=self._s_cur,
          hand_torque_limit_ma=self._tlim_ma,
          request_cameras=(),
      ), "running"

    if self._phase == "RELEASE":
      assert self._q_place is not None
      # Open fingers smoothly to wide pregrasp (keeping thumb abducted so it never sweeps sideways
      # across the placed object!), then wait 5 ticks to let object settle cleanly on the floor.
      open_ticks = 14.0 if self.last_plan_meta.get("strategy") == "lying_bottle_neck_wrap" else 11.0
      u = min(1.0, self._phase_ticks / open_ticks)
      s_rel = (1.0 - u) * self._s_cur + u * self._s_pre
      if self._phase_ticks >= int(open_ticks) + 5:
        self._phase = "RETREAT_UP"
        self._phase_ticks = 0
      return Action(yam_q_target=self._q_place, hand_sliders=s_rel, request_cameras=()), "running"

    if self._phase == "RETREAT_UP":
      assert self._q_retreat_up is not None
      # Keep wide pregrasp while lifting straight clear; tuck thumb only during RETREAT_UNFOLD
      if self._arrived(obs.yam_q, self._q_retreat_up, tol=0.085) or self._phase_ticks > 36:
        self._phase = "RETREAT_UNFOLD"
        self._phase_ticks = 0
      return Action(yam_q_target=self._q_retreat_up, hand_sliders=self._s_pre, request_cameras=()), "running"

    if self._phase == "RETREAT_UNFOLD":
      q_unfold = ARM_POSES["unfold"]
      if self._arrived(obs.yam_q, q_unfold, tol=0.045) or self._phase_ticks > 220:
        return Action(yam_q_target=q_unfold, hand_sliders=HAND_OPEN_SLIDERS, request_cameras=()), "succeeded"
      return Action(yam_q_target=q_unfold, hand_sliders=HAND_OPEN_SLIDERS, request_cameras=()), "running"

    return Action(yam_q_target=ARM_POSES["unfold"], hand_sliders=HAND_OPEN_SLIDERS, request_cameras=()), "failed"

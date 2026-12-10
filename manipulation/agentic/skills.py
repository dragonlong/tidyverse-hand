"""Time-Bounded Atomic Manipulation Skills (`2–6 s` per call) for DragonBot V0.3.

Every skill wraps our verified guarded kinematics (`DragonbotCollisionGuard`,
`solve_yam_ik_guarded`), 20 Hz current-admittance / slip-keeper (`StrategyGraspPolicy`),
and `PerceptionAgent`, returning a compact `SkillResult`.

Skills operate tick-by-tick (`step(obs) -> (Action, Optional[SkillResult])`) so they
plug directly into `GraspPolicy.act(obs)` identically across `SimDragonbotEnv` and
`RealDragonbotEnv`, and also support synchronous `run_skill(env, skill)` execution.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Literal, Optional

import mujoco
import numpy as np

from manipulation.api import (
    ARM_POSES,
    Action,
    DragonbotManipEnv,
    HAND_OPEN_SLIDERS,
    HEAD_FIXED_DOWN_RAD,
    HeadMode,
    Observation,
    clamp_head_pan_tilt,
    compute_head_pan_tilt_for_target,
    solve_yam_ik_guarded,
    synergy_sliders,
)
from manipulation.agentic.perception_agent import GateSituation, PerceptionAgent
from manipulation.policies.perception import ObjectPerception
from manipulation.policies.strategy_policy import StrategyGraspPolicy, _IK_SEEDS, _qhand_for_check

SkillStatus = Literal["done", "need_adjust", "failed"]


@dataclass
class SkillResult:
  """Compact bounded result returned by every atomic manipulation skill."""

  skill: str
  status: SkillStatus
  reason: str
  duration_s: float
  metrics: dict[str, Any] = field(default_factory=dict)
  snapshot_paths: list[str] = field(default_factory=list)
  situation: Optional[GateSituation] = None


def _arrived(q_cur: np.ndarray, q_tgt: np.ndarray, tol: float = 0.028) -> bool:
  return float(np.max(np.abs(q_cur - q_tgt))) < tol


def _rz(a: float) -> np.ndarray:
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _ry(a: float) -> np.ndarray:
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _fk_grasp_site(model: mujoco.MjModel, q_yam: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  d = mujoco.MjData(model)
  d.qpos[:] = 0.0
  d.qpos[3:9] = q_yam[:6]
  mujoco.mj_kinematics(model, d)
  sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site")
  return d.site_xpos[sid].copy(), d.site_xmat[sid].reshape(3, 3).copy()


class AtomicSkill:
  """Base class for time-bounded, interruptible steppable manipulation skills."""

  skill_name: str = "base"

  def __init__(self, timeout_s: float = 4.0) -> None:
    self.timeout_s = float(timeout_s)
    self._t_start: Optional[float] = None
    self._ticks: int = 0

  def _elapsed(self, obs: Observation) -> float:
    if self._t_start is None:
      self._t_start = float(obs.timestamp_s)
    return max(0.0, float(obs.timestamp_s) - self._t_start)

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    raise NotImplementedError


def run_skill(
    env: DragonbotManipEnv,
    skill: AtomicSkill,
    obs: Observation,
    dt_s: float = 0.05,
) -> tuple[Observation, SkillResult]:
  """Synchronous convenience runner for calling any `AtomicSkill` directly against an env."""
  while True:
    action, res = skill.step(obs)
    obs, _ = env.step(action, duration_s=dt_s)
    if res is not None:
      return obs, res
    if obs.hand_latched:
      return obs, SkillResult(
          skill=skill.skill_name,
          status="failed",
          reason="hand_latched",
          duration_s=skill._elapsed(obs),
      )


# ---------------------------------------------------------------------------
# 1. aim_head_cam
# ---------------------------------------------------------------------------


class AimHeadCamSkill(AtomicSkill):
  """Aims DragonBot V0.3's 2-DOF pan-tilt `head_cam` at `target_xyz_base` (or confirms fixed-down FOV)."""

  skill_name = "aim_head_cam"

  def __init__(
      self,
      target_xyz_base: np.ndarray | list[float],
      head_mode: HeadMode = "active",
      hold_yam_q: Optional[np.ndarray] = None,
      hold_hand_sliders: Optional[np.ndarray] = None,
      timeout_s: float = 2.0,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.target_xyz = np.asarray(target_xyz_base, dtype=np.float64).reshape(3)
    self.head_mode: HeadMode = head_mode
    self.hold_yam_q = hold_yam_q.copy() if hold_yam_q is not None else None
    self.hold_hand = hold_hand_sliders.copy() if hold_hand_sliders is not None else HAND_OPEN_SLIDERS.copy()
    self.target_pt = (
        HEAD_FIXED_DOWN_RAD.copy()
        if head_mode == "fixed_down"
        else compute_head_pan_tilt_for_target(self.target_xyz)
    )

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1
    q_hold = self.hold_yam_q if self.hold_yam_q is not None else obs.yam_q.copy()

    # Fixed-down neck mode OR V0.2 (no pan-tilt motors): confirm instantly without wasting time
    if self.head_mode == "fixed_down" or obs.head_pan_tilt_rad is None:
      act = Action(
          yam_q_target=q_hold,
          hand_sliders=self.hold_hand,
          head_pan_tilt_target=HEAD_FIXED_DOWN_RAD if obs.head_pan_tilt_rad is not None else None,
          request_cameras=(),
      )
      return act, SkillResult(
          skill=self.skill_name,
          status="done",
          reason="fixed_down_fov_ready",
          duration_s=elapsed,
          metrics={
              "head_mode": self.head_mode,
              "pan_deg": 0.0,
              "tilt_deg": round(math.degrees(float(HEAD_FIXED_DOWN_RAD[1])), 1),
          },
      )

    err = float(np.max(np.abs(obs.head_pan_tilt_rad - self.target_pt)))
    act = Action(
        yam_q_target=q_hold,
        hand_sliders=self.hold_hand,
        head_pan_tilt_target=self.target_pt,
        request_cameras=(),
    )
    if err < 0.035 or elapsed >= self.timeout_s:
      return act, SkillResult(
          skill=self.skill_name,
          status="done",
          reason="aimed" if err < 0.035 else "aim_timeout_close_enough",
          duration_s=elapsed,
          metrics={
              "head_mode": self.head_mode,
              "pan_deg": round(math.degrees(float(obs.head_pan_tilt_rad[0])), 1),
              "tilt_deg": round(math.degrees(float(obs.head_pan_tilt_rad[1])), 1),
              "err_deg": round(math.degrees(err), 1),
          },
      )
    return act, None


# ---------------------------------------------------------------------------
# 2. look_and_scan
# ---------------------------------------------------------------------------


class LookAndScanSkill(AtomicSkill):
  """Captures calibrated multi-cam RGB-D (`head_cam` + `base_cam`, or V0.3 `wrist_cam` scan)."""

  skill_name = "look_and_scan"

  def __init__(
      self,
      perception_agent: PerceptionAgent,
      cams: tuple[str, ...] = ("wrist_cam", "head_cam", "base_cam"),
      hint: str = "",
      move_arm_if_needed: bool = True,
      scan_pose: Optional[np.ndarray] = None,
      head_target_pt: Optional[np.ndarray] = None,
      gate_label: str = "G1_grounding",
      exclude_self_hand: bool = False,
      prior_center_xy: Optional[np.ndarray] = None,
      timeout_s: float = 6.0,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.agent = perception_agent
    self.cams = cams
    self.hint = hint
    self.move_arm_if_needed = bool(move_arm_if_needed)
    self.scan_pose = scan_pose.copy() if scan_pose is not None else ARM_POSES["shoe_obs"].copy()
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self.gate_label = gate_label
    self.exclude_self_hand = bool(exclude_self_hand)
    self.prior_center_xy = prior_center_xy.copy() if prior_center_xy is not None else None
    self._requested_capture = False
    self.perception: Optional[ObjectPerception] = None

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1
    q_tgt = self.scan_pose if self.move_arm_if_needed else obs.yam_q.copy()

    if not self._requested_capture:
      arrived = (not self.move_arm_if_needed) or _arrived(obs.yam_q, q_tgt, tol=0.065)
      if arrived or elapsed >= max(0.5, self.timeout_s - 0.35):
        self._requested_capture = True
        return Action(
            yam_q_target=q_tgt,
            hand_sliders=HAND_OPEN_SLIDERS,
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=self.cams,
        ), None
      return Action(
          yam_q_target=q_tgt,
          hand_sliders=HAND_OPEN_SLIDERS,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    # Capture frame has arrived in `obs.cameras` -> run PerceptionAgent
    perc, sit = self.agent.perceive_scene(
        obs,
        task_instruction=self.hint,
        gate=self.gate_label,
        exclude_self_hand=self.exclude_self_hand,
        prior_center_xy=self.prior_center_xy,
    )
    self.perception = perc
    snaps = [sit.snapshot_path] if sit.snapshot_path else []
    act = Action(
        yam_q_target=q_tgt,
        hand_sliders=HAND_OPEN_SLIDERS,
        head_pan_tilt_target=self.head_target_pt,
        request_cameras=(),
    )
    if perc is None:
      return act, SkillResult(
          skill=self.skill_name,
          status="failed",
          reason="no_object_perceived",
          duration_s=elapsed,
          metrics={"depth_valid": sit.depth_valid_ratio},
          snapshot_paths=snaps,
          situation=sit,
      )
    return act, SkillResult(
        skill=self.skill_name,
        status="done",
        reason=sit.note,
        duration_s=elapsed,
        metrics={
            "state": perc.state,
            "xy": [round(float(perc.center_xy[0]), 4), round(float(perc.center_xy[1]), 4)],
            "h_mm": round(perc.height_m * 1000.0, 1),
            "clutter": sit.clutter_count,
            "rgb_fb": sit.rgb_fallback_used,
            "tokens": sit.estimate_tokens(),
        },
        snapshot_paths=snaps,
        situation=sit,
    )


# ---------------------------------------------------------------------------
# 3. move_pregrasp
# ---------------------------------------------------------------------------


class MovePregraspSkill(AtomicSkill):
  """Collision-guarded transit to pre-grasp pose ending with fresh `wrist_cam` + `head_cam` check frames."""

  skill_name = "move_pregrasp"

  def __init__(
      self,
      q_pre_transit: Optional[np.ndarray],
      q_approach: np.ndarray,
      hand_pre_sliders: np.ndarray,
      head_target_pt: Optional[np.ndarray] = None,
      app_tol: float = 0.032,
      check_cams: tuple[str, ...] = ("wrist_cam", "head_cam", "base_cam"),
      timeout_s: float = 6.0,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.waypoints: list[np.ndarray] = []
    if q_pre_transit is not None and float(np.max(np.abs(q_pre_transit - q_approach))) > 0.04:
      self.waypoints.append(q_pre_transit.copy())
    self.waypoints.append(q_approach.copy())
    self.hand_pre = hand_pre_sliders.copy()
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self.app_tol = float(app_tol)
    self.check_cams = check_cams
    self._wp_idx = 0
    self._captured = False
    self.check_obs: Optional[Observation] = None

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1
    q_cur_tgt = self.waypoints[min(self._wp_idx, len(self.waypoints) - 1)]

    if self._captured:
      self.check_obs = obs
      return Action(
          yam_q_target=self.waypoints[-1],
          hand_sliders=self.hand_pre,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), SkillResult(
          skill=self.skill_name,
          status="done",
          reason="pregrasp_reached_and_imaged",
          duration_s=elapsed,
          metrics={"q_err_rad": round(float(np.max(np.abs(obs.yam_q - self.waypoints[-1]))), 4)},
      )

    is_last = self._wp_idx >= len(self.waypoints) - 1
    tol = self.app_tol if is_last else 0.055
    if _arrived(obs.yam_q, q_cur_tgt, tol=tol):
      if not is_last:
        self._wp_idx += 1
      else:
        self._captured = True
        return Action(
            yam_q_target=self.waypoints[-1],
            hand_sliders=self.hand_pre,
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=self.check_cams,
        ), None

    if elapsed >= self.timeout_s:
      # Still capture check frames even on soft timeout if close enough to pre-grasp
      self._captured = True
      return Action(
          yam_q_target=self.waypoints[-1],
          hand_sliders=self.hand_pre,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=self.check_cams,
      ), None

    return Action(
        yam_q_target=self.waypoints[self._wp_idx],
        hand_sliders=self.hand_pre,
        head_pan_tilt_target=self.head_target_pt,
        request_cameras=(),
    ), None


# ---------------------------------------------------------------------------
# 4. micro_nudge
# ---------------------------------------------------------------------------


class MicroNudgeSkill(AtomicSkill):
  """Minimal local wrist correction (`|d_xyz| <= 40 mm`, `|d_rot| <= 20 deg`) WITHOUT retreating to `unfold`."""

  skill_name = "micro_nudge"

  def __init__(
      self,
      planner: StrategyGraspPolicy,
      d_xyz_base: np.ndarray | list[float],
      d_yaw_deg: float = 0.0,
      d_pitch_deg: float = 0.0,
      hand_pre_sliders: Optional[np.ndarray] = None,
      head_target_pt: Optional[np.ndarray] = None,
      timeout_s: float = 3.0,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.planner = planner
    raw_d = np.asarray(d_xyz_base, dtype=np.float64).reshape(3)
    # Enforce strict local correction envelope: |d_xyz| <= 40 mm per axis, |d_rot| <= 20 deg
    self.d_xyz = np.clip(raw_d, -0.040, 0.040)
    self.d_yaw_deg = float(np.clip(d_yaw_deg, -20.0, 20.0))
    self.d_pitch_deg = float(np.clip(d_pitch_deg, -20.0, 20.0))
    self.hand_pre = hand_pre_sliders.copy() if hand_pre_sliders is not None else synergy_sliders("pregrasp", 0.0)
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self._q_target: Optional[np.ndarray] = None
    self._ik_failed: bool = False
    self._ik_reason: str = ""

  def _solve_local(self, obs: Observation) -> None:
    pos_cur, R_cur = _fk_grasp_site(self.planner._guard.model, obs.yam_q)
    pos_tgt = pos_cur + self.d_xyz
    R_tgt = _rz(math.radians(self.d_yaw_deg)) @ _ry(math.radians(self.d_pitch_deg)) @ R_cur
    q_hand_chk = _qhand_for_check(self.hand_pre)
    q_sol, pe, re, reason = solve_yam_ik_guarded(
        self.planner._guard.model,
        self.planner._guard,
        pos_tgt,
        R_tgt,
        [obs.yam_q.copy()] + _IK_SEEDS[:4],
        pos_tol=2.0e-3,
        rot_tol=3.5e-2,
        q_hand=q_hand_chk,
    )
    if q_sol is None or pe > 0.015 or re > 0.22:
      self._ik_failed = True
      self._ik_reason = f"micro_nudge_ik_failed:{reason}"
      return
    # Reject branch flips during micro-nudge (must remain purely local!)
    if float(np.max(np.abs(q_sol - obs.yam_q))) > 0.65:
      self._ik_failed = True
      self._ik_reason = "micro_nudge_branch_jump_rejected"
      return
    chk = self.planner._guard.check_path(obs.yam_q, q_sol, q_hand=q_hand_chk)
    if not chk.safe:
      self._ik_failed = True
      self._ik_reason = f"micro_nudge_path_blocked:{chk.violation}"
      return
    self._q_target = q_sol

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1

    if self._q_target is None and not self._ik_failed:
      self._solve_local(obs)

    if self._ik_failed or self._q_target is None:
      return Action(
          yam_q_target=obs.yam_q.copy(),
          hand_sliders=self.hand_pre,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), SkillResult(
          skill=self.skill_name,
          status="failed",
          reason=self._ik_reason or "ik_unavailable",
          duration_s=elapsed,
      )

    act = Action(
        yam_q_target=self._q_target,
        hand_sliders=self.hand_pre,
        head_pan_tilt_target=self.head_target_pt,
        request_cameras=(),
    )
    if _arrived(obs.yam_q, self._q_target, tol=0.022) or elapsed >= self.timeout_s:
      return act, SkillResult(
          skill=self.skill_name,
          status="done",
          reason="nudged_in_place",
          duration_s=elapsed,
          metrics={
              "dxyz_mm": [round(float(v) * 1000.0, 1) for v in self.d_xyz],
              "dyaw_deg": round(self.d_yaw_deg, 1),
              "dpitch_deg": round(self.d_pitch_deg, 1),
          },
      )
    return act, None


# ---------------------------------------------------------------------------
# 5. descend_contact_watch
# ---------------------------------------------------------------------------


class DescendContactWatchSkill(AtomicSkill):
  """Guarded descent that aborts cleanly (`need_adjust`) on unexpected premature finger bump."""

  skill_name = "descend_contact_watch"

  def __init__(
      self,
      planner: StrategyGraspPolicy,
      q_grasp: np.ndarray,
      hand_pre_sliders: np.ndarray,
      max_bump_ma: float = 850.0,
      watch_bumps: bool = True,
      head_target_pt: Optional[np.ndarray] = None,
      timeout_s: float = 5.5,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.planner = planner
    self.q_grasp = q_grasp.copy()
    self.hand_pre = hand_pre_sliders.copy()
    self.max_bump_ma = float(max_bump_ma)
    self.watch_bumps = bool(watch_bumps)
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self._target_pos, _ = _fk_grasp_site(planner._guard.model, q_grasp)
    self._bump_streak = 0
    self._peak_bump_ma = 0.0
    self._base_net_ma: Optional[np.ndarray] = None
    self._settled_ticks = 0

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1

    # Check premature finger contact while still > 36 mm above target grasp height
    # (allows deliberate elastic collar-rim entry on the final 35 mm of thumb_in_cav!)
    cur_pos, _ = _fk_grasp_site(self.planner._guard.model, obs.yam_q)
    dz_rem = float(cur_pos[2] - self._target_pos[2])
    net_ma = self.planner._empty_model.net_contact_ma(obs.hand_currents_ma, obs.hand_actuations_deg)
    # Capture open-air pregrasp current baseline on initial hover ticks so 0-deg hard-stop bias never false-triggers!
    if self._ticks <= 2:
      self._base_net_ma = net_ma.copy() if self._base_net_ma is None else np.maximum(self._base_net_ma, net_ma)
    delta_ma = float(np.max(net_ma - self._base_net_ma)) if self._base_net_ma is not None else float(np.max(net_ma))
    max_net = float(np.max(net_ma))
    self._peak_bump_ma = max(self._peak_bump_ma, delta_ma)

    if self.watch_bumps and self._ticks > 2 and dz_rem > 0.036 and delta_ma > 320.0 and max_net > self.max_bump_ma:
      self._bump_streak += 1
      if self._bump_streak >= 3:
        return Action(
            yam_q_target=obs.yam_q.copy(),
            hand_sliders=self.hand_pre,
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=(),
        ), SkillResult(
            skill=self.skill_name,
            status="need_adjust",
            reason="premature_finger_bump",
            duration_s=elapsed,
            metrics={"peak_bump_ma": round(delta_ma, 1), "dz_rem_mm": round(dz_rem * 1000.0, 1)},
        )
    else:
      self._bump_streak = 0

    act = Action(
        yam_q_target=self.q_grasp,
        hand_sliders=self.hand_pre,
        head_pan_tilt_target=self.head_target_pt,
        request_cameras=(),
    )
    # Require BOTH tight joint arrival AND <= 7 mm residual height (`dz_rem`) for 2 settled ticks
    # so fingers NEVER begin closing 13+ mm too early above the shoe collar!
    seated = _arrived(obs.yam_q, self.q_grasp, tol=0.016) and (dz_rem <= 0.007)
    if seated:
      self._settled_ticks += 1
    else:
      self._settled_ticks = 0
    if self._settled_ticks >= 2 or elapsed >= self.timeout_s:
      return act, SkillResult(
          skill=self.skill_name,
          status="done",
          reason="descended_clean" if self._settled_ticks >= 2 else "descend_timeout_settled",
          duration_s=elapsed,
          metrics={"peak_bump_ma": round(self._peak_bump_ma, 1), "dz_rem_mm": round(dz_rem * 1000.0, 1)},
      )
    return act, None


# ---------------------------------------------------------------------------
# 6. admittance_close
# ---------------------------------------------------------------------------


class AdmittanceCloseSkill(AtomicSkill):
  """20 Hz proportional current-admittance close wrapping `StrategyGraspPolicy._regulate_close_sliders`."""

  skill_name = "admittance_close"

  def __init__(
      self,
      planner: StrategyGraspPolicy,
      q_grasp: np.ndarray,
      synergy: str,
      target_level: float = 0.95,
      torque_limit_ma: Optional[np.ndarray] = None,
      head_target_pt: Optional[np.ndarray] = None,
      capture_before_lift_cams: tuple[str, ...] = ("head_cam", "base_cam"),
      timeout_s: float = 3.5,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.planner = planner
    self.q_grasp = q_grasp.copy()
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self.capture_cams = capture_before_lift_cams
    # Sync planner closing parameters cleanly
    self.planner._synergy = synergy
    self.planner._close_target_level = float(target_level)
    if torque_limit_ma is not None:
      self.planner._tlim_ma = np.asarray(torque_limit_ma, dtype=np.float64).reshape(7)
    self.planner._phase_ticks = 0
    self.planner._close_settled_ticks = 0
    self.planner._global_over1500_ticks = 0
    self.planner._neck_pulse_done = False

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1
    self.planner._phase_ticks = self._ticks

    done_close = self.planner._regulate_close_sliders(obs) or (elapsed >= self.timeout_s)
    req_cams = self.capture_cams if done_close else ()
    act = Action(
        yam_q_target=self.q_grasp,
        hand_sliders=self.planner._s_cur.copy(),
        hand_torque_limit_ma=self.planner._tlim_ma,
        head_pan_tilt_target=self.head_target_pt,
        request_cameras=req_cams,
    )
    if done_close:
      net_ma = self.planner._empty_model.net_contact_ma(obs.hand_currents_ma, obs.hand_actuations_deg)
      self.planner._ref_ma = net_ma.copy()
      f_acts = obs.hand_actuations_deg[3:7]
      empty_f = int(np.sum((f_acts > 222.0) | ((f_acts > 205.0) & (net_ma[3:7] < 160.0))))
      return act, SkillResult(
          skill=self.skill_name,
          status="done",
          reason="admittance_settled",
          duration_s=elapsed,
          metrics={
              "max_net_ma": round(float(np.max(net_ma[2:])), 1),
              "empty_fingers": empty_f,
              "peak_total_ma": round(float(np.max(np.abs(obs.hand_currents_ma))), 1),
          },
      )
    return act, None


# ---------------------------------------------------------------------------
# 7. test_lift_check
# ---------------------------------------------------------------------------


class TestLiftCheckSkill(AtomicSkill):
  """Critical 4-5 cm micro-lift gate with 20 Hz slip-keeper + tactile & visual lift verification."""

  skill_name = "test_lift_check"

  def __init__(
      self,
      planner: StrategyGraspPolicy,
      perception_agent: PerceptionAgent,
      q_test_lift: np.ndarray,
      target_xy: np.ndarray,
      strategy_name: str = "",
      head_target_pt: Optional[np.ndarray] = None,
      verify_cams: tuple[str, ...] = ("head_cam", "base_cam"),
      timeout_s: float = 3.5,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.planner = planner
    self.agent = perception_agent
    self.q_test_lift = q_test_lift.copy()
    self.target_xy = np.asarray(target_xy, dtype=np.float64).reshape(2)
    self.strategy_name = strategy_name
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self.verify_cams = verify_cams
    self._before_obs: Optional[Observation] = None
    self._requested_verify = False
    self._z_start_m: Optional[float] = None
    self._z_target_m: float = float(_fk_grasp_site(planner._guard.model, self.q_test_lift)[0][2])

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1
    if self._before_obs is None:
      self._before_obs = obs
      self._z_start_m = float(_fk_grasp_site(self.planner._guard.model, obs.yam_q)[0][2])

    # Continuously run 20 Hz slip-keeper & anti-windup relief during micro-lift!
    self.planner._slip_keeper_update(obs)

    fk_z_now = float(_fk_grasp_site(self.planner._guard.model, obs.yam_q)[0][2])
    dz_fk = fk_z_now - (self._z_start_m if self._z_start_m is not None else fk_z_now)
    q_err = float(np.max(np.abs(obs.yam_q - self.q_test_lift)))

    if self._requested_verify:
      lifted_ok, sit = self.agent.verify_test_lift(
          before_obs=self._before_obs,
          after_obs=obs,
          target_xy=self.target_xy,
          strategy_name=self.strategy_name,
      )
      snaps = [sit.snapshot_path] if sit.snapshot_path else []
      act = Action(
          yam_q_target=self.q_test_lift,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      )
      metrics = dict(sit.lift_check or {})
      metrics["fk_dz_mm"] = round(dz_fk * 1000.0, 1)
      metrics["q_err_rad"] = round(q_err, 4)
      return act, SkillResult(
          skill=self.skill_name,
          status="done" if lifted_ok else "need_adjust",
          reason="test_lift_verified" if lifted_ok else "test_lift_slip_detected",
          duration_s=elapsed,
          metrics=metrics,
          snapshot_paths=snaps,
          situation=sit,
      )

    # Wait until arm actually rises (>= 3.5 cm FK Z gain) or fully arrives at q_test_lift
    # (minimum 12 ticks = 0.6s so slip shows up!), never timing out before lifting!
    expected_dz = max(0.0, self._z_target_m - (self._z_start_m if self._z_start_m is not None else self._z_target_m))
    req_dz = min(0.035, max(0.020, 0.72 * expected_dz))
    arrived_lift = _arrived(obs.yam_q, self.q_test_lift, tol=0.038)
    lifted_fk = (dz_fk >= req_dz) and _arrived(obs.yam_q, self.q_test_lift, tol=0.075)
    ready_to_check = (self._ticks >= 12 and (arrived_lift or lifted_fk)) or (
        elapsed >= max(1.2, self.timeout_s - 0.15)
    )
    if ready_to_check:
      self._requested_verify = True
      return Action(
          yam_q_target=self.q_test_lift,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=self.verify_cams,
      ), None

    return Action(
        yam_q_target=self.q_test_lift,
        hand_sliders=self.planner._s_cur.copy(),
        hand_torque_limit_ma=self.planner._tlim_ma,
        head_pan_tilt_target=self.head_target_pt,
        request_cameras=(),
    ), None


# ---------------------------------------------------------------------------
# 8. lift_hold_place
# ---------------------------------------------------------------------------


class LiftHoldPlaceSkill(AtomicSkill):
  """Full lift (>=15 cm), hold (>=3.5 s continuous >=12 cm), gentle touchdown (<0.25 m/s), release & retreat."""

  skill_name = "lift_hold_place"

  def __init__(
      self,
      planner: StrategyGraspPolicy,
      q_lift: np.ndarray,
      q_place_pre: np.ndarray,
      q_place: np.ndarray,
      q_retreat_up: np.ndarray,
      hand_pre_sliders: np.ndarray,
      strategy_name: str = "",
      hold_s: float = 1.90,
      head_target_pt: Optional[np.ndarray] = None,
      timeout_s: float = 22.0,
      perception_agent: Optional[PerceptionAgent] = None,
      capture_g5_cams: tuple[str, ...] = (),
      is_real: bool = False,
      target_xy: Optional[np.ndarray] = None,
      floor_ref_obs: Optional[Observation] = None,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.planner = planner
    self.q_lift = q_lift.copy()
    self.q_place_pre = q_place_pre.copy()
    self.q_place = q_place.copy()
    self.q_retreat_up = q_retreat_up.copy()
    self.hand_pre = hand_pre_sliders.copy()
    self.strategy_name = strategy_name
    self.hold_s = float(hold_s)
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self._agent = perception_agent
    self._capture_g5_cams = tuple(capture_g5_cams)
    self._is_real = bool(is_real)
    self.target_xy = np.asarray(target_xy, dtype=np.float64).reshape(2) if target_xy is not None else None
    self._floor_ref_obs = floor_ref_obs

    self._sub = "LIFT"
    self._sub_ticks = 0
    self._hold_elapsed = 0.0
    self._last_t: Optional[float] = None
    self._hold_snap_req = False
    self._hold_snap_saved = False
    self._hold_drop_detected = False
    self._hold_check_metrics: dict[str, Any] = {}
    self._placed_snap_req = False
    self._placed_snap_saved = False
    self._snaps: list[str] = []

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    dt = max(0.01, obs.timestamp_s - self._last_t) if self._last_t is not None else 0.05
    self._last_t = obs.timestamp_s
    self._ticks += 1
    self._sub_ticks += 1

    if self._sub == "LIFT":
      self.planner._slip_keeper_update(obs)
      lift_max_ticks = 165 if self._is_real else 115
      if _arrived(obs.yam_q, self.q_lift, tol=0.025) or self._sub_ticks > lift_max_ticks:
        self._sub = "HOLD"
        self._sub_ticks = 0
        self._hold_elapsed = 0.0
      return Action(
          yam_q_target=self.q_lift,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "HOLD":
      self._hold_elapsed += dt
      self.planner._slip_keeper_update(obs)
      if self._hold_snap_req and not self._hold_snap_saved and self._agent is not None and obs.cameras:
        self._hold_snap_saved = True
        fk_z_cm = float(_fk_grasp_site(self.planner._guard.model, obs.yam_q)[0][2]) * 100.0
        peak_ma = float(np.max(np.abs(obs.hand_currents_ma)))
        hold_ok = True
        if self._is_real and self.target_xy is not None:
          hold_ok, hc_metrics = self._agent.check_g5_mid_hold(
              obs, target_xy=self.target_xy, floor_ref_obs=self._floor_ref_obs
          )
          self._hold_check_metrics = dict(hc_metrics)
          if not hold_ok:
            self._hold_drop_detected = True
        lbl = "HOLD OK" if hold_ok else "DROP DETECTED"
        clr_s = (
            f"clr={self._hold_check_metrics.get('floor_cleared', -1)} net={self._hold_check_metrics.get('max_net_ma', 0):.0f}mA"
            if self._hold_check_metrics
            else f"empty_f={int(np.sum(obs.hand_actuations_deg[3:7] > 222.0))}"
        )
        sp = self._agent._save_annotated_snapshot(
            obs,
            gate="G5_hold",
            text_lines=[
                f"G5 {lbl} t={self._hold_elapsed:.2f}/{self.hold_s:.2f}s | fk_z={fk_z_cm:.1f}cm | peak={peak_ma:.0f}mA",
                f"strat={self.strategy_name} | {clr_s}",
            ],
        )
        if sp:
          self._snaps.append(sp)
        if self._hold_drop_detected:
          # Abort cleanly from high q_lift straight to RETREAT_UNFOLD (never descend onto dropped shoe!)
          self._sub = "RETREAT_UNFOLD"
          self._sub_ticks = 0
          return Action(
              yam_q_target=ARM_POSES["unfold"],
              hand_sliders=HAND_OPEN_SLIDERS,
              head_pan_tilt_target=self.head_target_pt,
              request_cameras=(),
          ), None
      req_cams: tuple[str, ...] = ()
      if (
          self._capture_g5_cams
          and self._agent is not None
          and not self._hold_snap_req
          and self._hold_elapsed >= min(1.2, 0.5 * self.hold_s)
      ):
        self._hold_snap_req = True
        req_cams = self._capture_g5_cams
      if self._hold_elapsed >= self.hold_s and (not self._hold_snap_req or self._hold_snap_saved):
        self._sub = "PLACE_PRE"
        self._sub_ticks = 0
      return Action(
          yam_q_target=self.q_lift,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=req_cams,
      ), None

    if self._sub == "PLACE_PRE":
      self.planner._slip_keeper_update(obs)
      pre_max_ticks = 115 if self._is_real else 75
      if _arrived(obs.yam_q, self.q_place_pre, tol=0.068) or self._sub_ticks > pre_max_ticks:
        self._sub = "PLACE_DESCEND"
        self._sub_ticks = 0
      return Action(
          yam_q_target=self.q_place_pre,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "PLACE_DESCEND":
      self.planner._slip_keeper_update(obs)
      step_rad = 0.0085 if self.strategy_name in ("lying_bottle_neck_wrap", "bottle_side_wrap") else 0.0112
      delta = self.q_place - obs.yam_q
      max_d = float(np.max(np.abs(delta)))
      q_slow = obs.yam_q + delta * (step_rad / max_d) if max_d > step_rad else self.q_place
      plc_max_ticks = 135 if self._is_real else 58
      if _arrived(obs.yam_q, self.q_place, tol=0.025) or self._sub_ticks > plc_max_ticks:
        self._sub = "RELEASE"
        self._sub_ticks = 0
      return Action(
          yam_q_target=q_slow,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "RELEASE":
      open_ticks = 14.0 if self.strategy_name in ("lying_bottle_neck_wrap", "bottle_side_wrap") else 11.0
      u = min(1.0, self._sub_ticks / open_ticks)
      s_rel = (1.0 - u) * self.planner._s_cur + u * self.hand_pre
      if self._sub_ticks >= int(open_ticks) + 5:
        self._sub = "RETREAT_UP"
        self._sub_ticks = 0
      return Action(
          yam_q_target=self.q_place,
          hand_sliders=s_rel,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "RETREAT_UP":
      ret_max_ticks = 75 if self._is_real else 25
      if _arrived(obs.yam_q, self.q_retreat_up, tol=0.14) or self._sub_ticks > ret_max_ticks:
        self._sub = "RETREAT_UNFOLD"
        self._sub_ticks = 0
        req_plc = self._capture_g5_cams if (self._capture_g5_cams and self._agent is not None) else ()
        if req_plc:
          self._placed_snap_req = True
        return Action(
            yam_q_target=self.q_retreat_up,
            hand_sliders=self.hand_pre,
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=req_plc,
        ), None
      return Action(
          yam_q_target=self.q_retreat_up,
          hand_sliders=self.hand_pre,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    # RETREAT_UNFOLD
    if self._placed_snap_req and not self._placed_snap_saved and self._agent is not None and obs.cameras:
      self._placed_snap_saved = True
      sp = self._agent._save_annotated_snapshot(
          obs,
          gate="G5_placed",
          text_lines=[
              f"G5 PLACED & RETREATED | hold_s={self._hold_elapsed:.2f}s | dur={elapsed:.1f}s",
              f"strat={self.strategy_name}",
          ],
      )
      if sp:
        self._snaps.append(sp)
    q_unfold = ARM_POSES["unfold"]
    act = Action(
        yam_q_target=q_unfold,
        hand_sliders=HAND_OPEN_SLIDERS,
        head_pan_tilt_target=self.head_target_pt,
        request_cameras=(),
    )
    if _arrived(obs.yam_q, q_unfold, tol=0.045) or self._sub_ticks > 220 or elapsed >= self.timeout_s:
      out_metrics: dict[str, Any] = {"hold_s": round(self._hold_elapsed, 2)}
      if self._hold_check_metrics:
        out_metrics["g5_mid_hold_check"] = dict(self._hold_check_metrics)
      if self._hold_drop_detected:
        return act, SkillResult(
            skill=self.skill_name,
            status="failed",
            reason="g5_mid_hold_drop_detected",
            duration_s=elapsed,
            metrics=out_metrics,
            snapshot_paths=list(self._snaps),
        )
      return act, SkillResult(
          skill=self.skill_name,
          status="done",
          reason="placed_and_retreated",
          duration_s=elapsed,
          metrics=out_metrics,
          snapshot_paths=list(self._snaps),
      )
    return act, None


# ---------------------------------------------------------------------------
# 9. place_on_shelf (Multi-Layer Shoe-Rack Pair Arrangement Skill)
# ---------------------------------------------------------------------------


class PlaceOnShelfSkill(AtomicSkill):
  """Collision-safe multi-layer shelf entry, partner-aligned placement, release, and backout."""

  skill_name = "place_on_shelf"

  def __init__(
      self,
      planner: StrategyGraspPolicy,
      q_pre_entry: np.ndarray,
      q_enter_above: np.ndarray,
      q_place: np.ndarray,
      q_lift_clear: np.ndarray,
      q_backout: np.ndarray,
      hand_pre_sliders: np.ndarray,
      head_target_pt: Optional[np.ndarray] = None,
      timeout_s: float = 28.0,
      q_enter_mid: Optional[np.ndarray] = None,
      q_backout_mid: Optional[np.ndarray] = None,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.planner = planner
    self.q_pre_entry = q_pre_entry.copy()
    self.q_enter_mid = q_enter_mid.copy() if q_enter_mid is not None else None
    self.q_enter_above = q_enter_above.copy()
    self.q_place = q_place.copy()
    self.q_lift_clear = q_lift_clear.copy()
    self.q_backout_mid = q_backout_mid.copy() if q_backout_mid is not None else None
    self.q_backout = q_backout.copy()
    self.hand_pre = hand_pre_sliders.copy()
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self._sub = "PRE_ENTRY"
    self._sub_ticks = 0
    self._q_ref: Optional[np.ndarray] = None

  def _step_cursor(self, obs: Observation, q_tgt: np.ndarray, step_rad: float = 0.0110) -> np.ndarray:
    """Proportional max-norm command cursor: prevents per-joint velocity clamp upward bow!"""
    if self._q_ref is None:
      self._q_ref = obs.yam_q.copy()
    delta = q_tgt - self._q_ref
    max_d = float(np.max(np.abs(delta)))
    if max_d > step_rad:
      self._q_ref = self._q_ref + delta * (step_rad / max_d)
    else:
      self._q_ref = q_tgt.copy()
    return self._q_ref.copy()

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1
    self._sub_ticks += 1

    if self._sub == "PRE_ENTRY":
      self.planner._slip_keeper_update(obs)
      q_cmd = self._step_cursor(obs, self.q_pre_entry, step_rad=0.0110)
      if _arrived(obs.yam_q, self.q_pre_entry, tol=0.045) or self._sub_ticks > 165:
        self._sub = "ENTER_MID" if self.q_enter_mid is not None else "ENTER_ABOVE"
        self._sub_ticks = 0
        self._q_ref = obs.yam_q.copy()
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "ENTER_MID" and self.q_enter_mid is not None:
      self.planner._slip_keeper_update(obs)
      q_cmd = self._step_cursor(obs, self.q_enter_mid, step_rad=0.0105)
      if _arrived(obs.yam_q, self.q_enter_mid, tol=0.032) or self._sub_ticks > 120:
        self._sub = "ENTER_ABOVE"
        self._sub_ticks = 0
        self._q_ref = obs.yam_q.copy()
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "ENTER_ABOVE":
      self.planner._slip_keeper_update(obs)
      q_cmd = self._step_cursor(obs, self.q_enter_above, step_rad=0.0105)
      if _arrived(obs.yam_q, self.q_enter_above, tol=0.030) or self._sub_ticks > 165:
        self._sub = "DESCEND_PLACE"
        self._sub_ticks = 0
        self._q_ref = obs.yam_q.copy()
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "DESCEND_PLACE":
      self.planner._slip_keeper_update(obs)
      q_slow = self._step_cursor(obs, self.q_place, step_rad=0.0105)
      if _arrived(obs.yam_q, self.q_place, tol=0.028) or self._sub_ticks > 115:
        self._sub = "RELEASE"
        self._sub_ticks = 0
        self._q_ref = obs.yam_q.copy()
      return Action(
          yam_q_target=q_slow,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "RELEASE":
      # Open fingers wide to pregrasp (keeping thumb_abd=0.72 so thumb never sweeps sideways
      # into the collar wall and wedges!). Wait 8 ticks for shoe weight to settle on Layer 2.
      open_ticks = 11.0
      u = min(1.0, self._sub_ticks / open_ticks)
      s_rel = (1.0 - u) * self.planner._s_cur + u * self.hand_pre
      if self._sub_ticks >= int(open_ticks) + 8:
        self._sub = "LIFT_CLEAR"
        self._sub_ticks = 0
        self._q_ref = obs.yam_q.copy()
      return Action(
          yam_q_target=self.q_place,
          hand_sliders=s_rel,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "LIFT_CLEAR":
      q_cmd = self._step_cursor(obs, self.q_lift_clear, step_rad=0.0105)
      if _arrived(obs.yam_q, self.q_lift_clear, tol=0.036) or self._sub_ticks > 55:
        self._sub = "BACKOUT_MID" if self.q_backout_mid is not None else "BACKOUT"
        self._sub_ticks = 0
        self._q_ref = obs.yam_q.copy()
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=self.hand_pre,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "BACKOUT_MID" and self.q_backout_mid is not None:
      q_cmd = self._step_cursor(obs, self.q_backout_mid, step_rad=0.0105)
      if _arrived(obs.yam_q, self.q_backout_mid, tol=0.045) or self._sub_ticks > 90:
        self._sub = "BACKOUT"
        self._sub_ticks = 0
        self._q_ref = obs.yam_q.copy()
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=self.hand_pre,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    if self._sub == "BACKOUT":
      q_cmd = self._step_cursor(obs, self.q_backout, step_rad=0.0110)
      if _arrived(obs.yam_q, self.q_backout, tol=0.090) or self._sub_ticks > 85:
        self._sub = "RETREAT_UNFOLD"
        self._sub_ticks = 0
        self._q_ref = obs.yam_q.copy()
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=self.hand_pre,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    # RETREAT_UNFOLD
    q_unfold = ARM_POSES["unfold"]
    act = Action(
        yam_q_target=q_unfold,
        hand_sliders=HAND_OPEN_SLIDERS,
        head_pan_tilt_target=self.head_target_pt,
        request_cameras=(),
    )
    if _arrived(obs.yam_q, q_unfold, tol=0.045) or self._sub_ticks > 200 or elapsed >= self.timeout_s:
      return act, SkillResult(
          skill=self.skill_name,
          status="done",
          reason="shelf_placed_and_retreated",
          duration_s=elapsed,
      )
    return act, None


# ---------------------------------------------------------------------------
# 10. recover_local
# ---------------------------------------------------------------------------


class RecoverLocalSkill(AtomicSkill):
  """Graduated recovery favoring tiny local adjustments over full resets."""

  skill_name = "recover_local"

  def __init__(
      self,
      mode: Literal["open_in_place", "lift_clear_and_rescan", "safe_park"],
      q_clear_pose: Optional[np.ndarray] = None,
      hand_pre_sliders: Optional[np.ndarray] = None,
      head_target_pt: Optional[np.ndarray] = None,
      rescan_cams: tuple[str, ...] = ("wrist_cam", "head_cam", "base_cam"),
      timeout_s: float = 6.0,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    self.mode = mode
    self.q_clear = q_clear_pose.copy() if q_clear_pose is not None else ARM_POSES["shoe_obs"].copy()
    self.hand_pre = hand_pre_sliders.copy() if hand_pre_sliders is not None else synergy_sliders("pregrasp", 0.0)
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self.rescan_cams = rescan_cams
    self._q_open_hold: Optional[np.ndarray] = None
    self._captured = False
    self.rescan_obs: Optional[Observation] = None

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1
    if self._q_open_hold is None:
      self._q_open_hold = obs.yam_q.copy()

    if self.mode == "open_in_place":
      act = Action(
          yam_q_target=self._q_open_hold,
          hand_sliders=self.hand_pre,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      )
      if self._ticks >= 8 or elapsed >= min(self.timeout_s, 1.0):
        return act, SkillResult(
            skill=self.skill_name,
            status="done",
            reason="opened_in_place",
            duration_s=elapsed,
            metrics={"mode": self.mode},
        )
      return act, None

    if self.mode == "lift_clear_and_rescan":
      if self._ticks <= 8:
        # Open smoothly first before lifting clear so fingers never drag object!
        return Action(
            yam_q_target=self._q_open_hold,
            hand_sliders=self.hand_pre,
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=(),
        ), None
      if self._captured:
        self.rescan_obs = obs
        return Action(
            yam_q_target=self.q_clear,
            hand_sliders=HAND_OPEN_SLIDERS,
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=(),
        ), SkillResult(
            skill=self.skill_name,
            status="done",
            reason="lifted_clear_and_rescanned",
            duration_s=elapsed,
            metrics={"mode": self.mode},
        )
      if _arrived(obs.yam_q, self.q_clear, tol=0.050) or elapsed >= max(1.0, self.timeout_s - 0.35):
        self._captured = True
        return Action(
            yam_q_target=self.q_clear,
            hand_sliders=HAND_OPEN_SLIDERS,
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=self.rescan_cams,
        ), None
      return Action(
          yam_q_target=self.q_clear,
          hand_sliders=HAND_OPEN_SLIDERS,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    # safe_park -> open cleanly in place first, then smoothly return to unfold
    if self._ticks <= 8:
      return Action(
          yam_q_target=self._q_open_hold,
          hand_sliders=HAND_OPEN_SLIDERS,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None
    q_unfold = ARM_POSES["unfold"]
    act = Action(
        yam_q_target=q_unfold,
        hand_sliders=HAND_OPEN_SLIDERS,
        head_pan_tilt_target=self.head_target_pt,
        request_cameras=(),
    )
    if _arrived(obs.yam_q, q_unfold, tol=0.045) or elapsed >= self.timeout_s:
      return act, SkillResult(
          skill=self.skill_name,
          status="done",
          reason="safe_parked_unfold",
          duration_s=elapsed,
          metrics={"mode": self.mode},
      )
    return act, None

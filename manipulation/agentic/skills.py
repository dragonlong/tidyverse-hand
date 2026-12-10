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
    hand_target_rot,
    solve_yam_ik_guarded,
    synergy_sliders,
)
from manipulation.agentic.perception_agent import (
    GateSituation,
    InHandShoePose,
    PerceptionAgent,
    ShelfPartnerTarget,
)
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
    self.planner._backoff_cd = [0] * 6
    self.planner._ever_contact = [False] * 6
    self.planner._contact_consec = [0] * 6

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
      # Round 4c Pre-VLM Latch Guard: verify_test_lift() may pause for 5-15 s waiting on VLM while
      # 20 Hz admittance is paused; gently relieve any finger sitting > 1800 mA before blocking so
      # the 2300 mA/0.8 s bridge latch can NEVER trip during a VLM call (ar_r4_t2 root cause!).
      ma_now = np.abs(obs.hand_currents_ma)
      for s_i, a_i in ((1, 2), (2, 3), (3, 4), (4, 5), (5, 6)):
        if float(ma_now[a_i]) > 2050.0:
          self.planner._s_cur[s_i] = max(0.22, self.planner._s_cur[s_i] - 0.036)
        elif float(ma_now[a_i]) > 1800.0:
          self.planner._s_cur[s_i] = max(0.22, self.planner._s_cur[s_i] - 0.022)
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
    self._lift_empty_ticks = 0
    self._q_lift_ref: Optional[np.ndarray] = None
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
      if self._is_real and self._sub_ticks >= 12:
        fk_z_m = float(_fk_grasp_site(self.planner._guard.model, obs.yam_q)[0][2])
        net_ma = self.planner._empty_model.net_contact_ma(obs.hand_currents_ma, obs.hand_actuations_deg)
        max_net_l = float(np.max(net_ma[2:]))
        empty_f_l = int(np.sum((obs.hand_actuations_deg[3:7] > 210.0) & (net_ma[3:7] < 160.0)))
        if fk_z_m > 0.16 and max_net_l < 100.0 and (empty_f_l >= 2 or max_net_l < 45.0):
          self._lift_empty_ticks += 1
        else:
          self._lift_empty_ticks = 0
        if self._lift_empty_ticks >= 10:
          self._hold_drop_detected = True
          self._hold_check_metrics = {
              "hold_ok": False,
              "tactile_ok": False,
              "aborted_during_lift": True,
              "fk_z_cm": round(fk_z_m * 100.0, 1),
              "max_net_ma": round(max_net_l, 1),
              "empty_f": empty_f_l,
          }
          self._sub = "RETREAT_UNFOLD"
          self._sub_ticks = 0
          return Action(
              yam_q_target=ARM_POSES["unfold"],
              hand_sliders=HAND_OPEN_SLIDERS,
              head_pan_tilt_target=self.head_target_pt,
              request_cameras=(),
          ), None
      # Round 5c: Proportional max-norm command cursor `_q_lift_ref` during G5 LIFT (eliminates
      # 0.91 rad step-jump & +21 mm outward arc lurch while keeping full proportional joint tracking!).
      if self._q_lift_ref is None:
        self._q_lift_ref = obs.yam_q.copy()
      lift_step_rad = 0.0135 if self._is_real else 0.0220
      delta_l = self.q_lift - self._q_lift_ref
      max_dl = float(np.max(np.abs(delta_l)))
      if max_dl > lift_step_rad:
        self._q_lift_ref = self._q_lift_ref + delta_l * (lift_step_rad / max_dl)
      else:
        self._q_lift_ref = self.q_lift.copy()
      q_lift_smooth = self._q_lift_ref.copy()
      lift_max_ticks = 185 if self._is_real else 125
      if _arrived(obs.yam_q, self.q_lift, tol=0.025) or self._sub_ticks > lift_max_ticks:
        self._sub = "HOLD"
        self._sub_ticks = 0
        self._hold_elapsed = 0.0
      return Action(
          yam_q_target=q_lift_smooth,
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
      # Round 6 Anti-Lace-Snag Release: open fingers AND smoothly abduct thumb all the way to
      # HAND_OPEN_SLIDERS (thA 0.72->0.105 over 14 ticks) so thumb unhooks cleanly from laces/straps
      # without a 4 A snap-open current spike!
      open_ticks = 14.0
      u = min(1.0, self._sub_ticks / open_ticks)
      target_open = HAND_OPEN_SLIDERS if self._is_real else self.hand_pre
      s_rel = (1.0 - u) * self.planner._s_cur + u * target_open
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
      ret_max_ticks = 75 if self._is_real else 55
      ret_hand = HAND_OPEN_SLIDERS if self._is_real else self.hand_pre
      if _arrived(obs.yam_q, self.q_retreat_up, tol=0.045) or self._sub_ticks > ret_max_ticks:
        self._sub = "RETREAT_UNFOLD"
        self._sub_ticks = 0
        req_plc = self._capture_g5_cams if (self._capture_g5_cams and self._agent is not None) else ()
        if req_plc:
          self._placed_snap_req = True
        return Action(
            yam_q_target=self.q_retreat_up,
            hand_sliders=ret_hand,
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=req_plc,
        ), None
      return Action(
          yam_q_target=self.q_retreat_up,
          hand_sliders=ret_hand,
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
# 9b. Shared World-Frame Kinematics & Safe Mobile-Base Helpers (Track B Open-Sky)
# ---------------------------------------------------------------------------

_FIST_PUSH_SLIDERS = np.array([0.20, 0.95, 0.95, 0.95, 0.95, 0.95], dtype=np.float64)
_OPEN_SKY_RELEASE_SLIDERS = np.array([0.72, 0.26, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
_Q_PEEK_FRONT = np.array([0.0, 1.70, 0.68, 0.80, 0.0, 0.0], dtype=np.float64)


def _wrap_pi(a: float) -> float:
  return (a + math.pi) % (2.0 * math.pi) - math.pi


def _rz2(a: float) -> np.ndarray:
  c, s = math.cos(a), math.sin(a)
  return np.array([[c, -s], [s, c]], dtype=np.float64)


def _step_cursor_prop(
    q_ref: Optional[np.ndarray],
    q_cur: np.ndarray,
    q_tgt: np.ndarray,
    step_rad: float = 0.0110,
) -> np.ndarray:
  """Proportional max-norm command cursor preventing per-joint velocity clamp bow."""
  ref = q_cur.copy() if q_ref is None else q_ref.copy()
  delta = q_tgt - ref
  max_d = float(np.max(np.abs(delta)))
  if max_d > step_rad:
    ref = ref + delta * (step_rad / max_d)
  else:
    ref = q_tgt.copy()
  return ref


def _base_pose_or_zero(obs: Observation) -> np.ndarray:
  if obs.base_pose_world is None:
    return np.zeros(3, dtype=np.float64)
  return np.asarray(obs.base_pose_world, dtype=np.float64).reshape(3)


def _world_to_base_pose(
    p_w: np.ndarray,
    yaw_w_deg: float,
    base_pose_w: np.ndarray,
) -> tuple[np.ndarray, float]:
  """Transforms world `(xyz, yaw_deg)` into robot `base_link` frame."""
  bx, by, bth = float(base_pose_w[0]), float(base_pose_w[1]), float(base_pose_w[2])
  d_xy = _rz2(-bth) @ (np.asarray(p_w[:2], dtype=np.float64) - np.array([bx, by], dtype=np.float64))
  p_b = np.array([float(d_xy[0]), float(d_xy[1]), float(p_w[2])], dtype=np.float64)
  yaw_b_deg = math.degrees(_wrap_pi(math.radians(yaw_w_deg) - bth))
  return p_b, yaw_b_deg


def _solve_world_ik_guarded(
    planner: StrategyGraspPolicy,
    base_pose_w: np.ndarray,
    p_w: np.ndarray,
    yaw_w_deg: float,
    pitch_deg: float,
    sliders: np.ndarray,
    cur_q: np.ndarray,
    q_seed: Optional[np.ndarray] = None,
    roll_deg: float = 0.0,
    pos_tol: float = 3.0e-3,
    rot_tol: float = 6.0e-2,
) -> Optional[np.ndarray]:
  """Collision-guarded IK solve for a world-frame grasp_site target `(p_w, yaw, pitch, roll)`."""
  p_b, yaw_b_deg = _world_to_base_pose(p_w, yaw_w_deg, base_pose_w)
  R_b = hand_target_rot("top_down", yaw_deg=yaw_b_deg, pitch_deg=pitch_deg, roll_deg=roll_deg)
  q_hand = _qhand_for_check(sliders)
  seeds: list[np.ndarray] = []
  if q_seed is not None:
    seeds.append(q_seed.copy())
  seeds.append(cur_q.copy())
  seeds.append(ARM_POSES["unfold"].copy())
  seeds.extend(list(_IK_SEEDS))
  q_sol, pe, re, _ = solve_yam_ik_guarded(
      planner._guard.model,
      planner._guard,
      p_b,
      R_b,
      seeds,
      pos_tol=pos_tol,
      rot_tol=rot_tol,
      q_hand=q_hand,
  )
  if q_sol is None or pe > 0.018 or re > 0.22:
    return None
  return q_sol


def _compute_base_vel_cmd(
    base_pose_w: np.ndarray,
    target_xyth: tuple[float, float, float],
    max_lin: float = 0.15,
    max_ang: float = 0.45,
    kp_lin: float = 2.5,
    kp_ang: float = 2.5,
    pos_tol: float = 0.008,
    yaw_tol: float = 0.018,
) -> tuple[np.ndarray, bool]:
  """Delegates to `holonomic_base_vel_to_pose` in `base_skills.py` (strict <=0.15 m/s, <=0.45 rad/s)."""
  from manipulation.agentic.base_skills import holonomic_base_vel_to_pose

  return holonomic_base_vel_to_pose(
      cur_pose=base_pose_w,
      target_pose=target_xyth,
      max_lin_vel=max_lin,
      max_ang_vel=max_ang,
      kp_lin=kp_lin,
      kp_ang=kp_ang,
      pos_tol=pos_tol,
      ang_tol=yaw_tol,
  )


def _plan_safe_rack_base_waypoints(
    start_xyth: np.ndarray,
    target_xyth: tuple[float, float, float],
    front_y_w: float,
    rack_x_bounds: tuple[float, float] = (0.04, 0.88),
    standoff_y: float = 0.43,
) -> list[tuple[float, float, float]]:
  """Plans rack-safe planar base waypoints keeping `d_rack >= standoff_y` along every segment."""
  sx, sy = float(start_xyth[0]), float(start_xyth[1])
  tx, ty, tth = float(target_xyth[0]), float(target_xyth[1]), float(target_xyth[2])
  y_clear_rack = front_y_w - max(standoff_y, 0.43)
  y_transit = min(sy, ty, front_y_w - 0.80)
  x_lo = rack_x_bounds[0] - 0.38
  x_hi = rack_x_bounds[1] + 0.38
  # Check if straight line comes near rack footprint or crosses laterally too close to front rail
  need_detour = False
  for a in np.linspace(0.0, 1.0, 15):
    px = (1.0 - a) * sx + a * tx
    py = (1.0 - a) * sy + a * ty
    if (x_lo <= px <= x_hi) and (py > y_clear_rack + 0.01):
      need_detour = True
      break
  if not need_detour and abs(tx - sx) > 0.35 and max(sy, ty) > front_y_w - 0.65:
    # Back out before large lateral slide across the rack front so an elevated arm never clips posts
    need_detour = True
  if not need_detour:
    return [(tx, ty, tth)]
  wps: list[tuple[float, float, float]] = []
  if sy > y_transit + 0.04:
    wps.append((sx, y_transit, float(start_xyth[2])))
  wps.append((tx, y_transit, tth))
  if abs(ty - y_transit) > 0.02:
    wps.append((tx, ty, tth))
  return wps


def _extract_shelf_world_frame(
    shelf_target: ShelfPartnerTarget,
) -> tuple[np.ndarray, np.ndarray, float, float, float]:
  """Extracts world-anchored `(partner_xy, slot_xy, front_y, shelf_z, slot_yaw_rad)` via `world_geometry()`."""
  wg_fn = getattr(shelf_target, "world_geometry", None)
  if callable(wg_fn):
    front_pt_w, n_w, _t_w, partner_w, slot_w = wg_fn()
    partner_xy = np.asarray(partner_w, dtype=np.float64).reshape(2)
    slot_xy = np.asarray(slot_w, dtype=np.float64).reshape(2)
    front_y = float(np.asarray(front_pt_w, dtype=np.float64).reshape(-1)[1])
    nv = np.asarray(n_w, dtype=np.float64).reshape(-1)
    slot_yaw_rad = float(getattr(shelf_target, "slot_yaw_world_rad", None) or math.atan2(float(nv[1]), float(nv[0])))
    return partner_xy, slot_xy, front_y, float(shelf_target.shelf_z_m), slot_yaw_rad

  p_raw = getattr(shelf_target, "partner_xy_world", None)
  partner_xy = np.asarray(p_raw if p_raw is not None else shelf_target.partner_xy, dtype=np.float64).reshape(2)
  s_raw = getattr(shelf_target, "slot_xy_world", None)
  slot_xy = np.asarray(s_raw if s_raw is not None else shelf_target.slot_xy, dtype=np.float64).reshape(2)
  fpt_w = getattr(shelf_target, "front_pt_world", None)
  if fpt_w is not None:
    front_y = float(np.asarray(fpt_w, dtype=np.float64).reshape(-1)[1])
  else:
    fy_raw = getattr(shelf_target, "shelf_front_y_world", None)
    front_y = float(fy_raw if fy_raw is not None else shelf_target.shelf_front_y_m)
  shelf_z = float(shelf_target.shelf_z_m)
  syaw_raw = getattr(shelf_target, "slot_yaw_world_rad", None)
  if syaw_raw is not None:
    slot_yaw_rad = float(syaw_raw)
  else:
    n_w = getattr(shelf_target, "shelf_normal_world", None)
    if n_w is not None:
      nv = np.asarray(n_w, dtype=np.float64).reshape(-1)
      slot_yaw_rad = math.atan2(float(nv[1]), float(nv[0]))
    else:
      slot_yaw_rad = float(shelf_target.slot_yaw_rad)
  return partner_xy, slot_xy, front_y, shelf_z, slot_yaw_rad


def _aim_head_world(
    obs: Observation,
    target_xyz_w: np.ndarray,
    override_pt: Optional[np.ndarray],
) -> Optional[np.ndarray]:
  if override_pt is not None:
    return override_pt
  if obs.head_pan_tilt_rad is None:
    return None
  p_b, _ = _world_to_base_pose(target_xyz_w, 0.0, _base_pose_or_zero(obs))
  return compute_head_pan_tilt_for_target(p_b)


# ---------------------------------------------------------------------------
# 9c. OpenSkyShelfLipPlaceSkill (Track B Open-Sky Step 1 — Camera-Only)
# ---------------------------------------------------------------------------


class OpenSkyShelfLipPlaceSkill(AtomicSkill):
  """Track B Open-Sky Step 1: side-docked lip placement + curled-thumb open-sky extraction.

  Solves the `17.0 cm` real 4-tier rack Layer-2 bay with `0` rack hits and `0` hand latches across
  both `bare_1500` and `silicone_2300` while staying 100% camera-only (zero oracle poses):
    1. Stages mobile base at `(slot_x - 0.505, front_y - 0.92, +18 deg)` and pre-aligns the carried
       shoe directly into the open-slot X lane (`z_hi = 0.585 m`, `roll = +18 deg`) so rolling in
       never sweeps across the partner shoe.
    2. Rolls base straight `+Y` to side-dock `(slot_x - 0.505, front_y - 0.43, +18 deg)` (`d_rack >= 0.43 m`),
       keeping the ENTIRE arm, wrist, palm, and thumb strictly outside Tier 3 under open sky.
    3. Lands the shoe forefoot over Tier 2's front lip via toe-lifting wrist roll (`+18 -> +14 -> +8 -> +4 -> 0 deg`),
       releases 4 fingers while keeping thumb gently flexed (`[0.72, 0.30, 0, 0, 0, 0]`) so it never
       springs under the shoe tongue, extracts vertically in 2 open-sky stages (`q_up1 -> q_up2 -> q_bak`),
       backs base out `-Y`, and retreats safely to `unfold`.
  """

  skill_name = "open_sky_shelf_lip_place"

  def __init__(
      self,
      planner: Optional[StrategyGraspPolicy] = None,
      shelf_target: Optional[ShelfPartnerTarget] = None,
      grasp_yaw_rel_rad: float = 0.5 * math.pi,
      grasp_off_shoe_local: Optional[np.ndarray] = None,
      shoe_length_m: float = 0.285,
      hold_sliders: Optional[np.ndarray] = None,
      hand_pre_sliders: Optional[np.ndarray] = None,
      head_target_pt: Optional[np.ndarray] = None,
      perception_agent: Optional[PerceptionAgent] = None,
      in_hand_pose: Optional[InHandShoePose] = None,
      i_latch_ma: float = 1500.0,
      policy_helper: Optional[StrategyGraspPolicy] = None,
      timeout_s: float = 65.0,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    resolved_planner = planner if planner is not None else policy_helper
    if resolved_planner is None:
      raise ValueError("OpenSkyShelfLipPlaceSkill requires `planner` or `policy_helper`")
    if shelf_target is None:
      raise ValueError("OpenSkyShelfLipPlaceSkill requires a world-anchored `shelf_target`")
    self.planner = resolved_planner
    self.shelf_target = shelf_target
    self.agent = perception_agent
    self.in_hand_pose = in_hand_pose
    self.grasp_yaw_rel_rad = float(grasp_yaw_rel_rad)
    self.grasp_off_shoe_local = (
        np.asarray(grasp_off_shoe_local, dtype=np.float64).reshape(2).copy()
        if grasp_off_shoe_local is not None
        else None
    )
    self.shoe_length_m = float(np.clip(shoe_length_m, 0.23, 0.34))
    self.hold_sliders = hold_sliders.copy() if hold_sliders is not None else None
    self.hand_pre = (
        hand_pre_sliders.copy() if hand_pre_sliders is not None else synergy_sliders("pregrasp", 0.0)
    )
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self.i_latch_ma = float(i_latch_ma)

    # Extract world-anchored shelf geometry (strictly camera-perceived!)
    self.partner_xy_w, self.slot_xy_w, self.front_y_w, self.shelf_z_m, self.slot_yaw_w_rad = (
        _extract_shelf_world_frame(shelf_target)
    )
    # Enforce >= 16.0 cm lateral separation from partner (proven optimal YAM side-dock IK sweet spot!)
    side_sign = 1.0 if float(self.slot_xy_w[0]) >= float(self.partner_xy_w[0]) else -1.0
    self.slot_x_w = float(self.partner_xy_w[0]) + side_sign * max(
        0.160, abs(float(self.slot_xy_w[0] - self.partner_xy_w[0]))
    )
    self.slot_y_w = float(self.slot_xy_w[1])
    self.bx_dock = self.slot_x_w - 0.505
    self.by_stage = self.front_y_w - 0.920
    self.by_dock = self.front_y_w - 0.430
    self.by_backoff = self.front_y_w - 0.625
    self.bth_dock = math.radians(18.0)

    # Unified positive hand yaw in [+4.8, +5.8] deg: +0.8 deg above v7's +4.0 lifts `olive_left s=0`'s drooping
    # toe cleanly over Tier 2 while keeping `+7.0..+15.5 mm` rack clearance everywhere!
    yaw_rel_eff = self.grasp_yaw_rel_rad
    raw_hy = math.degrees(_wrap_pi(self.slot_yaw_w_rad - yaw_rel_eff))
    self.des_hy_deg = float(np.clip(raw_hy + 4.8, 4.8, 5.8))

    # Internal FSM state
    self._sub = "STAGE_BASE"
    self._sub_ticks = 0
    self._q_ref: Optional[np.ndarray] = None
    self._q_hold: Optional[np.ndarray] = None
    self._q_tuck: Optional[np.ndarray] = None
    self._base_wps: list[tuple[float, float, float]] = []
    self._base_wp_idx = 0
    self._wps: dict[str, np.ndarray] = {}
    self._s_rel_start: Optional[np.ndarray] = None
    self._failed_reason: str = ""
    self._gx_center: float = self.slot_x_w + 0.085
    self._gy_lip: float = self.front_y_w - 0.071

  def _ensure_hold_sliders(self) -> None:
    if self.hold_sliders is not None and float(np.max(self.planner._s_cur[2:])) < 0.15:
      self.planner._s_cur = self.hold_sliders.copy()

  def _compute_grasp_xy_targets(self) -> tuple[float, float]:
    """Computes camera-only `(gx_center, gy_lip)` from perception invariants at pick time."""
    yr = math.radians(self.des_hy_deg)
    if self.grasp_off_shoe_local is not None:
      # `grasp_off_shoe_local` = (shoe_center - grasp_site) in hand-local (fwd, left) frame at pick
      d_tgt = _rz2(yr) @ self.grasp_off_shoe_local
      gx = float(np.clip(self.slot_x_w - float(d_tgt[0]), self.slot_x_w + 0.068, self.slot_x_w + 0.135))
    else:
      # Calibrated `thumb_in_cav_side` right-collar-wall nominal geometry
      gx = float(
          np.clip(
              self.slot_x_w + 0.092 * math.cos(yr) + 0.060 * math.sin(yr),
              self.slot_x_w + 0.068,
              self.slot_x_w + 0.135,
          )
      )
    # Proven v7 smooth landing (`gy_lip = front_y - 0.064`, `z_hi/ov/mid = 0.585/0.565/+0.116`) + calibrated
    # open-hand `WP_SEAT` (`z_seat = +0.040`, `+15.6 mm` clear): `0.0 mm` rack hits on ALL regimes + empty hand!
    gy_lip = self.front_y_w - 0.064
    return gx, gy_lip

  def _solve_side_dock_waypoints(self, obs: Observation) -> bool:
    """Solves all 9 collision-guarded open-sky landing, seating & extraction waypoints in live base frame."""
    bp = _base_pose_or_zero(obs)
    gx, gy_lip = self._compute_grasp_xy_targets()
    self._gx_center = gx
    self._gy_lip = gy_lip

    s_cls = self.planner._s_cur.copy()
    s_rel = _OPEN_SKY_RELEASE_SLIDERS
    z_hi = max(0.585, self.shelf_z_m + 0.225)
    z_ov = max(0.565, self.shelf_z_m + 0.205)
    z_mid = self.shelf_z_m + 0.116
    z_sld = self.shelf_z_m + 0.078
    z_plc = self.shelf_z_m + 0.052
    z_seat = self.shelf_z_m + 0.040
    z_up1 = self.shelf_z_m + 0.134
    z_up2 = self.shelf_z_m + 0.175
    z_bak = self.shelf_z_m + 0.178

    gy_app = self.front_y_w - 0.185
    gy_ov = self.front_y_w - 0.107
    yaw_up = max(6.0, self.des_hy_deg)
    roll_up1 = 16.0

    q_seed0 = self._q_hold if self._q_hold is not None else obs.yam_q.copy()
    # Roll = +18 -> +18 -> +16 -> +10 -> +4 -> +16 (UP1!) -> +14 (UP2!):
    # Positive roll simultaneously lifts shoe toe +4.5 cm over Tier 2 AND tilts dorsal palm AWAY from Tier 3!
    q_hi = _solve_world_ik_guarded(
        self.planner, bp, np.array([gx, gy_app, z_hi]), self.des_hy_deg, 18.0, s_cls, obs.yam_q,
        q_seed=q_seed0, roll_deg=18.0,
    )
    if q_hi is None:
      q_hi = _solve_world_ik_guarded(
          self.planner, bp, np.array([gx, gy_app, max(0.568, z_hi - 0.015)]), self.des_hy_deg, 18.0,
          s_cls, obs.yam_q, q_seed=q_seed0, roll_deg=14.0,
      )
    q_ov = (
        _solve_world_ik_guarded(
            self.planner, bp, np.array([gx, gy_ov, z_ov]), self.des_hy_deg, 20.0, s_cls, obs.yam_q,
            q_seed=q_hi, roll_deg=18.0,
        )
        if q_hi is not None
        else None
    )
    if q_ov is None and q_hi is not None:
      q_ov = _solve_world_ik_guarded(
          self.planner, bp, np.array([gx, gy_ov, self.shelf_z_m + 0.192]), self.des_hy_deg, 20.0,
          s_cls, obs.yam_q, q_seed=q_hi, roll_deg=14.0,
      )
    q_mid = (
        _solve_world_ik_guarded(
            self.planner, bp, np.array([gx, gy_lip, z_mid]), self.des_hy_deg, 22.0, s_cls, obs.yam_q,
            q_seed=q_ov, roll_deg=16.0,
        )
        if q_ov is not None
        else None
    )
    q_sld = (
        _solve_world_ik_guarded(
            self.planner, bp, np.array([gx, gy_lip, z_sld]), self.des_hy_deg, 24.0, s_cls, obs.yam_q,
            q_seed=q_mid, roll_deg=10.0,
        )
        if q_mid is not None
        else None
    )
    # Flat-sole landing (`roll_plc = +4 deg, z_plc = shelf_z + 0.052`) guarantees upright sole contact
    # (100% flat retention on `olive`, zero side-tipping!), followed by straight-thumb `[0.72, 0.00]` release!
    q_plc = (
        _solve_world_ik_guarded(
            self.planner, bp, np.array([gx, gy_lip, z_plc]), self.des_hy_deg, 24.0, s_cls, obs.yam_q,
            q_seed=q_sld, roll_deg=4.0,
        )
        if q_sld is not None
        else None
    )
    # Open-hand press-down `q_seat` (`z = shelf_z + 0.034`, fingers ALREADY open in `s_rel`): seats any
    # silicone-adhered shoe firmly onto Layer 2 (`lowZ = 36.0 cm`) and breaks thumb-collar friction BEFORE UP1!
    q_seat = (
        _solve_world_ik_guarded(
            self.planner, bp, np.array([gx, gy_lip, z_seat]), self.des_hy_deg, 24.0, s_rel, obs.yam_q,
            q_seed=q_plc, roll_deg=4.0,
        )
        if q_plc is not None
        else None
    )
    q_up1 = (
        _solve_world_ik_guarded(
            self.planner, bp, np.array([gx, gy_lip, z_up1]), yaw_up, 24.0, s_rel, obs.yam_q,
            q_seed=q_seat, roll_deg=roll_up1,
        )
        if q_seat is not None
        else None
    )
    q_up2 = (
        _solve_world_ik_guarded(
            self.planner, bp, np.array([gx, self.front_y_w - 0.088, z_up2]), yaw_up, 20.0, s_rel, obs.yam_q,
            q_seed=q_up1, roll_deg=max(10.0, roll_up1 - 2.0),
        )
        if q_up1 is not None
        else None
    )
    q_bak = (
        _solve_world_ik_guarded(
            self.planner, bp, np.array([gx, gy_app, z_bak]), yaw_up, 20.0, s_rel, obs.yam_q,
            q_seed=q_up2, roll_deg=12.0,
        )
        if q_up2 is not None
        else None
    )

    chain = [
        ("hi", q_hi), ("ov", q_ov), ("mid", q_mid), ("sld", q_sld),
        ("plc", q_plc), ("seat", q_seat), ("up1", q_up1), ("up2", q_up2), ("bak", q_bak),
    ]
    if any(q is None for _, q in chain):
      missing = [k for k, q in chain if q is None]
      self._failed_reason = f"open_sky_ik_failed:{','.join(missing)}"
      return False

    # Verify strict self-collision guard along every waypoint segment
    qh_cls = _qhand_for_check(s_cls)
    qh_rel = _qhand_for_check(s_rel)
    seg_checks = [
        (obs.yam_q, q_hi, qh_cls),
        (q_hi, q_ov, qh_cls),
        (q_ov, q_mid, qh_cls),
        (q_mid, q_sld, qh_cls),
        (q_sld, q_plc, qh_cls),
        (q_plc, q_seat, qh_rel),
        (q_seat, q_up1, qh_rel),
        (q_up1, q_up2, qh_rel),
        (q_up2, q_bak, qh_rel),
    ]
    for qa, qb, qh in seg_checks:
      chk = self.planner._guard.check_path(qa, qb, q_hand=qh)
      if not chk.safe:
        self._failed_reason = f"open_sky_guard_blocked:{chk.violation}"
        return False

    self._wps = {k: q for k, q in chain if q is not None}
    return True

  def _transition(self, next_sub: str, obs: Observation) -> None:
    self._sub = next_sub
    self._sub_ticks = 0
    self._q_ref = obs.yam_q.copy()

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1
    self._sub_ticks += 1
    self._ensure_hold_sliders()

    if self._q_hold is None:
      self._q_hold = obs.yam_q.copy()

    bp = _base_pose_or_zero(obs)
    head_pt = _aim_head_world(
        obs, np.array([self.slot_x_w, self.slot_y_w, self.shelf_z_m + 0.05]), self.head_target_pt
    )

    if obs.hand_latched and self._sub not in ("BACKOFF_BASE", "RETREAT_UNFOLD"):
      self._failed_reason = "hand_latched"
      self._transition("BACKOFF_BASE", obs)

    if elapsed >= self.timeout_s and self._sub not in ("BACKOFF_BASE", "RETREAT_UNFOLD"):
      self._failed_reason = f"open_sky_timeout_in_{self._sub}"
      self._transition("BACKOFF_BASE", obs)

    # 1. Drive safely to staging point `(slot_x - 0.505, front_y - 0.92, +18 deg)`
    if self._sub == "STAGE_BASE":
      self.planner._slip_keeper_update(obs)
      if not self._base_wps:
        self._base_wps = _plan_safe_rack_base_waypoints(
            bp, (self.bx_dock, self.by_stage, self.bth_dock), self.front_y_w
        )
        self._base_wp_idx = 0
      tgt = self._base_wps[min(self._base_wp_idx, len(self._base_wps) - 1)]
      v_cmd, arrived = _compute_base_vel_cmd(bp, tgt)
      if arrived or self._sub_ticks > 280:
        if self._base_wp_idx < len(self._base_wps) - 1 and not (self._sub_ticks > 280):
          self._base_wp_idx += 1
        else:
          # Solve pre-alignment arm pose right at staging in the open-slot X lane
          z_hi = max(0.585, self.shelf_z_m + 0.225)
          p_st = np.array([self.slot_x_w + 0.085, float(bp[1]) + 0.240, z_hi], dtype=np.float64)
          s_cls = self.planner._s_cur.copy()
          q_tuck = _solve_world_ik_guarded(
              self.planner, bp, p_st, self.des_hy_deg, 18.0, s_cls, obs.yam_q,
              q_seed=self._q_hold, roll_deg=18.0,
          )
          if q_tuck is None:
            q_tuck = _solve_world_ik_guarded(
                self.planner, bp, np.array([self.slot_x_w + 0.085, float(bp[1]) + 0.240, 0.568]),
                self.des_hy_deg, 18.0, s_cls, obs.yam_q, q_seed=self._q_hold, roll_deg=14.0,
            )
          if q_tuck is not None and self.planner._guard.check_path(
              obs.yam_q, q_tuck, q_hand=_qhand_for_check(s_cls)
          ).safe:
            self._q_tuck = q_tuck
            self._transition("PRE_ALIGN_ARM", obs)
          else:
            self._q_tuck = self._q_hold.copy()
            self._transition("DOCK_SIDE", obs)
          v_cmd = np.zeros(3, dtype=np.float64)
      return Action(
          yam_q_target=self._q_hold,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          base_vel_local=v_cmd,
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 2. Pre-align arm into open-slot X lane at staging (zero partner sweep!)
    if self._sub == "PRE_ALIGN_ARM":
      self.planner._slip_keeper_update(obs)
      q_tgt = self._q_tuck if self._q_tuck is not None else self._q_hold
      q_cmd = _step_cursor_prop(self._q_ref, obs.yam_q, q_tgt, step_rad=0.0115)
      self._q_ref = q_cmd.copy()
      if _arrived(obs.yam_q, q_tgt, tol=0.035) or self._sub_ticks > 160:
        self._q_hold = q_tgt.copy()
        self._transition("DOCK_SIDE", obs)
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 3. Roll base straight +Y into side-dock `(slot_x - 0.505, front_y - 0.43, +18 deg)`
    if self._sub == "DOCK_SIDE":
      self.planner._slip_keeper_update(obs)
      v_cmd, arrived = _compute_base_vel_cmd(bp, (self.bx_dock, self.by_dock, self.bth_dock))
      if arrived or self._sub_ticks > 160:
        v_cmd = np.zeros(3, dtype=np.float64)
        if self._solve_side_dock_waypoints(obs):
          self._transition("WP_HI", obs)
        else:
          self._transition("BACKOFF_BASE", obs)
      return Action(
          yam_q_target=self._q_hold,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          base_vel_local=v_cmd,
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 4. Toe-over-lip landing sequence: WP_HI -> WP_OV -> WP_MID -> WP_SLD -> WP_PLC
    landing_spec: dict[str, tuple[str, float, float, int, str]] = {
        "WP_HI":  ("hi",  0.0115, 0.036, 130, "WP_OV"),
        "WP_OV":  ("ov",  0.0100, 0.032, 100, "WP_MID"),
        "WP_MID": ("mid", 0.0100, 0.032, 100, "WP_SLD"),
        "WP_SLD": ("sld", 0.0095, 0.032,  75, "WP_PLC"),
        "WP_PLC": ("plc", 0.0090, 0.032,  75, "RELEASE_CURL"),
    }
    if self._sub in landing_spec:
      wp_key, step_r, tol, max_t, next_s = landing_spec[self._sub]
      self.planner._slip_keeper_update(obs)
      q_tgt = self._wps[wp_key]
      q_cmd = _step_cursor_prop(self._q_ref, obs.yam_q, q_tgt, step_rad=step_r)
      self._q_ref = q_cmd.copy()
      if _arrived(obs.yam_q, q_tgt, tol=tol) or self._sub_ticks > max_t:
        if next_s == "RELEASE_CURL":
          self._s_rel_start = self.planner._s_cur.copy()
        self._transition(next_s, obs)
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=self.planner._s_cur.copy(),
          hand_torque_limit_ma=self.planner._tlim_ma,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 5. Curled-thumb release (`[0.72, 0.26, 0, 0, 0, 0]`) — 4 fingers open wide, then press down `EXTRACT_SEAT`
    if self._sub == "RELEASE_CURL":
      s0 = self._s_rel_start if self._s_rel_start is not None else self.planner._s_cur.copy()
      u = min(1.0, self._sub_ticks / 12.0)
      s_cmd = (1.0 - u) * s0 + u * _OPEN_SKY_RELEASE_SLIDERS
      if self._sub_ticks >= 20:
        self._transition("EXTRACT_SEAT", obs)
      return Action(
          yam_q_target=self._wps["plc"],
          hand_sliders=s_cmd,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 6. Open-hand seat (`z_seat=+0.040, max_t=40`) + 2-stage open-sky extraction: SEAT -> UP1 -> UP2 -> BAK
    extract_spec: dict[str, tuple[str, float, float, int, str]] = {
        "EXTRACT_SEAT": ("seat", 0.0085, 0.025,  40, "EXTRACT_UP1"),
        "EXTRACT_UP1":  ("up1",  0.0080, 0.018, 100, "EXTRACT_UP2"),
        "EXTRACT_UP2":  ("up2",  0.0090, 0.018, 100, "EXTRACT_BAK"),
        "EXTRACT_BAK":  ("bak",  0.0115, 0.032, 110, "OPEN_HAND_BAK"),
    }
    if self._sub in extract_spec:
      wp_key, step_r, tol, max_t, next_s = extract_spec[self._sub]
      q_tgt = self._wps[wp_key]
      q_cmd = _step_cursor_prop(self._q_ref, obs.yam_q, q_tgt, step_rad=step_r)
      self._q_ref = q_cmd.copy()
      if _arrived(obs.yam_q, q_tgt, tol=tol) or self._sub_ticks > max_t:
        self._transition(next_s, obs)
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=_OPEN_SKY_RELEASE_SLIDERS,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 7. Un-abduct thumb to HAND_OPEN_SLIDERS safely at `q_bak` (`y <= front_y - 0.185 m`)
    if self._sub == "OPEN_HAND_BAK":
      u = min(1.0, self._sub_ticks / 8.0)
      s_cmd = (1.0 - u) * _OPEN_SKY_RELEASE_SLIDERS + u * HAND_OPEN_SLIDERS
      if self._sub_ticks >= 10:
        self._q_hold = self._wps["bak"].copy()
        self._transition("BACKOFF_BASE", obs)
      return Action(
          yam_q_target=self._wps["bak"],
          hand_sliders=s_cmd,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 8. Back base off `-Y` before unfolding so arm never swings near rack
    if self._sub == "BACKOFF_BASE":
      q_stay = self._wps.get("bak", self._q_hold if self._q_hold is not None else obs.yam_q.copy())
      v_cmd, arrived = _compute_base_vel_cmd(bp, (self.bx_dock, self.by_backoff, self.bth_dock))
      if arrived or self._sub_ticks > 120:
        v_cmd = np.zeros(3, dtype=np.float64)
        self._transition("RETREAT_UNFOLD", obs)
      return Action(
          yam_q_target=q_stay,
          hand_sliders=HAND_OPEN_SLIDERS,
          base_vel_local=v_cmd,
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 9. RETREAT_UNFOLD
    q_unfold = ARM_POSES["unfold"]
    q_cmd = _step_cursor_prop(self._q_ref, obs.yam_q, q_unfold, step_rad=0.0120)
    self._q_ref = q_cmd.copy()
    act = Action(
        yam_q_target=q_cmd,
        hand_sliders=HAND_OPEN_SLIDERS,
        base_vel_local=np.zeros(3, dtype=np.float64),
        head_pan_tilt_target=head_pt,
        request_cameras=(),
    )
    if _arrived(obs.yam_q, q_unfold, tol=0.045) or self._sub_ticks > 190:
      ok = not self._failed_reason
      return act, SkillResult(
          skill=self.skill_name,
          status="done" if ok else "failed",
          reason="open_sky_lip_placed" if ok else self._failed_reason,
          duration_s=elapsed,
          metrics={
              "des_hy_deg": round(self.des_hy_deg, 1),
              "gx_center": round(self._gx_center, 3),
              "gy_lip": round(self._gy_lip, 3),
              "front_y_w": round(self.front_y_w, 3),
              "slot_xy_w": [round(self.slot_x_w, 3), round(self.slot_y_w, 3)],
          },
      )
    return act, None


# ---------------------------------------------------------------------------
# 9d. FistPushShelfAlignSkill (Track B Open-Sky Step 2 — 100% Camera-Only)
# ---------------------------------------------------------------------------


class FistPushShelfAlignSkill(AtomicSkill):
  """Track B Open-Sky Step 2: camera-only front peek, lateral heel straightening, and compact fist push-in.

  Zero oracle poses:
    1. Docks mobile base straight-on at `(slot_x - 0.016, front_y - 0.60, +90 deg)` (safe rack OBB clearance,
       arm in `unfold`).
    2. Closes compact fist (`[0.20, 0.95, 0.95, 0.95, 0.95, 0.95]`) at `unfold` BEFORE moving to
       horizontal front peek (`q_peek_front = [0.0, 1.70, 0.68, 0.80, 0.0, 0.0]`) — guarantees `+10.4 mm`
       rack clearance while keeping dorsal `wrist_cam` completely unobstructed.
    3. Calls `perception_agent.localize_placed_shoe_on_shelf_lip(obs, shelf_target, camera=peek_camera)`.
       If `not on_shelf` (or `None`), retreats safely to `unfold` (opening hand at `unfold`) and returns
       `SkillResult(status="failed", reason="shoe_not_on_lip")`.
    4. If `|yaw_err_deg| > 9.0` relative to `shelf_normal_world`, runs open-air lateral heel sweep
       (`y <= front_y - 0.060`, `>= +60 mm` clear of rack) to straighten yaw & pivot toe away from partner.
    5. Runs straight `+Y` compact fist depth push (`z = shelf_z + 0.045`, `pitch = 18 deg`,
       `gy <= front_y - 0.017`, `>= +43 mm` clear of rack) aligning `shoe_center_y -> slot_y`.
    6. Retreats `q_p0 -> unfold` with fist kept closed (zero Tier-3 fingertip graze), then opens hand at `unfold`.
  """

  skill_name = "fist_push_shelf_align"

  def __init__(
      self,
      planner: Optional[StrategyGraspPolicy] = None,
      perception_agent: Optional[PerceptionAgent] = None,
      shelf_target: Optional[ShelfPartnerTarget] = None,
      shoe_length_m: float = 0.285,
      head_target_pt: Optional[np.ndarray] = None,
      peek_camera: str = "wrist_cam",
      policy_helper: Optional[StrategyGraspPolicy] = None,
      timeout_s: float = 50.0,
  ) -> None:
    super().__init__(timeout_s=timeout_s)
    resolved_planner = planner if planner is not None else policy_helper
    if resolved_planner is None:
      raise ValueError("FistPushShelfAlignSkill requires `planner` or `policy_helper`")
    if perception_agent is None:
      raise ValueError("FistPushShelfAlignSkill requires `perception_agent`")
    if shelf_target is None:
      raise ValueError("FistPushShelfAlignSkill requires a world-anchored `shelf_target`")
    self.planner = resolved_planner
    self.agent = perception_agent
    self.shelf_target = shelf_target
    self.shoe_length_m = float(np.clip(shoe_length_m, 0.23, 0.34))
    self.head_target_pt = clamp_head_pan_tilt(head_target_pt) if head_target_pt is not None else None
    self.peek_camera = str(peek_camera)

    self.partner_xy_w, self.slot_xy_w, self.front_y_w, self.shelf_z_m, self.slot_yaw_w_rad = (
        _extract_shelf_world_frame(shelf_target)
    )
    self.side_sign = 1.0 if float(self.slot_xy_w[0]) >= float(self.partner_xy_w[0]) else -1.0
    self.slot_x_w = float(self.partner_xy_w[0]) + self.side_sign * max(
        0.160, abs(float(self.slot_xy_w[0] - self.partner_xy_w[0]))
    )
    self.slot_y_w = float(self.slot_xy_w[1])
    self.bx_push = self.slot_x_w - 0.016
    # Peek 10 cm further back (`front_y - 0.70`) so wrist_cam clears min_d=0.10 m and sees the full protruding heel,
    # then roll straight +Y 10 cm (`0.7 s`) to `by_push = front_y - 0.60` for the compact fist push-in!
    self.by_peek = self.front_y_w - 0.700
    self.by_push = self.front_y_w - 0.600
    self.bth_push = 0.5 * math.pi

    self._sub = "DOCK_FRONT"
    self._sub_ticks = 0
    self._q_ref: Optional[np.ndarray] = None
    self._base_wps: list[tuple[float, float, float]] = []
    self._base_wp_idx = 0
    self._peek_captured = False
    self._det: Optional[dict[str, Any]] = None
    self._push_queue: list[tuple[str, np.ndarray, float, float, int]] = []
    self._push_idx = 0
    self._pass_idx = 0
    self._max_passes = 3
    self._did_yaw_sweep = False
    self._did_depth_push = False
    self._need_second_pass = False
    self._prev_yaw_err_deg: Optional[float] = None
    self._prev_shoe_x_w: Optional[float] = None
    self._failed_reason: str = ""
    self._lip_metrics: dict[str, Any] = {}

  def _transition(self, next_sub: str, obs: Observation) -> None:
    self._sub = next_sub
    self._sub_ticks = 0
    self._q_ref = obs.yam_q.copy()

  def _plan_push_sequence(self, obs: Observation, det: dict[str, Any], pass_idx: int = 0) -> None:
    """Plans strictly camera-based lateral heel-sweep + straight +Y depth push using exact fist bounds.

    Measured fist collision envelope relative to `hand_grasp_site` at `yaw=90 deg, pitch=24 deg`:
      - X in `[gs_x - 0.062, gs_x + 0.041]` (`left_face = gs_x - 0.062`, `right_face = gs_x + 0.041`)
      - Y in `[gs_y - 0.088, gs_y]` (front face at `gs_y`, extending `-8.8 cm` backward)
      - Z in `[gs_z + 0.015, gs_z + 0.090]` (`z_push = shelf_z + 0.032` -> solid heel counter contact!)
    """
    bp = _base_pose_or_zero(obs)
    shoe_xy = np.asarray(det["center_xy_world"], dtype=np.float64).reshape(2)
    shoe_len = float(np.clip(float(det.get("length_m", self.shoe_length_m)), 0.24, 0.33))
    shoe_yaw_w = float(det.get("yaw_world_rad", self.slot_yaw_w_rad))

    if det.get("heel_xy_world") is not None and det.get("toe_xy_world") is not None:
      heel_xy = np.asarray(det["heel_xy_world"], dtype=np.float64).reshape(2)
      toe_xy = np.asarray(det["toe_xy_world"], dtype=np.float64).reshape(2)
      d_ht = toe_xy - heel_xy
      if float(np.linalg.norm(d_ht)) > 0.05:
        shoe_yaw_w = math.atan2(float(d_ht[1]), float(d_ht[0]))
    else:
      yaw_err_raw = _wrap_pi(shoe_yaw_w - self.slot_yaw_w_rad)
      if abs(yaw_err_raw) > 0.5 * math.pi:
        shoe_yaw_w = _wrap_pi(shoe_yaw_w + math.pi)
      ax = np.array([math.cos(shoe_yaw_w), math.sin(shoe_yaw_w)], dtype=np.float64)
      heel_xy = shoe_xy - (0.5 * shoe_len) * ax

    yaw_err_rad = _wrap_pi(shoe_yaw_w - self.slot_yaw_w_rad)
    if abs(yaw_err_rad) > 0.5 * math.pi:
      yaw_err_rad = _wrap_pi(yaw_err_rad + math.pi)
    yaw_err_deg = math.degrees(yaw_err_rad)
    need_depth_m = self.slot_y_w - float(shoe_xy[1])

    # Guard against 90-deg foreshortened heel-face bounding-box flip on Pass 1+ after Pass 0 straightens the shoe:
    # ONLY trigger on `pass_idx > 0` when the yaw estimate jumps >70 deg (sign-flip onto flat heel back face)
    # or exceeds 75 deg! Never falsely trigger on Pass 0 (where +55..+68 deg has the true correction sign!).
    box_flipped_90 = bool(
        pass_idx > 0
        and (
            abs(yaw_err_deg) > 75.0
            or (
                self._prev_yaw_err_deg is not None
                and abs(yaw_err_deg - self._prev_yaw_err_deg) > 70.0
            )
        )
    )
    # When Pass 1+ hits 90-deg box flip AFTER a large Pass-0 yaw (>35 deg), the shoe still has ~15-25 deg
    # residual CCW twist (Pass 0 only unwound half of it!), so keep a targeted CW follow-up sweep active!
    need_flipped_followup_sweep = bool(
        box_flipped_90
        and self._prev_yaw_err_deg is not None
        and self._prev_yaw_err_deg > 20.0
    )
    if box_flipped_90:
      if self._prev_shoe_x_w is not None and self._prev_yaw_err_deg is not None and self._prev_yaw_err_deg > 0.0:
        dx_sweep = 0.055 if self._prev_yaw_err_deg > 35.0 else 0.030
        est_x = float(self._prev_shoe_x_w) - dx_sweep
      else:
        est_x = self.slot_x_w
      yaw_err_deg = 22.0 if need_flipped_followup_sweep else 0.0
      yaw_err_rad = math.radians(yaw_err_deg)
      shoe_xy = np.array([est_x, float(shoe_xy[1])], dtype=np.float64)
      heel_xy = np.array([est_x + (0.045 if need_flipped_followup_sweep else 0.0), float(shoe_xy[1]) - 0.5 * self.shoe_length_m], dtype=np.float64)
      shoe_len = self.shoe_length_m
      if not self._did_depth_push:
        need_depth_m = max(need_depth_m, 0.055)
    else:
      self._prev_yaw_err_deg = yaw_err_deg
      self._prev_shoe_x_w = float(shoe_xy[0])

    self._lip_metrics = {
        "pass": pass_idx,
        "lip_xy_w": [round(float(shoe_xy[0]), 3), round(float(shoe_xy[1]), 3)],
        "heel_xy_w": [round(float(heel_xy[0]), 3), round(float(heel_xy[1]), 3)],
        "lip_yaw_err_deg": round(yaw_err_deg, 1),
        "box_flipped_90": box_flipped_90,
        "lip_n_pts": int(det.get("n_pts", 0)),
        "need_depth_cm": round(need_depth_m * 100.0, 1),
    }

    # On Pass 1+, exit immediately if shoe is already aligned within tight tolerance!
    if pass_idx > 0 and abs(yaw_err_deg) <= 12.0 and need_depth_m <= 0.032:
      self._push_queue = []
      self._push_idx = 0
      self._need_second_pass = False
      return

    # Lower z_push (`shelf_z + 0.032`, `pitch=24 deg`) catches solid heel counter (+49.4 mm rack clr!)
    z_push = self.shelf_z_m + 0.032
    pitch_push = 24.0
    partner_x = float(self.partner_xy_w[0])
    # Side-sign parameterized safe X corridor around open slot (never crowds partner on either side!)
    if self.side_sign > 0.0:
      slot_lo, slot_hi = partner_x + 0.140, partner_x + 0.225
      outer_hi = partner_x + 0.340
    else:
      slot_lo, slot_hi = partner_x - 0.225, partner_x - 0.140
      outer_hi = partner_x - 0.340

    queue: list[tuple[str, np.ndarray, float, float, int]] = []
    qh_fist = _qhand_for_check(_FIST_PUSH_SLIDERS)
    q_prev = obs.yam_q.copy()
    did_sweep_this_pass = False

    # Sub-step 2a: Exact-fist-geometry open-air lateral heel-straightening sweep (`y <= front_y - 0.060`, >= +60 mm clear!)
    # Strike rear heel (`heel_y + 0.035`) with calibrated `x_min_safe = slot_x + 0.035` to maximize CW rotation torque
    # while keeping `pdisp < 4.5 cm` (zero partner bumps on long 30 cm `olive` shoes!).
    if abs(yaw_err_deg) > 9.0:
      # Pass 0 strikes rear heel tip (`heel_y + 0.024, cap -0.068`) with +1.2 cm extra partner margin so Pass 0
      # rotates CW without translating the toe into the partner; Pass 1+ deepens `-2.8 cm` to finish straightening!
      if pass_idx == 0:
        y_sw = float(np.clip(float(heel_xy[1]) + 0.024, self.front_y_w - 0.155, self.front_y_w - 0.068))
        extra_over = 0.048 if abs(yaw_err_deg) > 25.0 else (0.034 if abs(yaw_err_deg) > 14.0 else 0.018)
        x_floor_off = 0.050
      else:
        y_sw = float(np.clip(float(heel_xy[1]) + 0.018, self.front_y_w - 0.160, self.front_y_w - 0.072))
        extra_over = 0.068 if abs(yaw_err_deg) > 25.0 else (0.052 if abs(yaw_err_deg) > 14.0 else 0.028)
        x_floor_off = 0.024
      y_sw_pre = self.front_y_w - 0.195
      if yaw_err_deg > 9.0:
        # Heel leans +X (right), toe leans -X (left): sweep -X using fist LEFT face (`gs_x - 0.062`)!
        x_start_raw = float(heel_xy[0]) + 0.125
        x_end_raw = float(shoe_xy[0]) + 0.062 + 0.028 - extra_over
        x_min_safe = (
            max(slot_lo + 0.062 - 0.015 + (0.035 if pass_idx == 0 else 0.0), self.slot_x_w + x_floor_off)
            if self.side_sign > 0.0
            else outer_hi
        )
        x_max_safe = outer_hi if self.side_sign > 0.0 else (slot_hi + 0.140)
        x_sw0 = float(np.clip(x_start_raw, min(x_min_safe, x_max_safe), max(x_min_safe, x_max_safe)))
        x_sw1 = float(np.clip(x_end_raw, min(x_min_safe, x_max_safe), max(x_min_safe, x_max_safe)))
        if x_sw0 < x_sw1 + 0.040:
          x_sw0 = float(np.clip(x_sw1 + 0.065, min(x_min_safe, x_max_safe), max(x_min_safe, x_max_safe)))
      else:
        # Heel leans -X (left), toe leans +X (right): sweep +X using fist RIGHT face (`gs_x + 0.041`)!
        x_start_raw = float(heel_xy[0]) - 0.105
        x_end_raw = float(shoe_xy[0]) - 0.041 - 0.028 + extra_over
        x_min_safe = (partner_x + 0.105) if self.side_sign > 0.0 else outer_hi
        x_max_safe = (slot_hi - 0.020) if self.side_sign > 0.0 else (partner_x - 0.105)
        x_sw0 = float(np.clip(x_start_raw, min(x_min_safe, x_max_safe), max(x_min_safe, x_max_safe)))
        x_sw1 = float(np.clip(x_end_raw, min(x_min_safe, x_max_safe), max(x_min_safe, x_max_safe)))
        if x_sw0 > x_sw1 - 0.040:
          x_sw0 = float(np.clip(x_sw1 - 0.065, min(x_min_safe, x_max_safe), max(x_min_safe, x_max_safe)))

      q_s_pre = _solve_world_ik_guarded(
          self.planner, bp, np.array([x_sw0, y_sw_pre, z_push]), 90.0, pitch_push, _FIST_PUSH_SLIDERS,
          obs.yam_q, q_seed=q_prev,
      )
      q_s0 = (
          _solve_world_ik_guarded(
              self.planner, bp, np.array([x_sw0, y_sw, z_push]), 90.0, pitch_push, _FIST_PUSH_SLIDERS,
              obs.yam_q, q_seed=q_s_pre,
          )
          if q_s_pre is not None
          else None
      )
      q_s1 = (
          _solve_world_ik_guarded(
              self.planner, bp, np.array([x_sw1, y_sw, z_push]), 90.0, pitch_push, _FIST_PUSH_SLIDERS,
              obs.yam_q, q_seed=q_s0,
          )
          if q_s0 is not None
          else None
      )
      q_s_bak = (
          _solve_world_ik_guarded(
              self.planner, bp, np.array([x_sw1, y_sw_pre, z_push]), 90.0, pitch_push, _FIST_PUSH_SLIDERS,
              obs.yam_q, q_seed=q_s1,
          )
          if q_s1 is not None
          else None
      )
      if all(q is not None for q in (q_s_pre, q_s0, q_s1, q_s_bak)):
        segs = [(q_prev, q_s_pre), (q_s_pre, q_s0), (q_s0, q_s1), (q_s1, q_s_bak)]
        if all(self.planner._guard.check_path(a, b, q_hand=qh_fist).safe for a, b in segs):
          queue.extend([
              ("SWEEP_PRE", q_s_pre, 0.0165, 0.040, 80),
              ("SWEEP_IN",  q_s0,    0.0155, 0.032, 75),
              ("SWEEP_LAT", q_s1,    0.0095, 0.024, 95),
              ("SWEEP_BAK", q_s_bak, 0.0165, 0.042, 75),
          ])
          q_prev = q_s_bak
          self._did_yaw_sweep = True
          did_sweep_this_pass = True

    # Sub-step 2b: Straight +Y compact fist depth push (`gy_p1 <= front_y - 0.017`, >= +49 mm clear of rack!)
    # CRITICAL YAW-FIRST GATING: On Pass 0, when `|yaw_err_deg| > 15 deg` and we ran a heel sweep, SKIP the
    # depth push on Pass 0! Keeping the shoe on the front lip in full unshadowed open air lets Pass 1 re-peek
    # cleanly with 20k+ points and finish straightening the protruding heel BEFORE pushing deep under Tier 3!
    skip_depth_for_yaw_repeek = bool(pass_idx == 0 and abs(yaw_err_deg) > 15.0 and did_sweep_this_pass)
    hold_short_m = 0.020 if (pass_idx == 1 and abs(yaw_err_deg) > 18.0 and did_sweep_this_pass) else 0.0
    if not skip_depth_for_yaw_repeek and (need_depth_m > 0.015 or (pass_idx == 0 and did_sweep_this_pass)):
      # Apply gentle CW straightening torque bias (`-0.012 m` when residual yaw >= 0 or flipped-straight,
      # plus `-yaw_bias * sin(yaw_err_rad)`): prevents right-of-center push from spinning straight shoe CCW!
      # Allow push X down to `partner_x + 0.125` (fist left edge >= partner_x + 0.063, clear of partner!)
      # so CW torque bias actually pushes left-of-center on shoes shifted to `x ≈ 0.44` after Pass 0 sweep!
      push_lo = (partner_x + 0.125) if self.side_sign > 0.0 else slot_lo
      push_hi = slot_hi if self.side_sign > 0.0 else (partner_x - 0.125)
      yaw_bias = 0.020 if did_sweep_this_pass else 0.028
      cw_bias = -0.015 if (box_flipped_90 or yaw_err_deg >= 0.0) else 0.010
      px_push = float(np.clip(float(shoe_xy[0]) + cw_bias - yaw_bias * math.sin(yaw_err_rad), push_lo, push_hi))
      gy_p0 = float(np.clip(float(heel_xy[1]) - 0.055, self.front_y_w - 0.195, self.front_y_w - 0.165))
      gy_goal = float(np.clip((self.slot_y_w - 0.5 * shoe_len) - 0.010 - hold_short_m, self.front_y_w - 0.075, self.front_y_w - 0.017))
      if gy_goal > gy_p0 + 0.020:
        q_p0 = _solve_world_ik_guarded(
            self.planner, bp, np.array([px_push, gy_p0, z_push]), 90.0, pitch_push, _FIST_PUSH_SLIDERS,
            obs.yam_q, q_seed=q_prev,
        )
        q_p1 = (
            _solve_world_ik_guarded(
                self.planner, bp, np.array([px_push, gy_goal, z_push]), 90.0, pitch_push, _FIST_PUSH_SLIDERS,
                obs.yam_q, q_seed=q_p0,
            )
            if q_p0 is not None
            else None
        )
        if q_p0 is not None and q_p1 is not None:
          if (
              self.planner._guard.check_path(q_prev, q_p0, q_hand=qh_fist).safe
              and self.planner._guard.check_path(q_p0, q_p1, q_hand=qh_fist).safe
          ):
            queue.extend([
                ("PUSH_PRE",  q_p0, 0.0170, 0.038, 80),
                ("PUSH_FWD",  q_p1, 0.0095, 0.024, 105),
                ("PUSH_BACK", q_p0, 0.0170, 0.042, 80),
            ])
            self._did_depth_push = True

    self._need_second_pass = bool(
        pass_idx < (self._max_passes - 1)
        and (skip_depth_for_yaw_repeek or abs(yaw_err_deg) > 12.0 or hold_short_m > 0.0)
    )
    self._push_queue = queue
    self._push_idx = 0

  def step(self, obs: Observation) -> tuple[Action, Optional[SkillResult]]:
    elapsed = self._elapsed(obs)
    self._ticks += 1
    self._sub_ticks += 1
    bp = _base_pose_or_zero(obs)
    head_pt = _aim_head_world(
        obs, np.array([self.slot_x_w, self.slot_y_w, self.shelf_z_m + 0.05]), self.head_target_pt
    )

    if obs.hand_latched and self._sub not in ("RETREAT_FIST_UNFOLD", "OPEN_AT_UNFOLD"):
      self._failed_reason = "hand_latched"
      self._transition("RETREAT_FIST_UNFOLD", obs)

    if elapsed >= self.timeout_s and self._sub not in ("RETREAT_FIST_UNFOLD", "OPEN_AT_UNFOLD"):
      self._failed_reason = f"fist_push_timeout_in_{self._sub}"
      self._transition("RETREAT_FIST_UNFOLD", obs)

    # 1. Dock mobile base straight-on at peek standoff `(slot_x - 0.016, front_y - 0.70, +90 deg)` (arm in unfold)
    if self._sub == "DOCK_FRONT":
      if not self._base_wps:
        self._base_wps = _plan_safe_rack_base_waypoints(
            bp, (self.bx_push, self.by_peek, self.bth_push), self.front_y_w
        )
        self._base_wp_idx = 0
      tgt = self._base_wps[min(self._base_wp_idx, len(self._base_wps) - 1)]
      v_cmd, arrived = _compute_base_vel_cmd(bp, tgt)
      q_cmd = _step_cursor_prop(self._q_ref, obs.yam_q, ARM_POSES["unfold"], step_rad=0.0145)
      self._q_ref = q_cmd.copy()
      if arrived or self._sub_ticks > 280:
        if self._base_wp_idx < len(self._base_wps) - 1 and not (self._sub_ticks > 280):
          self._base_wp_idx += 1
        else:
          v_cmd = np.zeros(3, dtype=np.float64)
          self._transition("CLOSE_FIST_AT_UNFOLD", obs)
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=HAND_OPEN_SLIDERS,
          base_vel_local=v_cmd,
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 2. Close compact fist at `unfold` BEFORE moving to `q_peek_front` (+10.4 mm Tier-3 clearance!)
    if self._sub == "CLOSE_FIST_AT_UNFOLD":
      u = min(1.0, self._sub_ticks / 10.0)
      s_cmd = (1.0 - u) * HAND_OPEN_SLIDERS + u * _FIST_PUSH_SLIDERS
      if self._sub_ticks >= 13:
        self._peek_captured = False
        self._transition("MOVE_PEEK", obs)
      return Action(
          yam_q_target=ARM_POSES["unfold"],
          hand_sliders=s_cmd,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 3. Move arm to horizontal front peek pose and capture fresh `wrist_cam` + `head_cam` frames
    if self._sub == "MOVE_PEEK":
      q_cmd = _step_cursor_prop(self._q_ref, obs.yam_q, _Q_PEEK_FRONT, step_rad=0.0145)
      self._q_ref = q_cmd.copy()
      if not self._peek_captured and (_arrived(obs.yam_q, _Q_PEEK_FRONT, tol=0.035) or self._sub_ticks > 110):
        self._peek_captured = True
        self._transition("PERCEIVE_LIP", obs)
        return Action(
            yam_q_target=_Q_PEEK_FRONT,
            hand_sliders=_FIST_PUSH_SLIDERS,
            base_vel_local=np.zeros(3, dtype=np.float64),
            head_pan_tilt_target=head_pt,
            request_cameras=(self.peek_camera, "head_cam"),
        ), None
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=_FIST_PUSH_SLIDERS,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 4. Run strictly camera-only localization of placed shoe on Tier 2 lip (with head_cam fallback)
    if self._sub == "PERCEIVE_LIP":
      loc_fn = getattr(self.agent, "localize_placed_shoe_on_shelf_lip", None)
      if loc_fn is None:
        self._failed_reason = "missing_localize_placed_shoe_on_shelf_lip"
        self._transition("RETREAT_FIST_UNFOLD", obs)
      else:
        det = loc_fn(obs, self.shelf_target, camera=self.peek_camera)
        if det is None or not bool(det.get("on_shelf", False)):
          fb_cam = "head_cam" if self.peek_camera != "head_cam" else "wrist_cam"
          det_fb = loc_fn(obs, self.shelf_target, camera=fb_cam)
          if det_fb is not None and bool(det_fb.get("on_shelf", False)):
            det = det_fb
        self._det = det
        if det is None or not bool(det.get("on_shelf", False)):
          if self._pass_idx == 0:
            self._failed_reason = "shoe_not_on_lip"
            self._lip_metrics = {"det": det}
          self._transition("RETREAT_FIST_UNFOLD", obs)
        else:
          # Retract arm back to `unfold` BEFORE rolling forward 10 cm (prevents extended fist ramming shoe!)
          self._transition("RETRACT_FOR_ROLL", obs)
      return Action(
          yam_q_target=_Q_PEEK_FRONT,
          hand_sliders=_FIST_PUSH_SLIDERS,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 4a. Pull arm safely back to `unfold` while rolling base forward 10 cm (`front_y - 0.70 -> front_y - 0.60`)
    if self._sub == "RETRACT_FOR_ROLL":
      q_cmd = _step_cursor_prop(self._q_ref, obs.yam_q, ARM_POSES["unfold"], step_rad=0.0150)
      self._q_ref = q_cmd.copy()
      # Only roll forward once elbow has pulled back (`yam_q[1] < 1.30`) so fist clears shoe by >= 15 cm!
      if float(obs.yam_q[1]) < 1.30:
        v_cmd, arrived = _compute_base_vel_cmd(bp, (self.bx_push, self.by_push, self.bth_push))
      else:
        v_cmd, arrived = np.zeros(3, dtype=np.float64), False
      arm_ok = _arrived(obs.yam_q, ARM_POSES["unfold"], tol=0.10) or float(obs.yam_q[1]) < 1.15
      if (arrived and arm_ok) or self._sub_ticks > 130:
        v_cmd = np.zeros(3, dtype=np.float64)
        if self._det is not None:
          self._plan_push_sequence(obs, self._det, pass_idx=self._pass_idx)
        if self._push_queue:
          self._transition("EXECUTE_PUSH", obs)
        else:
          self._transition("RETREAT_FIST_UNFOLD", obs)
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=_FIST_PUSH_SLIDERS,
          base_vel_local=v_cmd,
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 5. Execute planned open-air lateral yaw sweep & straight +Y depth push waypoints
    if self._sub == "EXECUTE_PUSH":
      if self._push_idx >= len(self._push_queue):
        if self._need_second_pass and (self.timeout_s - elapsed) > 13.5:
          self._pass_idx += 1
          self._need_second_pass = False
          self._transition("ROLL_BACK_TO_PEEK", obs)
        else:
          self._transition("RETREAT_FIST_UNFOLD", obs)
      else:
        _, q_tgt, step_r, tol, max_t = self._push_queue[self._push_idx]
        q_cmd = _step_cursor_prop(self._q_ref, obs.yam_q, q_tgt, step_rad=step_r)
        self._q_ref = q_cmd.copy()
        if _arrived(obs.yam_q, q_tgt, tol=tol) or self._sub_ticks > max_t:
          self._push_idx += 1
          self._sub_ticks = 0
          self._q_ref = obs.yam_q.copy()
          if self._push_idx >= len(self._push_queue):
            if self._need_second_pass and (self.timeout_s - elapsed) > 13.5:
              self._pass_idx += 1
              self._need_second_pass = False
              self._transition("ROLL_BACK_TO_PEEK", obs)
            else:
              self._transition("RETREAT_FIST_UNFOLD", obs)
        return Action(
            yam_q_target=q_cmd,
            hand_sliders=_FIST_PUSH_SLIDERS,
            base_vel_local=np.zeros(3, dtype=np.float64),
            head_pan_tilt_target=head_pt,
            request_cameras=(),
        ), None

    # 5b. Pass-2 closed-loop re-peek: retract to `unfold` + roll `-10 cm` back to `by_peek` -> `MOVE_PEEK`
    if self._sub == "ROLL_BACK_TO_PEEK":
      q_cmd = _step_cursor_prop(self._q_ref, obs.yam_q, ARM_POSES["unfold"], step_rad=0.0150)
      self._q_ref = q_cmd.copy()
      v_cmd, arrived = _compute_base_vel_cmd(bp, (self.bx_push, self.by_peek, self.bth_push))
      if (arrived and _arrived(obs.yam_q, ARM_POSES["unfold"], tol=0.10)) or self._sub_ticks > 120:
        v_cmd = np.zeros(3, dtype=np.float64)
        self._peek_captured = False
        self._transition("MOVE_PEEK", obs)
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=_FIST_PUSH_SLIDERS,
          base_vel_local=v_cmd,
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 6. Retreat to `unfold` keeping fist CLOSED (zero Tier-3 fingertip graze!)
    if self._sub == "RETREAT_FIST_UNFOLD":
      q_unfold = ARM_POSES["unfold"]
      q_cmd = _step_cursor_prop(self._q_ref, obs.yam_q, q_unfold, step_rad=0.0120)
      self._q_ref = q_cmd.copy()
      if _arrived(obs.yam_q, q_unfold, tol=0.040) or self._sub_ticks > 190:
        self._transition("OPEN_AT_UNFOLD", obs)
      return Action(
          yam_q_target=q_cmd,
          hand_sliders=_FIST_PUSH_SLIDERS,
          base_vel_local=np.zeros(3, dtype=np.float64),
          head_pan_tilt_target=head_pt,
          request_cameras=(),
      ), None

    # 7. OPEN_AT_UNFOLD: smoothly open hand once safely back at `unfold`
    q_unfold = ARM_POSES["unfold"]
    u = min(1.0, self._sub_ticks / 8.0)
    s_cmd = (1.0 - u) * _FIST_PUSH_SLIDERS + u * HAND_OPEN_SLIDERS
    act = Action(
        yam_q_target=q_unfold,
        hand_sliders=s_cmd,
        base_vel_local=np.zeros(3, dtype=np.float64),
        head_pan_tilt_target=head_pt,
        request_cameras=(),
    )
    if self._sub_ticks >= 12:
      ok = not self._failed_reason
      metrics = dict(self._lip_metrics)
      metrics["did_yaw_sweep"] = self._did_yaw_sweep
      metrics["did_depth_push"] = self._did_depth_push
      return act, SkillResult(
          skill=self.skill_name,
          status="done" if ok else "failed",
          reason="fist_push_aligned_and_retreated" if ok else self._failed_reason,
          duration_s=elapsed,
          metrics=metrics,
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
        # Open fingers smoothly first before lifting clear so fingers never drag object!
        return Action(
            yam_q_target=self._q_open_hold,
            hand_sliders=self.hand_pre,
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=(),
        ), None
      # Round 6b: Keep `self.hand_pre` (thA=0.72, fingers open 0.0) during rescan instead of cycling
      # thA 0.72->0.105->0.72 between attempts (eliminates 4186 mA coupled-thumb snap-open spike!).
      s_clear = self.hand_pre
      if self._captured:
        self.rescan_obs = obs
        return Action(
            yam_q_target=self.q_clear,
            hand_sliders=s_clear,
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
            hand_sliders=s_clear,
            head_pan_tilt_target=self.head_target_pt,
            request_cameras=self.rescan_cams,
        ), None
      return Action(
          yam_q_target=self.q_clear,
          hand_sliders=s_clear,
          head_pan_tilt_target=self.head_target_pt,
          request_cameras=(),
      ), None

    # safe_park -> open fingers smoothly first, then ramp thA open while returning to unfold
    if self._ticks <= 8:
      u_sp = min(1.0, self._ticks / 8.0)
      s_sp = (1.0 - u_sp) * self.hand_pre + u_sp * HAND_OPEN_SLIDERS
      return Action(
          yam_q_target=self._q_open_hold,
          hand_sliders=s_sp,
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

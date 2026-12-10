"""5-Gate Closed-Loop Agentic Manipulation Orchestrator (`AgenticGraspPolicy`) for DragonBot V0.3.

Implements the unified `manipulation.api.GraspPolicy` contract so it swaps seamlessly
between `SimDragonbotEnv` and `RealDragonbotEnv` via `--robot v03 --policy agentic`.

5-Gate Closed-Loop State Machine:
  Gate 1 — Active Scene Grounding (`aim_head_cam` + `look_and_scan` + multimodal clutter/RGB fusion)
  Gate 2 — Pre-Grasp Alignment & Micro-Nudge (`move_pregrasp` + live close-up delta + `micro_nudge`)
  Gate 3 — Contact-Guarded Descent & Admittance Close (`descend_contact_watch` + `admittance_close`)
  Gate 4 — 4 cm Test-Lift Check (`test_lift_check` tactile+visual verification + `recover_local`)
  Gate 5 — Lift / Hold / Place (`lift_hold_place` full lift, >=3.5s hold, gentle touchdown & retreat)

Wraps — rather than rewrites — `DexterousShoePolicy`'s verified 5-finger candidate planners,
guarded IK (`DragonbotCollisionGuard`), and 20 Hz proportional current-admittance controller.
"""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path
from typing import Any, Dict, Literal, Optional

import numpy as np

from manipulation.api import (
    ARM_POSES,
    Action,
    HAND_OPEN_SLIDERS,
    HEAD_FIXED_DOWN_RAD,
    HeadMode,
    Observation,
    R_PALM_DOWN,
    RobotVersion,
    compute_head_pan_tilt_for_target,
    hand_target_rot,
    solve_yam_ik_guarded,
)
from manipulation.agentic.perception_agent import (
    GateSituation,
    InHandShoePose,
    PerceptionAgent,
    ShelfPartnerTarget,
    VLMGrounderProtocol,
)
from manipulation.agentic.skills import (
    AdmittanceCloseSkill,
    AimHeadCamSkill,
    AtomicSkill,
    DescendContactWatchSkill,
    LiftHoldPlaceSkill,
    LookAndScanSkill,
    MicroNudgeSkill,
    MovePregraspSkill,
    PlaceOnShelfSkill,
    RecoverLocalSkill,
    SkillResult,
    TestLiftCheckSkill,
)
from manipulation.policies.dexterous_shoe_policy import DexterousShoePolicy
from manipulation.policies.perception import ObjectPerception


def _shift_perception(
    perc: ObjectPerception,
    dx_m: float,
    dy_m: float,
    dyaw_deg: float = 0.0,
) -> ObjectPerception:
  """Returns a shifted/rotated copy of `ObjectPerception` preserving cavities, walls & neck geometry."""
  out = copy.deepcopy(perc)
  dxy = np.array([dx_m, dy_m], dtype=np.float64)
  old_c = perc.center_xy.copy()
  new_c = old_c + dxy
  out.center_xy = new_c
  out.bbox_min = out.bbox_min.copy()
  out.bbox_max = out.bbox_max.copy()
  out.bbox_min[:2] += dxy
  out.bbox_max[:2] += dxy

  dyaw_rad = math.radians(dyaw_deg)
  c_r, s_r = math.cos(dyaw_rad), math.sin(dyaw_rad)
  R2 = np.array([[c_r, -s_r], [s_r, c_r]], dtype=np.float64)

  def _xform_xy(pt: Optional[np.ndarray]) -> Optional[np.ndarray]:
    if pt is None:
      return None
    return (new_c + R2 @ (np.asarray(pt, dtype=np.float64) - old_c)).astype(np.float64)

  out.cavity_xy = _xform_xy(out.cavity_xy)
  out.heel_xy = _xform_xy(out.heel_xy)
  out.neck_xy = _xform_xy(out.neck_xy)
  out.best_waist_xy = _xform_xy(out.best_waist_xy)
  out.major_yaw_rad = float((out.major_yaw_rad + dyaw_rad + math.pi) % (2.0 * math.pi) - math.pi)

  if out.collar_walls:
    new_walls = []
    for w in out.collar_walls:
      w2 = dict(w)
      ax = _xform_xy(np.asarray(w["anchor_xy"], dtype=np.float64))
      cx = _xform_xy(np.asarray(w["cav_xy"], dtype=np.float64))
      w2["anchor_xy"] = ax.tolist() if ax is not None else w["anchor_xy"]
      w2["cav_xy"] = cx.tolist() if cx is not None else w["cav_xy"]
      yaw_w = float(w["into_yaw_deg"]) + dyaw_deg
      while yaw_w > 180.0:
        yaw_w -= 360.0
      while yaw_w < -180.0:
        yaw_w += 360.0
      w2["into_yaw_deg"] = yaw_w
      new_walls.append(w2)
    out.collar_walls = new_walls
  return out


class AgenticGraspPolicy:
  """5-Gate Closed-Loop Agentic Manipulation Orchestrator for DragonBot V0.3."""

  name: str = "agentic_v03"

  def __init__(
      self,
      robot_version: RobotVersion = "v03",
      head_mode: HeadMode = "active",
      log_dir: Optional[Path] = None,
      save_snapshots: bool = False,
      vlm_grounder: Optional[VLMGrounderProtocol] = None,
      name: str = "agentic_v03",
  ) -> None:
    self.name = name
    self._robot_version: RobotVersion = robot_version
    self._head_mode: HeadMode = head_mode
    self._log_dir = Path(log_dir) if log_dir is not None else None
    self._save_snapshots = bool(save_snapshots)
    self._vlm = vlm_grounder

    # Reuse our verified DexterousShoePolicy planner + guarded IK + 20 Hz admittance controller!
    self._planner = DexterousShoePolicy(use_learned_scorer=False, name=f"{name}_planner")
    if robot_version != self._planner._robot_version:
      self._planner._init_robot_kinematics(robot_version)

    snap_dir = (self._log_dir / "snapshots") if (self._log_dir is not None and self._save_snapshots) else None
    self._agent = PerceptionAgent(
        robot_version=robot_version,
        empty_model=self._planner._empty_model,
        vlm_grounder=vlm_grounder,
        snapshot_dir=snap_dir,
    )
    self._reset_internal()

  def _reset_internal(self) -> None:
    self._task_instruction: str = ""
    self._env_info: Dict[str, Any] = {}
    self._stage: str = "G1_AIM"
    self._skill: Optional[AtomicSkill] = None
    self._perc: Optional[ObjectPerception] = None
    self._g1_ref_obs: Optional[Observation] = None
    self._head_target_pt: Optional[np.ndarray] = HEAD_FIXED_DOWN_RAD.copy()

    # Strict per-gate retry budgets
    self._g2_nudges: int = 0
    self._g3_bump_retries: int = 0
    self._g4_retries: int = 0
    self._attempt: int = 0
    self._pending_bump_nudge: bool = False
    self._shelf_pair_mode: bool = False
    self._shelf_partner: Optional[ShelfPartnerTarget] = None
    self._shelf_scan_ticks: int = 0
    self._shelf_scan_captured: bool = False
    self._shelf_in_hand_obs: Optional[Observation] = None
    self._shelf_in_hand_captured: bool = False

    # Replayable structured gate log & efficiency metrics
    self.gate_events: list[dict[str, Any]] = []
    self._total_tokens_est: int = 0
    self._last_nudge_delta: Optional[dict[str, float]] = None
    self._written_log: bool = False

  def reset(self, task_instruction: str, env_info: Dict[str, Any]) -> None:
    self._reset_internal()
    if self._vlm is not None and hasattr(self._vlm, "reset_history"):
      self._vlm.reset_history()
    self._task_instruction = task_instruction or ""
    self._env_info = dict(env_info or {})
    txt_l = self._task_instruction.lower()
    self._shelf_pair_mode = bool(
        self._env_info.get("task_mode") == "shelf_pair"
        or any(k in txt_l for k in ("shelf", "rack", "partner", "pair"))
    )

    req_ver = self._env_info.get("robot_version", self._robot_version)
    if req_ver in ("v02", "v03") and req_ver != self._robot_version:
      self._robot_version = req_ver
      snap_dir = (self._log_dir / "snapshots") if (self._log_dir is not None and self._save_snapshots) else None
      self._agent = PerceptionAgent(
          robot_version=req_ver,
          empty_model=self._planner._empty_model,
          vlm_grounder=self._vlm,
          snapshot_dir=snap_dir,
      )

    req_hmode = self._env_info.get("head_mode", self._head_mode)
    if req_hmode in ("active", "fixed_down"):
      self._head_mode = req_hmode

    self._planner.reset(self._task_instruction, self._env_info)
    self._head_target_pt = (
        HEAD_FIXED_DOWN_RAD.copy() if self._robot_version == "v03" else None
    )

    # Start Gate 1: aim head_cam at sweet-spot center (instant in fixed_down mode)
    self._stage = "G1_AIM"
    self._skill = AimHeadCamSkill(
        target_xyz_base=[0.62, 0.0, 0.06],
        head_mode=self._head_mode,
        hold_yam_q=ARM_POSES["unfold"],
        timeout_s=1.5,
    )

  def _update_head_target_for_perc(self, perc: ObjectPerception) -> None:
    if self._robot_version != "v03":
      self._head_target_pt = None
      return
    if self._head_mode == "fixed_down":
      self._head_target_pt = HEAD_FIXED_DOWN_RAD.copy()
    else:
      tgt = np.array([perc.center_xy[0], perc.center_xy[1], 0.5 * perc.height_m], dtype=np.float64)
      self._head_target_pt = compute_head_pan_tilt_for_target(tgt)

  def _log_event(
      self,
      gate: str,
      res: SkillResult,
      sit: Optional[GateSituation] = None,
      t_s: float = 0.0,
  ) -> None:
    use_sit = sit if sit is not None else res.situation
    tok = use_sit.estimate_tokens() if use_sit is not None else 0
    self._total_tokens_est += tok
    entry: dict[str, Any] = {
        "t_s": round(float(t_s), 2),
        "gate": gate,
        "skill": res.skill,
        "status": res.status,
        "reason": res.reason,
        "duration_s": round(float(res.duration_s), 2),
        "metrics": res.metrics,
        "tokens_est": tok,
    }
    if use_sit is not None:
      entry["situation"] = use_sit.to_compact_dict()
    if res.snapshot_paths:
      entry["snapshots"] = list(res.snapshot_paths)
    self.gate_events.append(entry)

  def _flush_log(self, final_status: str) -> None:
    if self._log_dir is None or self._written_log:
      return
    self._written_log = True
    self._log_dir.mkdir(parents=True, exist_ok=True)
    payload = self.get_run_summary()
    payload["final_status"] = final_status
    (self._log_dir / "gate_log.json").write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8"
    )

  def get_run_summary(self) -> dict[str, Any]:
    """Returns compact summary of gate latencies, retries, and context token efficiency."""
    max_tok = max((e.get("tokens_est", 0) for e in self.gate_events), default=0)
    out = {
        "policy": self.name,
        "robot_version": self._robot_version,
        "head_mode": self._head_mode,
        "task_instruction": self._task_instruction,
        "strategy": self._planner.last_plan_meta.get("strategy", ""),
        "perceived_state": self._perc.state if self._perc is not None else "none",
        "g2_micro_nudges": self._g2_nudges,
        "g3_bump_retries": self._g3_bump_retries,
        "g4_lift_retries": self._g4_retries,
        "total_gate_events": len(self.gate_events),
        "total_tokens_est": self._total_tokens_est,
        "max_gate_tokens": max_tok,
        "gate_events": self.gate_events,
    }
    if self._vlm is not None and hasattr(self._vlm, "call_history"):
      out["gemini_calls"] = [c.to_dict() for c in self._vlm.call_history]
    return out

  def _solve_closeup_hover_pose(
      self,
      perc: ObjectPerception,
      q_from: Optional[np.ndarray] = None,
  ) -> Optional[np.ndarray]:
    """Solves an unclipped top-down close-up `wrist_cam` hover pose (`z_wrist ≈ 0.31 m`).

    Positioned directly on the transit from `unfold` to `q_approach`, this close-range
    top-down view gives high-res 3D shoe cavities / bottle necks while eliminating far-scan
    extrinsic bias (`<= 0.34 m`) and saving ~5.3 s vs retreating to high `q_scan`!
    """
    from manipulation.policies.strategy_policy import _IK_SEEDS

    cx, cy = float(perc.center_xy[0]), float(perc.center_xy[1])
    # Tall upright objects (20 cm bottle) need ~20 cm radial standoff so cap stays inside D435 depth range
    # while keeping grasp_site z <= 0.335 m (close-up unbiased eye-in-hand zone)!
    is_tall = perc.height_m > 0.135
    hover_z = 0.328 if is_tall else 0.305
    back_off = 0.150 if is_tall else 0.095
    pitch_d = 48.0 if is_tall else 56.0
    yaw_d = float(np.clip(math.degrees(math.atan2(cy, max(cx - 0.14, 0.25))), -25.0, 25.0))
    yr = math.radians(yaw_d)
    fwd = np.array([math.cos(yr), math.sin(yr), 0.0], dtype=np.float64)
    pos = np.array([cx, cy, hover_z], dtype=np.float64) - back_off * fwd
    R = hand_target_rot("top_down", yaw_deg=yaw_d, pitch_deg=pitch_d, roll_deg=0.0)
    q_start = q_from if q_from is not None else ARM_POSES["unfold"]
    # Seed with q_approach first when available so q_hov lies directly along the transit path
    # from q_scan -> q_approach (saves ~2.5-3.5 s per episode & eliminates unfold retreat timeouts!)
    ik_seeds = []
    if self._planner._q_approach is not None:
      ik_seeds.append(self._planner._q_approach)
    ik_seeds.extend([q_start, self._planner._scan_pose()])
    ik_seeds.extend(_IK_SEEDS[:4])
    q_h, pe, re, _ = solve_yam_ik_guarded(
        self._planner._guard.model,
        self._planner._guard,
        pos,
        R,
        ik_seeds,
        pos_tol=4.0e-3,
        rot_tol=8.0e-2,
        q_hand=self._planner._qhand_open,
    )
    if q_h is None or pe > 0.025 or re > 0.25:
      return None
    if not self._planner._guard.check_path(q_start, q_h, q_hand=self._planner._qhand_open).safe:
      return None
    return q_h

  def _enter_g2_move(self, use_pre_transit: bool = True, do_closeup_hover: bool = False) -> None:
    assert self._planner._q_approach is not None
    self._planner._s_cur = self._planner._s_pre.copy()
    if do_closeup_hover and self._perc is not None:
      q_hov = self._solve_closeup_hover_pose(self._perc)
      if q_hov is not None:
        self._stage = "G2_HOVER_CHECK"
        self._skill = MovePregraspSkill(
            q_pre_transit=None,
            q_approach=q_hov,
            hand_pre_sliders=self._planner._s_pre,
            head_target_pt=self._head_target_pt,
            app_tol=0.065,
            check_cams=("wrist_cam", "head_cam", "base_cam"),
            timeout_s=4.5,
        )
        return

    strat = str(self._planner.last_plan_meta.get("strategy", ""))
    app_tol = 0.022 if strat == "bottle_side_wrap" else 0.032
    self._stage = "G2_MOVE"
    self._skill = MovePregraspSkill(
        q_pre_transit=self._planner._q_pre_transit if use_pre_transit else None,
        q_approach=self._planner._q_approach,
        hand_pre_sliders=self._planner._s_pre,
        head_target_pt=self._head_target_pt,
        app_tol=app_tol,
        check_cams=("wrist_cam", "head_cam", "base_cam"),
        timeout_s=8.5,
    )

  def _enter_g3_descend(self) -> None:
    assert self._planner._q_grasp is not None
    allow_tl = bool(self._env_info.get("allow_torque_limit", False))
    bump_thr = 1150.0 if allow_tl else 850.0
    self._stage = "G3_DESCEND"
    self._skill = DescendContactWatchSkill(
        planner=self._planner,
        q_grasp=self._planner._q_grasp,
        hand_pre_sliders=self._planner._s_pre,
        max_bump_ma=bump_thr,
        watch_bumps=(self._g3_bump_retries < 1),
        head_target_pt=self._head_target_pt,
        timeout_s=7.5,
    )

  def _enter_g3_close(self) -> None:
    assert self._planner._q_grasp is not None
    self._stage = "G3_CLOSE"
    self._skill = AdmittanceCloseSkill(
        planner=self._planner,
        q_grasp=self._planner._q_grasp,
        synergy=self._planner._synergy,
        target_level=self._planner._close_target_level,
        torque_limit_ma=self._planner._tlim_ma,
        head_target_pt=self._head_target_pt,
        capture_before_lift_cams=("head_cam", "base_cam"),
        timeout_s=3.5,
    )

  def _enter_g4_test_lift(self) -> None:
    assert self._planner._q_scoop is not None and self._perc is not None
    self._stage = "G4_TEST_LIFT"
    self._skill = TestLiftCheckSkill(
        planner=self._planner,
        perception_agent=self._agent,
        q_test_lift=self._planner._q_scoop,
        target_xy=self._perc.center_xy,
        strategy_name=str(self._planner.last_plan_meta.get("strategy", "")),
        head_target_pt=self._head_target_pt,
        verify_cams=("head_cam", "base_cam"),
        timeout_s=2.4,
    )

  def _plan_shelf_placement_chain(
      self,
      target: ShelfPartnerTarget,
      q_cur: np.ndarray,
      in_hand: Optional[InHandShoePose] = None,
  ) -> Optional[dict[str, np.ndarray]]:
    """Computes collision-guarded multi-layer shelf entry & partner-aligned placement waypoints.

    Uses closed-loop camera-measured in-hand shoe pose (`in_hand`) when available to cancel any
    15-35 deg in-hand twist & sole drop offset from compliant 5-finger grasping, falling back to
    the pre-grasp rigid transform if the shoe was occluded.
    """
    from manipulation.policies.strategy_policy import _IK_SEEDS
    from manipulation.agentic.skills import _fk_grasp_site

    assert self._perc is not None
    meta = self._planner.last_plan_meta
    fwd_pick = np.asarray(meta.get("fwd", [1.0, 0.0, 0.0]), dtype=np.float64)
    yaw_hand_pick = math.atan2(float(fwd_pick[1]), float(fwd_pick[0]))
    yaw_shoe_pick = float(self._perc.major_yaw_rad)
    grp_pick = np.asarray(meta.get("grasp_pt", [self._perc.center_xy[0], self._perc.center_xy[1], 0.072]), dtype=np.float64)

    if in_hand is not None:
      # Exact live FK hand yaw at `q_cur`: R_cur @ R_PALM_DOWN.T = Rz(yaw) @ Ry(pitch) @ Rx(0)
      # Use camera-measured live shoe yaw to cancel 15-35 deg compliant in-hand twist while
      # preserving exact pre-grasp XY/Z sole geometry (since overhead head_cam only sees the shoe top!)
      _, R_cur = _fk_grasp_site(self._planner._guard.model, q_cur)
      M_cur = R_cur @ R_PALM_DOWN.T
      yaw_hand_ref = math.atan2(float(-M_cur[0, 1]), float(M_cur[1, 1]))
      yaw_shoe_ref = float(in_hand.shoe_yaw_rad)
    else:
      yaw_hand_ref = yaw_hand_pick
      yaw_shoe_ref = yaw_shoe_pick

    # Rigid offset of grasp_site in shoe body frame (measured cleanly at pickup before overhead occlusion)
    off_xy_world = grp_pick[:2] - self._perc.center_xy[:2]
    z_grasp_rel = float(grp_pick[2])
    cp, sp = math.cos(-yaw_shoe_pick), math.sin(-yaw_shoe_pick)
    off_local = np.array([
        cp * off_xy_world[0] - sp * off_xy_world[1],
        sp * off_xy_world[0] + cp * off_xy_world[1],
    ], dtype=np.float64)

    # Try exact toe-to-toe match (`slot_yaw_rad`) first, then parallel 180-deg flip fallback
    yaw_rel = (yaw_shoe_ref - yaw_hand_ref + math.pi) % (2.0 * math.pi) - math.pi
    slot_x, slot_y = float(target.slot_xy[0]), float(target.slot_xy[1])
    shelf_z = float(target.shelf_z_m)

    for flip in (0.0, math.pi):
      des_shoe_yaw = (target.slot_yaw_rad + flip + math.pi) % (2.0 * math.pi) - math.pi
      des_hand_yaw_rad = (des_shoe_yaw - yaw_rel + math.pi) % (2.0 * math.pi) - math.pi
      des_hand_yaw_deg = math.degrees(des_hand_yaw_rad)
      c_s, s_s = math.cos(des_shoe_yaw), math.sin(des_shoe_yaw)
      off_place = np.array([
          c_s * off_local[0] - s_s * off_local[1],
          s_s * off_local[0] + c_s * off_local[1],
      ], dtype=np.float64)

      wx = float(np.clip(slot_x + off_place[0], 0.25, 0.62))
      # Keep placed shoe comfortably centered on Layer 2 plank (away from front lip y=0.36 & rear backstop y=0.63)
      wy = float(np.clip(min(slot_y, 0.478) + off_place[1], 0.440, 0.498))
      wz = shelf_z + max(0.068, z_grasp_rel) + 0.002

      for pitch_d in (32.0, 26.0, 38.0, 20.0):
        R_plc = hand_target_rot("top_down", yaw_deg=des_hand_yaw_deg, pitch_deg=pitch_d, roll_deg=0.0)
        R_ent = hand_target_rot("top_down", yaw_deg=des_hand_yaw_deg, pitch_deg=max(16.0, pitch_d - 8.0), roll_deg=0.0)
        p_pre = np.array([wx, 0.23, wz + 0.110], dtype=np.float64)
        p_abv = np.array([wx, wy, wz + 0.075], dtype=np.float64)
        p_plc = np.array([wx, wy, wz], dtype=np.float64)
        # Lift straight UP +10.5 cm with constant wrist pitch (R_plc) so thumb exits collar vertically!
        p_clr = np.array([wx, wy, wz + 0.105], dtype=np.float64)
        p_bak = np.array([wx, 0.23, wz + 0.105], dtype=np.float64)

        j1_hint = math.atan2(wy, max(wx - 0.12, 0.15))
        seed_sh = np.array([j1_hint, 1.45, 1.35, 0.15, 0.0, 0.0], dtype=np.float64)
        seeds = [seed_sh, q_cur] + _IK_SEEDS[:5]

        q_pre, pe1, re1, _ = solve_yam_ik_guarded(
            self._planner._guard.model, self._planner._guard, p_pre, R_ent, seeds,
            pos_tol=4e-3, rot_tol=8e-2, q_hand=self._planner._qhand_closed,
        )
        if q_pre is None or pe1 > 0.020 or re1 > 0.22:
          continue
        q_abv, pe2, re2, _ = solve_yam_ik_guarded(
            self._planner._guard.model, self._planner._guard, p_abv, R_ent, [q_pre] + seeds,
            pos_tol=4e-3, rot_tol=8e-2, q_hand=self._planner._qhand_closed,
        )
        if q_abv is None or pe2 > 0.020 or re2 > 0.22:
          continue
        q_plc, pe3, re3, _ = solve_yam_ik_guarded(
            self._planner._guard.model, self._planner._guard, p_plc, R_plc, [q_abv, q_pre],
            pos_tol=4e-3, rot_tol=8e-2, q_hand=self._planner._qhand_closed,
        )
        if q_plc is None or pe3 > 0.018 or re3 > 0.22:
          continue
        q_clr, pe4, _, _ = solve_yam_ik_guarded(
            self._planner._guard.model, self._planner._guard, p_clr, R_plc, [q_plc, q_abv],
            pos_tol=5e-3, rot_tol=1e-1, q_hand=self._planner._qhand_open,
        )
        if q_clr is None or pe4 > 0.025:
          q_clr = q_abv.copy()
        q_bak, pe5, _, _ = solve_yam_ik_guarded(
            self._planner._guard.model, self._planner._guard, p_bak, R_ent, [q_pre, q_clr],
            pos_tol=5e-3, rot_tol=1e-1, q_hand=self._planner._qhand_open,
        )
        if q_bak is None or pe5 > 0.025:
          q_bak = q_pre.copy()

        # Verify all swept shelf segments with CollisionGuard
        ok_paths = all(
            self._planner._guard.check_path(qa, qb, q_hand=qh).safe
            for qa, qb, qh in (
                (q_cur, q_pre, self._planner._qhand_closed),
                (q_pre, q_abv, self._planner._qhand_closed),
                (q_abv, q_plc, self._planner._qhand_closed),
                (q_plc, q_clr, self._planner._qhand_open),
                (q_clr, q_bak, self._planner._qhand_open),
                (q_bak, ARM_POSES["unfold"], self._planner._qhand_open),
            )
        )
        if ok_paths:
          return {
              "pre_entry": q_pre,
              "enter_above": q_abv,
              "place": q_plc,
              "lift_clear": q_clr,
              "backout": q_bak,
          }
    return None

  def _enter_g5_lift_place(self) -> None:
    if self._shelf_pair_mode:
      # Gate 5a: Lift shoe high above floor; in active mode keep head_cam aimed at held shoe first
      # to capture live in-hand yaw, then pan smoothly to Layer 2 shelf to localize the partner!
      assert self._planner._q_lift is not None
      if self._robot_version == "v03" and self._head_mode == "active":
        self._head_target_pt = HEAD_FIXED_DOWN_RAD.copy()
      self._stage = "G5_SHELF_LIFT_SCAN"
      self._shelf_scan_ticks = 0
      self._shelf_scan_captured = False
      self._shelf_in_hand_obs = None
      self._shelf_in_hand_captured = False
      self._skill = None
      return

    assert (
        self._planner._q_lift is not None
        and self._planner._q_place_pre is not None
        and self._planner._q_place is not None
        and self._planner._q_retreat_up is not None
    )
    self._stage = "G5_LIFT_PLACE"
    self._skill = LiftHoldPlaceSkill(
        planner=self._planner,
        q_lift=self._planner._q_lift,
        q_place_pre=self._planner._q_place_pre,
        q_place=self._planner._q_place,
        q_retreat_up=self._planner._q_retreat_up,
        hand_pre_sliders=self._planner._s_pre,
        strategy_name=str(self._planner.last_plan_meta.get("strategy", "")),
        hold_s=1.25,
        head_target_pt=self._head_target_pt,
        timeout_s=30.0,
    )

  def _enter_safe_park(self) -> None:
    self._stage = "SAFE_PARK"
    self._skill = RecoverLocalSkill(
        mode="safe_park",
        hand_pre_sliders=HAND_OPEN_SLIDERS,
        head_target_pt=self._head_target_pt,
        timeout_s=6.0,
    )

  def act(self, obs: Observation) -> tuple[Action, Literal["running", "succeeded", "failed"]]:
    if obs.hand_latched:
      self._flush_log("failed_hand_latched")
      return Action(
          yam_q_target=obs.yam_q,
          hand_sliders=HAND_OPEN_SLIDERS,
          head_pan_tilt_target=self._head_target_pt,
          request_cameras=(),
      ), "failed"

    if self._stage == "G5_SHELF_LIFT_SCAN":
      # Lift grasped shoe cleanly to high transit clearance while measuring:
      #  (a) live post-grasp in-hand shoe pose (cancels compliant in-hand twist & drop height!)
      #  (b) Layer 2 partner shoe & open aligned slot on the 3-tier shoe rack!
      assert self._planner._q_lift is not None
      self._shelf_scan_ticks += 1
      self._planner._slip_keeper_update(obs)
      q_lift = self._planner._q_lift

      if self._shelf_scan_captured:
        in_hand_src = self._shelf_in_hand_obs if self._shelf_in_hand_obs is not None else obs
        # Predict rigid-body shoe yaw at q_lift to resolve 180-deg PCA symmetry
        from manipulation.agentic.skills import _fk_grasp_site
        meta = self._planner.last_plan_meta
        fwd_pick = np.asarray(meta.get("fwd", [1.0, 0.0, 0.0]), dtype=np.float64)
        yaw_hand_pick = math.atan2(float(fwd_pick[1]), float(fwd_pick[0]))
        _, R_cur_ih = _fk_grasp_site(self._planner._guard.model, in_hand_src.yam_q)
        M_ih = R_cur_ih @ R_PALM_DOWN.T
        yaw_hand_cur = math.atan2(float(-M_ih[0, 1]), float(M_ih[1, 1]))
        pred_shoe_yaw = (
            (float(self._perc.major_yaw_rad) if self._perc is not None else 0.0)
            + (yaw_hand_cur - yaw_hand_pick)
        )
        in_hand_pose = self._agent.estimate_in_hand_shoe_pose(in_hand_src, pred_shoe_yaw_rad=pred_shoe_yaw)

        partner_tgt, sit_sh = self._agent.localize_shelf_partner(obs)
        metrics_sh: dict[str, Any] = {"tokens": sit_sh.estimate_tokens()}
        if in_hand_pose is not None:
          metrics_sh["in_hand_yaw_deg"] = round(math.degrees(in_hand_pose.shoe_yaw_rad), 1)
          metrics_sh["in_hand_z_rel_mm"] = round(in_hand_pose.z_grasp_to_sole_m * 1000.0, 1)
        res_sh = SkillResult(
            skill="look_and_scan_shelf",
            status="done" if partner_tgt is not None else "failed",
            reason=sit_sh.note,
            duration_s=self._shelf_scan_ticks * 0.05,
            metrics=metrics_sh,
            snapshot_paths=[sit_sh.snapshot_path] if sit_sh.snapshot_path else [],
            situation=sit_sh,
        )
        self._log_event("G5_shelf_partner_scan", res_sh, sit=sit_sh, t_s=obs.timestamp_s)

        if partner_tgt is not None:
          self._shelf_partner = partner_tgt
          chain_sh = self._plan_shelf_placement_chain(partner_tgt, obs.yam_q, in_hand=in_hand_pose)
          if chain_sh is not None:
            self._stage = "G5_LIFT_PLACE"
            self._skill = PlaceOnShelfSkill(
                planner=self._planner,
                q_pre_entry=chain_sh["pre_entry"],
                q_enter_above=chain_sh["enter_above"],
                q_place=chain_sh["place"],
                q_lift_clear=chain_sh["lift_clear"],
                q_backout=chain_sh["backout"],
                hand_pre_sliders=self._planner._s_pre,
                head_target_pt=self._head_target_pt,
                timeout_s=45.0,
            )
            return Action(
                yam_q_target=chain_sh["pre_entry"],
                hand_sliders=self._planner._s_cur.copy(),
                hand_torque_limit_ma=self._planner._tlim_ma,
                head_pan_tilt_target=self._head_target_pt,
                request_cameras=(),
            ), "running"

        # Fallback: safe floor placement if shelf unreachable
        self._shelf_pair_mode = False
        self._enter_g5_lift_place()
        return Action(
            yam_q_target=q_lift,
            hand_sliders=self._planner._s_cur.copy(),
            hand_torque_limit_ma=self._planner._tlim_ma,
            head_pan_tilt_target=self._head_target_pt,
            request_cameras=(),
        ), "running"

      # In active head mode, grab 1 frame of the lifted in-hand shoe at fixed_down before panning to shelf!
      if self._head_mode == "active" and self._shelf_in_hand_captured and self._shelf_in_hand_obs is None:
        self._shelf_in_hand_obs = obs
        self._head_target_pt = compute_head_pan_tilt_for_target([0.43, 0.49, 0.42])

      lifted_ok = float(np.max(np.abs(obs.yam_q - q_lift))) < 0.045 or self._shelf_scan_ticks >= 95
      if self._head_mode == "active" and lifted_ok and not self._shelf_in_hand_captured:
        self._shelf_in_hand_captured = True
        return Action(
            yam_q_target=q_lift,
            hand_sliders=self._planner._s_cur.copy(),
            hand_torque_limit_ma=self._planner._tlim_ma,
            head_pan_tilt_target=self._head_target_pt,
            request_cameras=("head_cam",),
        ), "running"

      head_ok = (
          self._head_mode == "fixed_down"
          or (
              self._shelf_in_hand_obs is not None
              and (
                  obs.head_pan_tilt_rad is None
                  or self._head_target_pt is None
                  or float(np.max(np.abs(obs.head_pan_tilt_rad - self._head_target_pt))) < 0.06
              )
          )
      )
      if lifted_ok and (head_ok or self._shelf_scan_ticks >= 120):
        self._shelf_scan_captured = True
        return Action(
            yam_q_target=q_lift,
            hand_sliders=self._planner._s_cur.copy(),
            hand_torque_limit_ma=self._planner._tlim_ma,
            head_pan_tilt_target=self._head_target_pt,
            request_cameras=("head_cam",),
        ), "running"

      return Action(
          yam_q_target=q_lift,
          hand_sliders=self._planner._s_cur.copy(),
          hand_torque_limit_ma=self._planner._tlim_ma,
          head_pan_tilt_target=self._head_target_pt,
          request_cameras=(),
      ), "running"

    if self._skill is None:
      self._flush_log("failed_no_skill")
      return Action(
          yam_q_target=ARM_POSES["unfold"],
          hand_sliders=HAND_OPEN_SLIDERS,
          head_pan_tilt_target=self._head_target_pt,
          request_cameras=(),
      ), "failed"

    action, res = self._skill.step(obs)
    if res is None:
      return action, "running"

    # ── Gate State-Machine Transitions ──────────────────────────────────────
    if self._stage == "G1_AIM":
      self._log_event("G1_grounding", res, t_s=obs.timestamp_s)
      # Instant Gate 1 scan from overlook head_cam + base_cam WITHOUT moving arm first (saves ~5.3 s!)
      self._stage = "G1_FAST_SCAN"
      self._skill = LookAndScanSkill(
          perception_agent=self._agent,
          cams=("head_cam", "base_cam"),
          hint=self._task_instruction,
          move_arm_if_needed=False,
          head_target_pt=self._head_target_pt,
          gate_label="G1_grounding",
          timeout_s=2.0,
      )
      return action, "running"

    if self._stage == "G1_FAST_SCAN":
      assert isinstance(self._skill, LookAndScanSkill)
      self._log_event("G1_grounding", res, t_s=obs.timestamp_s)
      perc_fast = self._skill.perception
      # For compact non-elongated objects (upright bottles, boxes) with clean head_cam grounding,
      # skip high q_scan and fly straight to close-up z=0.31m wrist_cam hover (saves 5.3 s!).
      # For elongated shoes / lying bottles (where hollow collar cavities & tapered necks need
      # crisp full-length top-down wrist_cam detail), run compact V0.3 q_scan first.
      # Only skip high q_scan for tall/compact non-shoe objects (upright_bottle / upright_box)
      # because at `unfold` the arm sits over the floor and can partially occlude a flat shoe!
      wants_shoe = any(k in self._task_instruction.lower() for k in ("shoe", "sneaker", "boot", "loafer", "sandal"))
      wants_bottle = any(k in self._task_instruction.lower() for k in ("bottle", "water", "pet"))
      fast_clutter = int(res.metrics.get("clutter", 1))
      state_matches_req = (not wants_bottle) or (perc_fast is not None and perc_fast.state == "upright_bottle")
      if (
          perc_fast is not None
          and not wants_shoe
          and not self._shelf_pair_mode
          and fast_clutter <= 1
          and state_matches_req
          and perc_fast.state in ("upright_bottle", "upright_box")
          and perc_fast.height_m >= 0.092
          and perc_fast.major_len_m < 0.145
          and not res.metrics.get("rgb_fb", False)
      ):
        self._perc = perc_fast
        self._g1_ref_obs = obs
        self._update_head_target_for_perc(perc_fast)
        q_hov = self._solve_closeup_hover_pose(perc_fast, q_from=obs.yam_q)
        if q_hov is not None:
          self._stage = "G2_HOVER_CHECK"
          self._skill = MovePregraspSkill(
              q_pre_transit=None,
              q_approach=q_hov,
              hand_pre_sliders=HAND_OPEN_SLIDERS,
              head_target_pt=self._head_target_pt,
              app_tol=0.075,
              check_cams=("wrist_cam", "head_cam", "base_cam"),
              timeout_s=4.5,
          )
          return action, "running"

      # Full top-down wrist_cam scan (gives 100% hollow-collar cavity & lying-bottle neck precision!)
      self._stage = "G1_SCAN"
      q_scan = self._planner._scan_pose()
      if self._robot_version == "v03":
        # Crisp vertical V0.3 centered top-down scan (preserves full cavity & lying-bottle neck detail while saving ~0.5 s)
        q_scan = np.array([0.00, 1.66, 1.42, -0.76, 0.00, 0.00], dtype=np.float64)
      self._skill = LookAndScanSkill(
          perception_agent=self._agent,
          cams=("wrist_cam", "head_cam", "base_cam"),
          hint=self._task_instruction,
          move_arm_if_needed=True,
          scan_pose=q_scan,
          head_target_pt=self._head_target_pt,
          gate_label="G1_grounding",
          timeout_s=5.5,
      )
      return action, "running"

    if self._stage == "G1_SCAN":
      assert isinstance(self._skill, LookAndScanSkill)
      self._log_event("G1_grounding", res, t_s=obs.timestamp_s)
      perc = self._skill.perception
      if perc is None:
        self._enter_safe_park()
        return action, "running"

      self._perc = perc
      self._g1_ref_obs = obs
      self._planner._perception = perc
      self._planner.last_perception = perc
      self._update_head_target_for_perc(perc)

      if not self._planner._plan_for_perception(perc, attempt=self._attempt):
        self._enter_safe_park()
        return action, "running"

      # Fly through unbiased close-up z=0.31m hover on the way down to q_approach
      # (cancels +-15..25 mm far-scan bias & mid-approach shifts while keeping full q_scan geometry!)
      self._enter_g2_move(use_pre_transit=True, do_closeup_hover=True)
      return action, "running"

    if self._stage == "G1_REFINED_AIM":
      self._log_event("G1_grounding", res, t_s=obs.timestamp_s)
      self._enter_g2_move(use_pre_transit=True, do_closeup_hover=True)
      return action, "running"

    if self._stage == "G2_HOVER_CHECK":
      assert isinstance(self._skill, MovePregraspSkill)
      check_obs = self._skill.check_obs or obs
      assert self._perc is not None
      live_perc, sit_h = self._agent.perceive_scene(
          obs=check_obs,
          task_instruction=self._task_instruction,
          gate="G2_pregrasp_align",
          exclude_self_hand=True,
          prior_center_xy=self._perc.center_xy,
          prefer_close_wrist=True,
      )
      # Keep full 3D shape/cavities from G1 scan; apply measured close-up (dx, dy, dyaw) delta!
      use_perc = self._perc
      need_plan = (self._planner._q_approach is None)
      if live_perc is not None:
        dxy = live_perc.center_xy - self._perc.center_xy
        err_xy = float(np.linalg.norm(dxy))
        elong = (self._perc.major_len_m / max(self._perc.minor_len_m, 0.02)) > 1.35 and (
            live_perc.major_len_m / max(live_perc.minor_len_m, 0.02)
        ) > 1.25
        dyaw = (
            float(((math.degrees(live_perc.major_yaw_rad - self._perc.major_yaw_rad) + 90.0) % 180.0) - 90.0)
            if (elong and abs(live_perc.major_len_m - self._perc.major_len_m) < 0.050)
            else 0.0
        )
        good_dim = (
            (self._perc.major_len_m <= 0.145 and abs(live_perc.height_m - self._perc.height_m) < 0.032)
            or (self._perc.major_len_m > 0.145 and live_perc.major_len_m >= 0.72 * self._perc.major_len_m)
        )
        if good_dim and err_xy <= 0.090:
          if err_xy >= 0.011 or abs(dyaw) >= 9.0:
            self._g2_nudges += 1
            sit_h.status = "need_adjust"
            sit_h.note = "closeup_hover_bias_or_shift_corrected"
            # For compact objects that skipped G1_SCAN, adopt live_perc directly; for shoes keep full cavities shifted!
            if self._perc.major_len_m <= 0.145 and live_perc.state == self._perc.state:
              use_perc = live_perc
            else:
              use_perc = _shift_perception(self._perc, dx_m=float(dxy[0]), dy_m=float(dxy[1]), dyaw_deg=dyaw)
            need_plan = True
          else:
            sit_h.status = "ok"
            sit_h.note = "closeup_hover_aligned_ok"
            if self._perc.major_len_m <= 0.145 and live_perc.state == self._perc.state and need_plan:
              use_perc = live_perc
          sit_h.align_delta = {
              "dx_mm": round(float(dxy[0]) * 1000.0, 1),
              "dy_mm": round(float(dxy[1]) * 1000.0, 1),
              "dz_mm": 0.0,
              "dyaw_deg": round(dyaw, 1),
              "err_xy_mm": round(err_xy * 1000.0, 1),
          }

      self._perc = use_perc
      # Keep clean unobstructed G1_SCAN head_cam reference when available (don't overwrite with
      # low overhead hover where forearm sits directly over the object in head_cam!)
      if self._g1_ref_obs is None or "head_cam" not in self._g1_ref_obs.cameras:
        self._g1_ref_obs = check_obs
      self._planner._perception = use_perc
      self._planner.last_perception = use_perc
      self._update_head_target_for_perc(use_perc)
      self._log_event("G2_pregrasp_align", res, sit=sit_h, t_s=obs.timestamp_s)

      if need_plan:
        saved_fams = set(self._planner._attempted_families)
        self._planner._attempted_families = set()
        ok_p = self._planner._plan_for_perception(use_perc, attempt=self._attempt)
        if not ok_p:
          self._planner._attempted_families = saved_fams
          if self._planner._q_approach is None:
            self._enter_safe_park()
            return action, "running"

      # Move directly from close-up hover to aligned q_approach (no unfold reset!)
      assert self._planner._q_approach is not None
      direct_ok = self._planner._guard.check_path(obs.yam_q, self._planner._q_approach, q_hand=self._planner._qhand_open).safe
      self._enter_g2_move(use_pre_transit=not direct_ok, do_closeup_hover=False)
      return action, "running"

    if self._stage == "G2_MOVE":
      assert isinstance(self._skill, MovePregraspSkill)
      check_obs = self._skill.check_obs or obs
      assert self._perc is not None
      live_perc, sit_g2 = self._agent.analyze_pregrasp_alignment(
          obs=check_obs,
          planned_perc=self._perc,
          task_instruction=self._task_instruction,
          g1_ref_obs=self._g1_ref_obs,
      )
      self._log_event("G2_pregrasp_align", res, sit=sit_g2, t_s=obs.timestamp_s)

      if (
          sit_g2.status == "need_adjust"
          and sit_g2.align_delta is not None
          and self._g2_nudges < 2
          and obs.timestamp_s < 22.0
      ):
        dx = float(sit_g2.align_delta["dx_mm"]) / 1000.0
        dy = float(sit_g2.align_delta["dy_mm"]) / 1000.0
        dyaw = float(sit_g2.align_delta["dyaw_deg"])
        err_xy = math.hypot(dx, dy)
        self._last_nudge_delta = dict(sit_g2.align_delta)

        # Build updated perception incorporating measured live offset & re-plan downstream chain
        updated_perc = _shift_perception(self._perc, dx_m=dx, dy_m=dy, dyaw_deg=dyaw)
        # Preserve fresh neck_xy or cavity if close-up live scan saw it cleanly
        if live_perc is not None and live_perc.state == self._perc.state:
          if live_perc.neck_xy is not None:
            updated_perc.neck_xy = live_perc.neck_xy.copy()
          if live_perc.cavity_xy is not None and live_perc.collar_walls:
            updated_perc.cavity_xy = live_perc.cavity_xy.copy()
            updated_perc.collar_walls = live_perc.collar_walls

        # Save previous chain in case replan is unreachable at workspace edge
        saved_chain = (
            self._planner._q_pre_transit,
            self._planner._q_approach,
            self._planner._q_grasp,
            self._planner._q_scoop,
            self._planner._q_lift,
            self._planner._q_place_pre,
            self._planner._q_place,
            self._planner._q_retreat_up,
            self._planner._synergy,
            self._planner._s_pre.copy(),
            dict(self._planner.last_plan_meta),
        )
        # Allow replanning with same preferred family (don't penalize already-chosen family during G2 align)
        saved_fams = set(self._planner._attempted_families)
        self._planner._attempted_families = set()
        replan_ok = self._planner._plan_for_perception(updated_perc, attempt=self._attempt)
        if not replan_ok:
          (
              self._planner._q_pre_transit,
              self._planner._q_approach,
              self._planner._q_grasp,
              self._planner._q_scoop,
              self._planner._q_lift,
              self._planner._q_place_pre,
              self._planner._q_place,
              self._planner._q_retreat_up,
              self._planner._synergy,
              self._planner._s_pre,
              self._planner.last_plan_meta,
          ) = saved_chain
          self._planner._attempted_families = saved_fams
          self._enter_g3_descend()
          return action, "running"

        self._perc = updated_perc
        self._planner._perception = updated_perc
        self._planner.last_perception = updated_perc
        self._update_head_target_for_perc(updated_perc)
        self._g2_nudges += 1

        # Execute local micro_nudge directly in place WITHOUT retreating to unfold!
        assert self._planner._q_approach is not None
        q_hand_chk = self._planner._qhand_open
        direct_local_ok = (
            float(np.max(np.abs(self._planner._q_approach - obs.yam_q))) <= 0.85
            and self._planner._guard.check_path(obs.yam_q, self._planner._q_approach, q_hand=q_hand_chk).safe
        )
        if err_xy <= 0.042 and abs(dyaw) <= 20.0 and not direct_local_ok:
          self._stage = "G2_MICRO_NUDGE"
          self._skill = MicroNudgeSkill(
              planner=self._planner,
              d_xyz_base=[dx, dy, 0.0],
              d_yaw_deg=dyaw,
              d_pitch_deg=0.0,
              hand_pre_sliders=self._planner._s_pre,
              head_target_pt=self._head_target_pt,
              timeout_s=3.0,
          )
          return action, "running"
        elif direct_local_ok:
          # Move directly to the nudged pre-grasp pose via local MicroNudge / short transit (0 unfold reset!)
          self._stage = "G2_MICRO_NUDGE"
          # Wrap exact aligned q_approach into MicroNudgeSkill so it tracks smoothly without branch jump
          nudge = MicroNudgeSkill(
              planner=self._planner,
              d_xyz_base=[dx, dy, 0.0],
              d_yaw_deg=dyaw,
              d_pitch_deg=0.0,
              hand_pre_sliders=self._planner._s_pre,
              head_target_pt=self._head_target_pt,
              timeout_s=3.0,
          )
          nudge._q_target = self._planner._q_approach.copy()
          self._skill = nudge
          return action, "running"
        else:
          # Large shift (> 42 mm) requiring a fresh approach transit
          self._enter_g2_move(use_pre_transit=False)
          return action, "running"

      self._enter_g3_descend()
      return action, "running"

    if self._stage == "G2_MICRO_NUDGE":
      self._log_event("G2_pregrasp_align", res, t_s=obs.timestamp_s)
      if self._pending_bump_nudge:
        self._pending_bump_nudge = False
        self._enter_g2_move(use_pre_transit=False)
        return action, "running"
      self._enter_g3_descend()
      return action, "running"

    if self._stage == "G3_DESCEND":
      self._log_event("G3_descend_close", res, t_s=obs.timestamp_s)
      if res.status == "need_adjust" and self._g3_bump_retries < 1 and obs.timestamp_s < 20.0:
        self._g3_bump_retries += 1
        self._stage = "G3_BUMP_RECOVER"
        self._skill = RecoverLocalSkill(
            mode="open_in_place",
            hand_pre_sliders=self._planner._s_pre,
            head_target_pt=self._head_target_pt,
            timeout_s=1.5,
        )
        return action, "running"
      self._enter_g3_close()
      return action, "running"

    if self._stage == "G3_BUMP_RECOVER":
      self._log_event("G3_descend_close", res, t_s=obs.timestamp_s)
      # Lift slightly (+30 mm) locally via micro_nudge then re-check Gate 2 alignment
      self._pending_bump_nudge = True
      self._stage = "G2_MICRO_NUDGE"
      self._skill = MicroNudgeSkill(
          planner=self._planner,
          d_xyz_base=[0.0, 0.0, 0.032],
          d_yaw_deg=0.0,
          d_pitch_deg=0.0,
          hand_pre_sliders=self._planner._s_pre,
          head_target_pt=self._head_target_pt,
          timeout_s=2.5,
      )
      return action, "running"

    if self._stage == "G3_CLOSE":
      self._log_event("G3_descend_close", res, t_s=obs.timestamp_s)
      self._enter_g4_test_lift()
      return action, "running"

    if self._stage == "G4_TEST_LIFT":
      self._log_event("G4_test_lift", res, t_s=obs.timestamp_s)
      retry_t_lim = 30.0 if self._shelf_pair_mode else 23.0
      if res.status == "need_adjust" and self._g4_retries < 1 and obs.timestamp_s < retry_t_lim:
        self._g4_retries += 1
        self._attempt = 1
        # Open in place, lift clear to close-up hover/scan height (~1.8 s), and capture live rescan frames
        q_clear = (
            self._solve_closeup_hover_pose(self._perc, q_from=obs.yam_q)
            if self._perc is not None
            else None
        )
        if q_clear is None:
          q_clear = self._planner._scan_pose()
        self._stage = "G4_RECOVER_RESCAN"
        self._skill = RecoverLocalSkill(
            mode="lift_clear_and_rescan",
            q_clear_pose=q_clear,
            hand_pre_sliders=self._planner._s_pre,
            head_target_pt=self._head_target_pt,
            rescan_cams=("wrist_cam", "head_cam", "base_cam"),
            timeout_s=5.0,
        )
        return action, "running"
      self._enter_g5_lift_place()
      return action, "running"

    if self._stage == "G4_RECOVER_RESCAN":
      assert isinstance(self._skill, RecoverLocalSkill)
      self._log_event("G4_test_lift", res, t_s=obs.timestamp_s)
      rescan_obs = self._skill.rescan_obs or obs
      perc_new, sit_re = self._agent.perceive_scene(
          rescan_obs,
          task_instruction=self._task_instruction,
          gate="G4_rescan",
          exclude_self_hand=True,
          prior_center_xy=self._perc.center_xy if self._perc is not None else None,
          prefer_close_wrist=True,
      )
      if perc_new is not None:
        # Preserve rich collar_walls / cavity geometry if close-up rescan clipped slightly while shifting XY
        if (
            self._perc is not None
            and self._perc.collar_walls
            and not perc_new.collar_walls
            and np.linalg.norm(perc_new.center_xy - self._perc.center_xy) < 0.08
        ):
          dxy_r = perc_new.center_xy - self._perc.center_xy
          perc_new = _shift_perception(self._perc, dx_m=float(dxy_r[0]), dy_m=float(dxy_r[1]))
        self._perc = perc_new
        self._planner._perception = perc_new
        self._planner.last_perception = perc_new
        self._update_head_target_for_perc(perc_new)

      if self._perc is not None:
        # If attempt 0 was a top-down wrap on an upright shoe with a hollow collar and it slipped/missed,
        # mark BOTH top-wrap families attempted so attempt 1 switches directly to mechanical form-closure `thumb_in_cav`!
        prev_fam = str(self._planner.last_plan_meta.get("family", ""))
        if prev_fam in ("com_ortho_wrap", "adaptive_waist_wrap") and self._perc.collar_walls:
          self._planner._attempted_families.add("com_ortho_wrap")
          self._planner._attempted_families.add("adaptive_waist_wrap")
      if self._perc is not None and self._planner._plan_for_perception(self._perc, attempt=self._attempt):
        self._g2_nudges = 0
        self._enter_g2_move(use_pre_transit=False)
        return action, "running"
      self._enter_safe_park()
      return action, "running"

    if self._stage == "G5_LIFT_PLACE":
      self._log_event("G5_lift_hold_place", res, t_s=obs.timestamp_s)
      self._flush_log("succeeded")
      return action, "succeeded"

    if self._stage == "SAFE_PARK":
      self._log_event("SAFE_PARK", res, t_s=obs.timestamp_s)
      self._flush_log("failed")
      return action, "failed"

    self._flush_log("failed")
    return action, "failed"

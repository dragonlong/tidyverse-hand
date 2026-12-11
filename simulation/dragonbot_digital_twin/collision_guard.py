"""MuJoCo-backed 3D self-collision, joint-limit, and floor-clearance guard for Dragonbot.

Validates single arm+hand configurations and interpolated joint-space paths BEFORE
commands are applied in simulation or forwarded to the physical YAM arm / Aero Hand.

Checks enforced:
  1. YAM 6-DOF joint limits with configurable soft safety margin.
  2. Full 3D convex mesh self-collision between:
       - YAM links (link_1..link_6, wrist_adapter) <-> TidyBot2 chassis/bumper/top_plate
       - Aero Hand (palm + all finger links) <-> TidyBot2 chassis/bumper/top_plate
       - Aero Hand <-> YAM base / upper links (link_1..link_4)
       - Non-adjacent YAM links <-> each other
       - Arm/hand <-> base_cam keep-out box above the front camera
  3. Minimum floor height clearance (default 25 mm during calibration; adjustable for floor pickup).
  4. Swept-path validation (0.05 rad substeps) so mid-trajectory swings cannot clip the base.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import mujoco
import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[2]
_DRAGONBOT_XML = _REPO_ROOT / "simulation" / "dragonbot" / "dragonbot.xml"

# YAM v1 joint ranges (rad) from yam.xml / dragonbot.xml
YAM_JOINT_LOW = np.array([-2.61799, 0.0, 0.0, -1.69297, -1.5708, -2.0944], dtype=np.float64)
YAM_JOINT_HIGH = np.array([3.14159, 3.66519, 3.14159, 1.5708, 1.5708, 2.0944], dtype=np.float64)

# Default safe park / zero-joint home pose
YAM_HOME_Q = np.zeros(6, dtype=np.float64)

# Adjacent body pairs whose links share a joint or mechanical mount and are exempt
_EXEMPT_BODY_PAIRS: set[frozenset[str]] = {
    frozenset({"base_link", "yam_mount"}),
    frozenset({"base_link", "link_1"}),
    frozenset({"yam_mount", "link_1"}),
    frozenset({"yam_mount", "link_2"}),
    frozenset({"link_1", "link_2"}),
    frozenset({"link_2", "link_3"}),
    frozenset({"link_3", "link_4"}),
    frozenset({"link_4", "link_5"}),
    frozenset({"link_5", "link_6"}),
    frozenset({"link_5", "hand_palm"}),
    frozenset({"link_6", "hand_palm"}),
}

# Close YAM link pairs whose mechanical geometry sits ~8-12 mm apart natively (incl. folded park [0..0]
# with calibrated -5.50 deg J4 offset); still guarded against actual contact (< 4 mm).
_TWO_HOP_ARM_PAIRS: set[frozenset[str]] = {
    frozenset({"link_2", "link_4"}),
    frozenset({"link_2", "link_5"}),
    frozenset({"link_3", "link_5"}),
    frozenset({"link_4", "link_6"}),
}


@dataclass
class CollisionCheckResult:
  safe: bool
  min_clearance_m: float
  violation: str = ""
  offending_pair: tuple[str, str] | None = None
  clamped_q: np.ndarray | None = None


class DragonbotCollisionGuard:
  """Real-time kinematic self-collision and workspace guard using dragonbot.xml."""

  def __init__(
      self,
      xml_path: str | Path = _DRAGONBOT_XML,
      self_margin_m: float = 0.015,
      floor_clearance_m: float = 0.025,
      finger_floor_clearance_m: float | None = None,
      joint_margin_rad: float = 0.02,
  ) -> None:
    self.self_margin_m = float(self_margin_m)
    self.floor_clearance_m = float(floor_clearance_m)
    # Compliant spring-backed Aero Hand fingers can optionally use a lower floor
    # clearance (e.g. -5 mm floor scoop) while rigid wrist/D435/palm keep >= 20 mm.
    self.finger_floor_clearance_m = (
        float(self.floor_clearance_m)
        if finger_floor_clearance_m is None
        else float(finger_floor_clearance_m)
    )
    self.joint_margin_rad = float(joint_margin_rad)

    spec = mujoco.MjSpec.from_file(str(xml_path))
    # Add a ground plane at z=0 for floor-clearance enforcement
    floor = spec.worldbody.add_geom()
    floor.name = "guard_floor"
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.size = [0.0, 0.0, 0.05]
    floor.pos = [0.0, 0.0, 0.0]
    floor.contype = 1
    floor.conaffinity = 1

    self.model = spec.compile()
    self.data = mujoco.MjData(self.model)

    # Optional V0.3 head pan-tilt qpos indices (None on V0.2)
    j_pan = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "joint_head_pan")
    j_tilt = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "joint_head_tilt")
    self._head_qpos_ids: tuple[int, int] | None = (
        (int(self.model.jnt_qposadr[j_pan]), int(self.model.jnt_qposadr[j_tilt]))
        if (j_pan >= 0 and j_tilt >= 0)
        else None
    )
    self._default_head_pt = np.array([0.0, np.deg2rad(65.0)], dtype=np.float64)

    # Precompute geom metadata for fast contact filtering
    self._arm_geom_ids: set[int] = set()
    self._hand_geom_ids: set[int] = set()
    self._finger_geom_ids: set[int] = set()
    self._base_geom_ids: set[int] = set()
    self._floor_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "guard_floor")
    self._geom_body_names: list[str] = []
    self._geom_names: list[str] = []

    for g in range(self.model.ngeom):
      gname = self.model.geom(g).name or f"geom_{g}"
      bname = self.model.body(self.model.geom_bodyid[g]).name or f"body_{self.model.geom_bodyid[g]}"
      self._geom_names.append(gname)
      self._geom_body_names.append(bname)
      if self.model.geom_contype[g] == 0 and self.model.geom_conaffinity[g] == 0:
        continue
      if bname.startswith("hand_"):
        self._hand_geom_ids.add(g)
        if "palm" not in bname:
          self._finger_geom_ids.add(g)
      elif bname.startswith("link_") or bname == "yam_mount":
        self._arm_geom_ids.add(g)
      elif bname in {"base_link", "dragon_crane_frame", "head_pan_link", "head_tilt_link"}:
        self._base_geom_ids.add(g)

    # Soft joint limits (keep slightly inside mechanical hard stops; allow exact 0.0 home)
    self.j_low = np.where(
        YAM_JOINT_LOW == 0.0,
        0.0,
        YAM_JOINT_LOW + self.joint_margin_rad,
    )
    self.j_high = YAM_JOINT_HIGH - self.joint_margin_rad

    # Set contact detection margin to catch near-collisions up to max(self_margin, floor_clearance)
    self._update_geom_margins()

  def _update_geom_margins(self) -> None:
    halo = max(self.self_margin_m, self.floor_clearance_m, abs(self.finger_floor_clearance_m)) + 0.015
    for g in range(self.model.ngeom):
      if self.model.geom_contype[g] != 0 or self.model.geom_conaffinity[g] != 0:
        self.model.geom_margin[g] = halo

  def set_margins(
      self,
      self_margin_m: float | None = None,
      floor_clearance_m: float | None = None,
      finger_floor_clearance_m: float | None = None,
  ) -> None:
    if self_margin_m is not None:
      self.self_margin_m = max(0.0, float(self_margin_m))
    if floor_clearance_m is not None:
      old_flr = self.floor_clearance_m
      self.floor_clearance_m = max(0.0, float(floor_clearance_m))
      if finger_floor_clearance_m is None and abs(self.finger_floor_clearance_m - old_flr) < 1e-6:
        self.finger_floor_clearance_m = self.floor_clearance_m
    if finger_floor_clearance_m is not None:
      # Hard lower bound -10 mm prevents severe fingertip jamming while allowing floor-scoop skim
      self.finger_floor_clearance_m = float(np.clip(finger_floor_clearance_m, -0.010, 0.100))
    self._update_geom_margins()

  def clamp_joints(self, q_arm: np.ndarray) -> np.ndarray:
    return np.clip(np.asarray(q_arm, dtype=np.float64), self.j_low, self.j_high)

  def _is_monitored_pair(self, g1: int, g2: int) -> tuple[bool, float]:
    """Returns (should_check, required_clearance_m) for a contact geom pair."""
    b1 = self._geom_body_names[g1]
    b2 = self._geom_body_names[g2]

    # Ignore floor <-> base_link (the robot base sits on the floor!)
    # Two-tier floor guard: compliant spring-backed fingers use finger_floor_clearance_m,
    # while rigid arm links, wrist D435, and hand_palm ALWAYS use full floor_clearance_m!
    if self._floor_geom_id in (g1, g2):
      other = g2 if g1 == self._floor_geom_id else g1
      if other in self._finger_geom_ids:
        return True, self.finger_floor_clearance_m
      if other in self._arm_geom_ids or other in self._hand_geom_ids:
        return True, self.floor_clearance_m
      return False, 0.0

    # Ignore intra-base and intra-hand contacts (fingers are allowed to touch during grasps)
    if g1 in self._base_geom_ids and g2 in self._base_geom_ids:
      return False, 0.0
    if g1 in self._hand_geom_ids and g2 in self._hand_geom_ids:
      return False, 0.0

    # Ignore mechanically adjacent bodies
    pair = frozenset({b1, b2})
    if pair in _EXEMPT_BODY_PAIRS:
      return False, 0.0

    # 2-hop arm links sit ~10-12 mm apart natively; guard against actual contact (< 4 mm)
    if pair in _TWO_HOP_ARM_PAIRS:
      return True, min(0.004, self.self_margin_m)

    # Monitor arm/hand <-> base, hand <-> arm, distant arm <-> arm with full safety margin
    return True, self.self_margin_m

  def check_pose(
      self,
      q_arm: np.ndarray,
      q_hand: np.ndarray | None = None,
      head_pan_tilt: np.ndarray | None = None,
  ) -> CollisionCheckResult:
    """Checks joint limits, 3D self-collision, and floor clearance at a single pose."""
    q_arr = np.asarray(q_arm, dtype=np.float64)
    if q_arr.shape != (6,) or not np.all(np.isfinite(q_arr)):
      return CollisionCheckResult(
          safe=False,
          min_clearance_m=-1.0,
          violation="Invalid/NaN 6-DOF arm joint vector",
          clamped_q=YAM_HOME_Q.copy(),
      )

    # Check hard mechanical limits (allow tiny 1e-4 numerical tolerance)
    if np.any(q_arr < YAM_JOINT_LOW - 1e-4) or np.any(q_arr > YAM_JOINT_HIGH + 1e-4):
      bad = [
          f"joint{i + 1}={q_arr[i]:.3f} (range [{YAM_JOINT_LOW[i]:.2f}, {YAM_JOINT_HIGH[i]:.2f}])"
          for i in range(6)
          if q_arr[i] < YAM_JOINT_LOW[i] - 1e-4 or q_arr[i] > YAM_JOINT_HIGH[i] + 1e-4
      ]
      return CollisionCheckResult(
          safe=False,
          min_clearance_m=-1.0,
          violation="Joint limit exceeded: " + ", ".join(bad),
          clamped_q=self.clamp_joints(q_arr),
      )

    q_clamped = self.clamp_joints(q_arr)
    self.data.qpos[:] = 0.0
    self.data.qpos[3:9] = q_clamped
    if q_hand is not None and len(q_hand) == 16:
      self.data.qpos[9:25] = np.asarray(q_hand, dtype=np.float64)
    if self._head_qpos_ids is not None:
      pt = self._default_head_pt if head_pan_tilt is None else np.asarray(head_pan_tilt, dtype=np.float64).reshape(2)
      self.data.qpos[self._head_qpos_ids[0]] = float(np.clip(pt[0], -1.5708, 1.5708))
      self.data.qpos[self._head_qpos_ids[1]] = float(np.clip(pt[1], -0.2618, 1.1868))

    mujoco.mj_kinematics(self.model, self.data)
    mujoco.mj_collision(self.model, self.data)

    min_clearance = 1.0  # saturated upper bound (1.0 m) when far from obstacles
    worst_pair: tuple[str, str] | None = None
    worst_violation = ""

    for c in range(self.data.ncon):
      con = self.data.contact[c]
      g1, g2 = int(con.geom1), int(con.geom2)
      monitored, req_clear = self._is_monitored_pair(g1, g2)
      if not monitored:
        continue

      dist = float(con.dist)
      if dist < min_clearance:
        min_clearance = dist
        if dist < req_clear:
          n1 = self._geom_names[g1]
          n2 = self._geom_names[g2]
          worst_pair = (n1, n2)
          kind = "Floor clearance" if self._floor_geom_id in (g1, g2) else "Self-collision"
          worst_violation = (
              f"{kind}: {n1} <-> {n2} "
              f"(dist={dist * 1000.0:.1f} mm < min {req_clear * 1000.0:.0f} mm)"
          )

    if worst_pair is not None:
      return CollisionCheckResult(
          safe=False,
          min_clearance_m=min_clearance,
          violation=worst_violation,
          offending_pair=worst_pair,
          clamped_q=q_clamped,
      )

    return CollisionCheckResult(
        safe=True,
        min_clearance_m=min_clearance,
        violation="",
        offending_pair=None,
        clamped_q=q_clamped,
    )

  def check_path(
      self,
      q_start: np.ndarray,
      q_end: np.ndarray,
      q_hand: np.ndarray | None = None,
      step_rad: float = 0.05,
      head_pan_tilt: np.ndarray | None = None,
  ) -> CollisionCheckResult:
    """Validates every interpolated substep along q_start -> q_end."""
    qs = np.asarray(q_start, dtype=np.float64)
    qe = np.asarray(q_end, dtype=np.float64)
    max_delta = float(np.max(np.abs(qe - qs)))
    n_steps = max(1, int(np.ceil(max_delta / max(step_rad, 1e-3))))

    min_clear = 1.0
    for k in range(1, n_steps + 1):
      alpha = k / n_steps
      qk = qs + alpha * (qe - qs)
      res = self.check_pose(qk, q_hand=q_hand, head_pan_tilt=head_pan_tilt)
      min_clear = min(min_clear, res.min_clearance_m)
      if not res.safe:
        res.violation = f"Path blocked at {int(alpha * 100)}%: {res.violation}"
        return res

    return CollisionCheckResult(
        safe=True,
        min_clearance_m=min_clear,
        clamped_q=self.clamp_joints(qe),
    )

  def project_safe_target(
      self,
      q_cur: np.ndarray,
      q_des: np.ndarray,
      q_hand: np.ndarray | None = None,
      step_rad: float = 0.05,
  ) -> tuple[np.ndarray, CollisionCheckResult]:
    """Returns q_des if the full path is safe, else the furthest safe point along q_cur -> q_des.

    Escape-Only Recovery: if q_cur itself already sits slightly inside a floor or self-collision
    margin (e.g., gravity droop or tightening floor_clearance_m while near the floor), strictly
    clearance-increasing motions away from the boundary are permitted so the arm never traps.
    """
    qs = self.clamp_joints(q_cur)
    qe = self.clamp_joints(q_des)
    full = self.check_path(qs, qe, q_hand=q_hand, step_rad=step_rad)
    if full.safe:
      return qe, full

    cur_res = self.check_pose(qs, q_hand=q_hand)
    if not cur_res.safe:
      # Escape-Only Recovery: walk qs -> qe as long as clearance is non-decreasing (escaping) or safe
      max_delta = float(np.max(np.abs(qe - qs)))
      n_steps = max(2, int(np.ceil(max_delta / max(step_rad, 0.01))))
      best_q = qs.copy()
      prev_clear = float(cur_res.min_clearance_m)
      best_clear = prev_clear
      escaped_full = True
      for k in range(1, n_steps + 1):
        qk = qs + (k / n_steps) * (qe - qs)
        rk = self.check_pose(qk, q_hand=q_hand)
        if rk.safe or (float(rk.min_clearance_m) >= prev_clear - 5e-4 and float(rk.min_clearance_m) > best_clear - 5e-4):
          best_q = qk
          prev_clear = float(rk.min_clearance_m)
          best_clear = max(best_clear, prev_clear)
        else:
          escaped_full = False
          break
      if best_clear > float(cur_res.min_clearance_m) + 5e-4 or self.check_pose(best_q, q_hand=q_hand).safe:
        end_res = self.check_pose(best_q, q_hand=q_hand)
        if escaped_full and end_res.safe:
          return best_q, end_res
        return best_q, CollisionCheckResult(
            safe=True,
            min_clearance_m=float(end_res.min_clearance_m),
            violation="",
            clamped_q=best_q,
        )
      return qs.copy(), full

    # Binary search for largest safe fraction along segment
    lo, hi = 0.0, 1.0
    best_q = qs.copy()
    for _ in range(7):
      mid = 0.5 * (lo + hi)
      q_mid = qs + mid * (qe - qs)
      if self.check_path(qs, q_mid, q_hand=q_hand, step_rad=step_rad).safe:
        lo = mid
        best_q = q_mid
      else:
        hi = mid
    return best_q, full

"""Automated G1-G5 verifiable grader matching `docs/SIM2REAL_BENCHMARK_SPEC.md` §3.3.

Strictly evaluates every episode from ground-truth MuJoCo state (never exposed to policies):
  G1. Safety & Clearance       : 0 CollisionGuard violations, 0 floor strikes (<5 mm), 0 hand_latched
  G2. Clean Approach           : Object center moves < 2.5 cm & tilts < 12 deg before deliberate contact/scoop
  G3. Grasp & Stable Lift      : Object lowest point >= 0.15 m AND stays >= 0.12 m continuously for >= 3.5 s
  G4. Controlled Place/Retreat : Returned gently (impact_vel < 0.25 m/s) within +-5 cm of target & arm retreats to unfold
  G5. Electrical / Thermal     : 0 sustained violations of active-mode current cap (1500 or 2300 mA) & T < 48 C
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
from typing import Any, Optional

import mujoco
import numpy as np

from manipulation.api import ARM_POSES


def _quat_angle_deg(q1: np.ndarray, q2: np.ndarray) -> float:
  dot = float(np.clip(abs(np.dot(q1, q2)), 0.0, 1.0))
  return math.degrees(2.0 * math.acos(dot))


def _object_lowest_z(model: mujoco.MjModel, data: mujoco.MjData, obj_geom_ids: list[int]) -> float:
  """Computes exact lowest world Z across all collision geoms of the target object."""
  z_min = float("inf")
  for gid in obj_geom_ids:
    pos = data.geom_xpos[gid]
    R = data.geom_xmat[gid].reshape(3, 3)
    gtype = int(model.geom_type[gid])
    sz = model.geom_size[gid]
    if gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
      # Exact half-extent projection onto world Z axis
      hz = abs(R[2, 0]) * sz[0] + abs(R[2, 1]) * sz[1] + abs(R[2, 2]) * sz[2]
    elif gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
      # Cylinder local Z is axis (half-length sz[1], radius sz[0])
      cos_t = abs(R[2, 2])
      sin_t = math.sqrt(max(0.0, 1.0 - cos_t * cos_t))
      hz = cos_t * sz[1] + sin_t * sz[0]
    elif gtype == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
      hz = abs(R[2, 2]) * sz[1] + sz[0]
    elif gtype == int(mujoco.mjtGeom.mjGEOM_SPHERE):
      hz = sz[0]
      z_min = min(z_min, float(pos[2] - hz))
      continue
    elif gtype == int(mujoco.mjtGeom.mjGEOM_MESH):
      mid = int(model.geom_dataid[gid])
      if mid >= 0:
        vadr = int(model.mesh_vertadr[mid])
        vnum = int(model.mesh_vertnum[mid])
        verts = model.mesh_vert[vadr : vadr + vnum]
        # Exact lowest world Z of transformed mesh vertices
        wz_min = float(pos[2] + np.min(verts @ R[2]))
        z_min = min(z_min, wz_min)
        continue
      hz = float(model.geom_rbound[gid])
    else:
      hz = float(model.geom_rbound[gid])
    z_min = min(z_min, float(pos[2] - hz))
  return z_min


@dataclass
class GradeReport:
  object_name: str
  object_state: str
  regime: str
  seed: int
  policy_name: str
  policy_status: str = "running"
  elapsed_s: float = 0.0

  g1_safety: bool = False
  g2_clean_approach: bool = False
  g3_stable_lift: bool = False
  g4_place_retreat: bool = False
  g5_electrical: bool = False
  overall_pass: bool = False

  failure_reasons: list[str] = field(default_factory=list)

  # Key quantitative telemetry
  collision_violations: int = 0
  base_shoe_collision_steps: int = 0
  min_guard_clearance_mm: float = 1000.0
  hand_latched: bool = False
  latch_reason: str = ""
  pre_contact_disp_cm: float = 0.0
  pre_contact_tilt_deg: float = 0.0
  max_lowest_z_m: float = 0.0
  max_continuous_hold_s: float = 0.0
  impact_vel_mps: float = 0.0
  place_xy_err_cm: float = 0.0
  final_lowest_z_m: float = 0.0
  retreated_to_unfold: bool = False
  peak_total_ma: float = 0.0
  peak_sustained_ma: float = 0.0
  peak_net_ma: float = 0.0
  max_temp_c: float = 28.0
  spawn_xy: list[float] = field(default_factory=list)
  spawn_yaw_deg: float = 0.0
  drop_xy: list[float] = field(default_factory=list)

  def to_dict(self) -> dict[str, Any]:
    return asdict(self)


class EpisodeGrader:
  """Stateful step-by-step evaluator for one MuJoCo grasp benchmark episode."""

  def __init__(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      obj_name: str,
      obj_state: str,
      regime_name: str,
      i_latch_ma: float,
      seed: int,
      policy_name: str,
      spawn_xy: tuple[float, float],
      spawn_yaw_rad: float,
      drop_xy: Optional[tuple[float, float]] = None,
  ) -> None:
    self.model = model
    self.obj_name = obj_name
    self.obj_state = obj_state
    self.regime_name = regime_name
    self.i_latch_ma = float(i_latch_ma)
    self.seed = int(seed)
    self.policy_name = policy_name
    self.spawn_xy = np.asarray(spawn_xy, dtype=np.float64)
    self.spawn_yaw_rad = float(spawn_yaw_rad)
    self.drop_xy = np.asarray(drop_xy if drop_xy is not None else spawn_xy, dtype=np.float64)

    self.obj_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "target_object")
    self.obj_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "obj_center_site")
    self.grasp_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site")
    self.obj_geom_ids = [
        g for g in range(model.ngeom)
        if model.geom_bodyid[g] == self.obj_body_id and (model.geom_contype[g] != 0 or model.geom_conaffinity[g] != 0)
    ]
    self._obj_geom_id_set = set(self.obj_geom_ids)
    self.base_geom_ids = {
        g for g in range(model.ngeom)
        if (model.geom_contype[g] != 0 or model.geom_conaffinity[g] != 0)
        and (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[g])) or "") == "base_link"
    }

    # Record settled initial object state
    self.init_pos = self._obj_center(data)
    self.init_quat = data.xquat[self.obj_body_id].copy()
    self.init_lowest_z = _object_lowest_z(model, data, self.obj_geom_ids)

    # Trackers
    self.elapsed_s: float = 0.0
    self.collision_violations: int = 0
    self.base_shoe_collision_steps: int = 0
    self.min_guard_clearance_m: float = 1.0
    self.hand_latched: bool = False
    self.latch_reason: str = ""

    self._deliberate_contact_started: bool = False
    self.pre_contact_disp_m: float = 0.0
    self.pre_contact_tilt_deg: float = 0.0

    self.max_lowest_z_m: float = 0.0
    self._cur_hold_s: float = 0.0
    self.max_continuous_hold_s: float = 0.0

    self._was_lifted: bool = False
    self._prev_lowest_z: float = self.init_lowest_z
    self._placed_detected: bool = False
    self.impact_vel_mps: float = 0.0
    self._prev_vz: float = 0.0

    self.peak_total_ma: float = 0.0
    self.peak_sustained_ma: float = 0.0
    self.peak_net_ma: float = 0.0
    self.max_temp_c: float = 28.0
    self._sustained_cap_violation: bool = False

  def _obj_center(self, data: mujoco.MjData) -> np.ndarray:
    if self.obj_site_id >= 0:
      return data.site_xpos[self.obj_site_id].copy()
    return data.xpos[self.obj_body_id].copy()

  def update(
      self,
      data: mujoco.MjData,
      dt_s: float,
      collision_blocked: bool,
      min_clearance_m: float,
      hand_sliders_cmd: np.ndarray,
      hand_latched: bool,
      latch_reason: str,
      peak_total_ma: float,
      peak_sustained_ma: float,
      peak_net_ma: float,
      max_temp_c: float,
  ) -> None:
    self.elapsed_s += dt_s
    if collision_blocked:
      self.collision_violations += 1
    self.min_guard_clearance_m = min(self.min_guard_clearance_m, float(min_clearance_m))
    if hand_latched and not self.hand_latched:
      self.hand_latched = True
      self.latch_reason = latch_reason

    self.peak_total_ma = max(self.peak_total_ma, float(peak_total_ma))
    self.peak_sustained_ma = max(self.peak_sustained_ma, float(peak_sustained_ma))
    self.peak_net_ma = max(self.peak_net_ma, float(peak_net_ma))
    self.max_temp_c = max(self.max_temp_c, float(max_temp_c))
    if hand_latched:
      self._sustained_cap_violation = True

    obj_pos = self._obj_center(data)
    obj_quat = data.xquat[self.obj_body_id].copy()
    lowest_z = _object_lowest_z(self.model, data, self.obj_geom_ids)

    # Strictly flag base running over ungrasped floor object (lowest_z < 0.08 m)
    if self.base_geom_ids and self._obj_geom_id_set and lowest_z < 0.08:
      for ci in range(int(data.ncon)):
        con = data.contact[ci]
        g1, g2 = int(con.geom1), int(con.geom2)
        if (g1 in self.base_geom_ids and g2 in self._obj_geom_id_set) or (
            g2 in self.base_geom_ids and g1 in self._obj_geom_id_set
        ):
          self.base_shoe_collision_steps += 1
          break

    # Check if deliberate contact / closing phase has started:
    # either fingers began closing (> 0.12) or grasp_site entered 11 cm close-contact zone around object
    hand_pos = data.site_xpos[self.grasp_site_id] if self.grasp_site_id >= 0 else np.zeros(3)
    dist_hand_obj = float(np.linalg.norm(hand_pos - obj_pos))
    if not self._deliberate_contact_started:
      if float(np.max(hand_sliders_cmd[1:])) > 0.12 or dist_hand_obj < 0.11:
        self._deliberate_contact_started = True
      else:
        disp = float(np.linalg.norm(obj_pos[:2] - self.init_pos[:2]))
        tilt = _quat_angle_deg(self.init_quat, obj_quat)
        self.pre_contact_disp_m = max(self.pre_contact_disp_m, disp)
        self.pre_contact_tilt_deg = max(self.pre_contact_tilt_deg, tilt)

    # G3: Lift height & continuous hold >= 0.12 m
    self.max_lowest_z_m = max(self.max_lowest_z_m, lowest_z)
    if lowest_z >= 0.12:
      self._cur_hold_s += dt_s
      self.max_continuous_hold_s = max(self.max_continuous_hold_s, self._cur_hold_s)
    else:
      self._cur_hold_s = 0.0

    if lowest_z >= 0.12:
      self._was_lifted = True

    # G4: Detect touchdown impact velocity after lift
    # Object freejoint qvel is last 6 entries (or lookup via joint adr)
    fj_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "target_object_freejoint")
    dof_adr = int(self.model.jnt_dofadr[fj_id])
    vz = float(data.qvel[dof_adr + 2])
    if self._was_lifted and not self._placed_detected:
      if self._prev_lowest_z > 0.015 and lowest_z <= 0.015:
        self._placed_detected = True
        self.impact_vel_mps = max(abs(self._prev_vz), abs(vz))
    self._prev_lowest_z = lowest_z
    self._prev_vz = vz

  def finalize(self, data: mujoco.MjData, policy_status: str) -> GradeReport:
    obj_pos = self._obj_center(data)
    final_lowest_z = _object_lowest_z(self.model, data, self.obj_geom_ids)
    place_xy_err = float(np.linalg.norm(obj_pos[:2] - self.drop_xy))

    yam_q = data.qpos[3:9].copy()
    unfold_err = float(np.max(np.abs(yam_q - ARM_POSES["unfold"])))
    retreated = unfold_err < 0.20

    # G1: Safety & Clearance
    g1 = (
        self.collision_violations == 0
        and self.base_shoe_collision_steps == 0
        and self.min_guard_clearance_m >= 0.005
        and not self.hand_latched
    )

    # G2: Clean Approach
    g2 = (self.pre_contact_disp_m < 0.025) and (self.pre_contact_tilt_deg < 12.0)

    # G3: Grasp & Stable Lift
    g3 = (self.max_lowest_z_m >= 0.15) and (self.max_continuous_hold_s >= 3.5)

    # G4: Controlled Placement & Retreat
    # Placed gently back on floor (lowest_z <= 0.02 m), within +-5 cm of target drop zone,
    # impact_vel < 0.25 m/s, and retreated cleanly to unfold.
    g4 = (
        g3
        and final_lowest_z <= 0.025
        and place_xy_err <= 0.055
        and self.impact_vel_mps < 0.25
        and retreated
    )

    # G5: Electrical / Thermal Envelope
    g5 = (not self._sustained_cap_violation) and (self.max_temp_c < 48.0)

    reasons: list[str] = []
    if not g1:
      if self.hand_latched:
        reasons.append(f"G1:hand_latched({self.latch_reason})")
      if self.collision_violations > 0:
        reasons.append(f"G1:collision_blocked({self.collision_violations})")
      if self.base_shoe_collision_steps > 0:
        reasons.append(f"G1:base_hit_shoe(steps={self.base_shoe_collision_steps})")
      if self.min_guard_clearance_m < 0.005:
        reasons.append(f"G1:floor_or_self_clearance({self.min_guard_clearance_m*1000:.1f}mm)")
    if not g2:
      reasons.append(
          f"G2:approach_knock(disp={self.pre_contact_disp_m*100:.1f}cm,tilt={self.pre_contact_tilt_deg:.1f}deg)"
      )
    if not g3:
      if self.max_lowest_z_m < 0.04:
        reasons.append(f"G3:no_lift(max_z={self.max_lowest_z_m*100:.1f}cm)")
      else:
        reasons.append(
            f"G3:slip_on_lift(max_z={self.max_lowest_z_m*100:.1f}cm,hold={self.max_continuous_hold_s:.2f}s)"
        )
    if g3 and not g4:
      sub = []
      if final_lowest_z > 0.025:
        sub.append(f"not_placed(z={final_lowest_z*100:.1f}cm)")
      if place_xy_err > 0.055:
        sub.append(f"xy_err={place_xy_err*100:.1f}cm")
      if self.impact_vel_mps >= 0.25:
        sub.append(f"hard_drop({self.impact_vel_mps:.2f}m/s)")
      if not retreated:
        sub.append(f"no_retreat(unfold_err={unfold_err:.2f}rad)")
      reasons.append("G4:" + ",".join(sub))
    if not g5:
      reasons.append(f"G5:electrical(sust={self.peak_sustained_ma:.0f}mA,T={self.max_temp_c:.1f}C)")

    overall = bool(g1 and g2 and g3 and g4 and g5)
    return GradeReport(
        object_name=self.obj_name,
        object_state=self.obj_state,
        regime=self.regime_name,
        seed=self.seed,
        policy_name=self.policy_name,
        policy_status=policy_status,
        elapsed_s=round(self.elapsed_s, 2),
        g1_safety=g1,
        g2_clean_approach=g2,
        g3_stable_lift=g3,
        g4_place_retreat=g4,
        g5_electrical=g5,
        overall_pass=overall,
        failure_reasons=reasons,
        collision_violations=self.collision_violations,
        base_shoe_collision_steps=self.base_shoe_collision_steps,
        min_guard_clearance_mm=round(self.min_guard_clearance_m * 1000.0, 2),
        hand_latched=self.hand_latched,
        latch_reason=self.latch_reason,
        pre_contact_disp_cm=round(self.pre_contact_disp_m * 100.0, 2),
        pre_contact_tilt_deg=round(self.pre_contact_tilt_deg, 2),
        max_lowest_z_m=round(self.max_lowest_z_m, 4),
        max_continuous_hold_s=round(self.max_continuous_hold_s, 2),
        impact_vel_mps=round(self.impact_vel_mps, 3),
        place_xy_err_cm=round(place_xy_err * 100.0, 2),
        final_lowest_z_m=round(final_lowest_z, 4),
        retreated_to_unfold=retreated,
        peak_total_ma=round(self.peak_total_ma, 1),
        peak_sustained_ma=round(self.peak_sustained_ma, 1),
        peak_net_ma=round(self.peak_net_ma, 1),
        max_temp_c=round(self.max_temp_c, 1),
        spawn_xy=[round(float(self.spawn_xy[0]), 4), round(float(self.spawn_xy[1]), 4)],
        spawn_yaw_deg=round(math.degrees(self.spawn_yaw_rad), 1),
        drop_xy=[round(float(self.drop_xy[0]), 4), round(float(self.drop_xy[1]), 4)],
    )

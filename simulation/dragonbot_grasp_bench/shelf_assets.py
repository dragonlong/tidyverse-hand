"""Realistic Multi-Layer (3-Tier) Wooden Shoe Rack Asset & Pair-Alignment Grader for DragonBot V0.3.

Builds a physically accurate 3-layer shoe rack inside stationary DragonBot V0.3's verified
YAM arm workspace (front-left, open front facing -Y at y=+0.36 m, leaving the entire front
floor sweet spot x in [0.54, 0.70] m, y in [-0.14, +0.14] m 100% unobstructed!):
  - Layer 1 (z = 0.14 m): holds an existing tidy pair of sneakers
  - Layer 2 (z = 0.38 m): holds a movable matching partner shoe (`partner_shoe`) with an open
                          adjacent slot (~13.5 cm side-by-side) for the grasped floor shoe
  - Layer 3 (z = 0.72 m): upper shelf tier (32 cm clear bay above Layer 2) with storage box

Also provides `ShelfPairGrader` & `ShelfPairReport` grading full pick-from-floor ->
lift -> visually localize shelf partner -> align & place neatly on Layer 2 -> retreat!
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
from typing import Any, Optional

import mujoco
import numpy as np

from manipulation.api import ARM_POSES
from simulation.dragonbot_grasp_bench.assets import (
    _add_col_geom,
    _add_vis_geom,
    _euler_zyx_to_quat_wxyz,
    add_benchmark_object_to_spec,
    get_object_spec,
)
from simulation.dragonbot_grasp_bench.grader import _object_lowest_z, _quat_angle_deg

# Multi-layer shoe rack coordinates in base_link (verified IK pe=0.0mm, re=0.0deg on V0.3!)
SHELF_CENTER_X = 0.43
SHELF_CENTER_Y = 0.50
SHELF_HALF_X = 0.28     # spans x in [0.15, 0.71] m
SHELF_HALF_Y = 0.14     # open front lip at y = +0.36 m, back at y = +0.64 m
SHELF_THICKNESS = 0.018
SHELF_TIER1_Z = 0.14
SHELF_TIER2_Z = 0.38    # primary target arrangement tier
SHELF_TIER3_Z = 0.72    # top layer (32 cm clear headroom above Layer 2)

DEFAULT_PARTNER_XY = (0.34, 0.49)
DEFAULT_PARTNER_YAW_RAD = 0.5 * math.pi  # +90 deg: toe pointing +Y into shelf
DEFAULT_SLOT_OFFSET_X = 0.135            # +13.5 cm side-by-side partner spacing


def add_multi_layer_shoe_shelf_to_spec(
    scene_spec: mujoco.MjSpec,
    partner_shoe_name: str = "shoe_280g",
    partner_xy: tuple[float, float] = DEFAULT_PARTNER_XY,
    partner_yaw_rad: float = DEFAULT_PARTNER_YAW_RAD,
    add_decor_shoes: bool = True,
) -> dict[str, Any]:
  """Adds a 3-layer wooden shoe rack + movable `partner_shoe` on Layer 2 to `scene_spec`."""
  wood_rgba = [0.73, 0.55, 0.37, 1.0]
  frame_rgba = [0.16, 0.18, 0.21, 1.0]
  col_wood_rgba = [0.65, 0.50, 0.32, 0.35]
  col_frame_rgba = [0.22, 0.24, 0.28, 0.35]
  fric_wood = [0.68, 0.012, 0.001]

  rack = scene_spec.worldbody.add_body()
  rack.name = "shoe_shelf_rack"
  rack.pos = [0.0, 0.0, 0.0]

  # 3 Horizontal Wooden Planks (Layer 1, Layer 2, and stepped Layer 3 for clear overhead visibility)
  for tier_idx, z_top in enumerate((SHELF_TIER1_Z, SHELF_TIER2_Z, SHELF_TIER3_Z), start=1):
    z_mid = z_top - 0.5 * SHELF_THICKNESS
    if tier_idx == 3:
      # Stepped top tier (y in [0.48, 0.64]) keeps Layer 2 shoes 100% visible to overhead head_cam!
      t3_hy = 0.08
      pos = [SHELF_CENTER_X, SHELF_CENTER_Y + SHELF_HALF_Y - t3_hy, z_mid]
      sz = [SHELF_HALF_X, t3_hy, 0.5 * SHELF_THICKNESS]
    else:
      pos = [SHELF_CENTER_X, SHELF_CENTER_Y, z_mid]
      sz = [SHELF_HALF_X, SHELF_HALF_Y, 0.5 * SHELF_THICKNESS]
    _add_vis_geom(rack, f"shelf_tier{tier_idx}_vis", mujoco.mjtGeom.mjGEOM_BOX, pos, sz, wood_rgba)
    _add_col_geom(
        rack, f"shelf_tier{tier_idx}_col", mujoco.mjtGeom.mjGEOM_BOX,
        pos, sz, mass=2.5, friction=fric_wood, rgba=col_wood_rgba,
    )

  # 4 Vertical Aluminum Corner Posts (front posts stop at Layer 2; back posts rise to Layer 3!)
  post_coords = [
      ("fl", SHELF_CENTER_X - SHELF_HALF_X + 0.012, SHELF_CENTER_Y - SHELF_HALF_Y + 0.012, SHELF_TIER2_Z + 0.01),
      ("fr", SHELF_CENTER_X + SHELF_HALF_X - 0.012, SHELF_CENTER_Y - SHELF_HALF_Y + 0.012, SHELF_TIER2_Z + 0.01),
      ("bl", SHELF_CENTER_X - SHELF_HALF_X + 0.012, SHELF_CENTER_Y + SHELF_HALF_Y - 0.012, SHELF_TIER3_Z + 0.01),
      ("br", SHELF_CENTER_X + SHELF_HALF_X - 0.012, SHELF_CENTER_Y + SHELF_HALF_Y - 0.012, SHELF_TIER3_Z + 0.01),
  ]
  for pname, px, py, ph in post_coords:
    pos = [px, py, 0.5 * ph]
    sz = [0.010, 0.010, 0.5 * ph]
    _add_vis_geom(rack, f"shelf_post_{pname}_vis", mujoco.mjtGeom.mjGEOM_BOX, pos, sz, frame_rgba)
    _add_col_geom(
        rack, f"shelf_post_{pname}_col", mujoco.mjtGeom.mjGEOM_BOX,
        pos, sz, mass=0.4, friction=fric_wood, rgba=col_frame_rgba,
    )

  # Back guardrail strip on Layer 2 so shoes don't slide off the back edge
  back_pos = [SHELF_CENTER_X, SHELF_CENTER_Y + SHELF_HALF_Y - 0.008, SHELF_TIER2_Z + 0.022]
  back_sz = [SHELF_HALF_X - 0.02, 0.008, 0.022]
  _add_vis_geom(rack, "shelf_tier2_backstop_vis", mujoco.mjtGeom.mjGEOM_BOX, back_pos, back_sz, frame_rgba)
  _add_col_geom(
      rack, "shelf_tier2_backstop_col", mujoco.mjtGeom.mjGEOM_BOX,
      back_pos, back_sz, mass=0.3, friction=fric_wood, rgba=col_frame_rgba,
  )

  # Existing tidy decorative shoes on Layer 1 & storage box on Layer 3 (static visual+col on rack)
  if add_decor_shoes:
    # Layer 1 existing pair (blue-gray tidy sneakers at x=0.29 & x=0.42, y=0.50, z=0.14)
    for k, sx in enumerate((0.28, 0.41)):
      q_s = _euler_zyx_to_quat_wxyz(0.0, 0.0, 0.5 * math.pi).tolist()
      _add_vis_geom(
          rack, f"shelf_l1_sole_{k}_vis", mujoco.mjtGeom.mjGEOM_BOX,
          [sx, 0.50, SHELF_TIER1_Z + 0.012], [0.044, 0.120, 0.012], [0.92, 0.92, 0.90, 1.0],
      )
      _add_vis_geom(
          rack, f"shelf_l1_upper_{k}_vis", mujoco.mjtGeom.mjGEOM_BOX,
          [sx, 0.51, SHELF_TIER1_Z + 0.046], [0.040, 0.095, 0.028], [0.22, 0.34, 0.52, 1.0],
      )
      _add_col_geom(
          rack, f"shelf_l1_shoe_{k}_col", mujoco.mjtGeom.mjGEOM_BOX,
          [sx, 0.50, SHELF_TIER1_Z + 0.038], [0.044, 0.120, 0.038], 0.3, fric_wood, [0.2, 0.5, 0.8, 0.35],
      )
    # Layer 3 storage box on far-left corner (fits cleanly on stepped top tier y in [0.48, 0.64])
    _add_vis_geom(
        rack, "shelf_l3_box_vis", mujoco.mjtGeom.mjGEOM_BOX,
        [0.27, 0.56, SHELF_TIER3_Z + 0.055], [0.075, 0.070, 0.055], [0.80, 0.74, 0.64, 1.0],
    )

  # Movable matching partner shoe resting upright on Layer 2 (`partner_shoe` body)
  add_benchmark_object_to_spec(
      scene_spec,
      obj_name=partner_shoe_name,
      state="upright",
      xy=partner_xy,
      yaw_rad=partner_yaw_rad,
      body_name="partner_shoe",
      name_prefix="partner_",
  )
  # Elevate partner_shoe body spawn Z onto Layer 2 plank surface (z = SHELF_TIER2_Z + 0.002)
  for b in scene_spec.worldbody.bodies:
    if b.name == "partner_shoe":
      b.pos = [float(partner_xy[0]), float(partner_xy[1]), float(SHELF_TIER2_Z + 0.002)]
      break

  expected_slot_xy = (float(partner_xy[0] + DEFAULT_SLOT_OFFSET_X), float(partner_xy[1]))
  return {
      "shelf_tier1_z": SHELF_TIER1_Z,
      "shelf_tier2_z": SHELF_TIER2_Z,
      "shelf_tier3_z": SHELF_TIER3_Z,
      "shelf_front_y": SHELF_CENTER_Y - SHELF_HALF_Y,
      "partner_xy": list(partner_xy),
      "partner_yaw_rad": float(partner_yaw_rad),
      "expected_slot_xy": list(expected_slot_xy),
  }


def _body_yaw_rad(data: mujoco.MjData, body_id: int) -> float:
  """Extracts world-Z yaw angle of body's local +X axis (heel->toe for benchmark shoes)."""
  R = data.xmat[body_id].reshape(3, 3)
  return math.atan2(float(R[1, 0]), float(R[0, 0]))


def _body_upright_tilt_deg(data: mujoco.MjData, body_id: int) -> float:
  """Angle (deg) between body local +Z axis and world +Z."""
  R = data.xmat[body_id].reshape(3, 3)
  cos_t = float(np.clip(R[2, 2], -1.0, 1.0))
  return math.degrees(math.acos(cos_t))


@dataclass
class ShelfPairReport:
  """Automated verifiable grading report for floor-to-multi-layer-shelf shoe pair arrangement."""

  object_name: str
  object_state: str
  regime: str
  seed: int
  policy_name: str
  head_mode: str = "active"
  policy_status: str = "running"
  elapsed_s: float = 0.0

  g1_safety: bool = False
  g2_clean_approach: bool = False
  g3_grasp_lift: bool = False
  g4_shelf_pair_align: bool = False
  g5_electrical: bool = False
  overall_pass: bool = False
  failure_reasons: list[str] = field(default_factory=list)

  # Key quantitative telemetry
  collision_violations: int = 0
  rack_collision_steps: int = 0
  base_shoe_collision_steps: int = 0
  rack_collision_geoms: list[str] = field(default_factory=list)
  max_rack_penetration_mm: float = 0.0
  min_guard_clearance_mm: float = 1000.0
  hand_latched: bool = False
  partner_disp_cm: float = 0.0
  max_lowest_z_m: float = 0.0
  final_lowest_z_m: float = 0.0
  final_upright_tilt_deg: float = 0.0
  pair_lateral_dx_cm: float = 0.0
  pair_depth_dy_cm: float = 0.0
  pair_yaw_err_deg: float = 0.0       # parallel error mod 180 deg
  pair_toe_align_deg: float = 0.0     # exact heel->toe direction error mod 360 deg
  retreated_to_unfold: bool = False
  peak_sustained_ma: float = 0.0
  max_temp_c: float = 28.0

  def to_dict(self) -> dict[str, Any]:
    return asdict(self)


class ShelfPairGrader:
  """Stateful step-by-step grader for multi-layer shelf shoe-pair arrangement."""

  def __init__(
      self,
      model: mujoco.MjModel,
      data: mujoco.MjData,
      obj_name: str,
      obj_state: str,
      regime_name: str,
      seed: int,
      policy_name: str,
      head_mode: str = "active",
      target_shelf_z: float = SHELF_TIER2_Z,
      target_tier: int = 2,
  ) -> None:
    self.model = model
    self.obj_name = obj_name
    self.obj_state = obj_state
    self.regime_name = regime_name
    self.seed = int(seed)
    self.policy_name = policy_name
    self.head_mode = head_mode
    self.target_shelf_z = float(target_shelf_z)
    self.target_tier = int(target_tier)

    self.obj_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "target_object")
    self.obj_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "obj_center_site")
    self.partner_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "partner_shoe")
    self.partner_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "partner_obj_center_site")
    self.grasp_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site")

    self.obj_geom_ids = [
        g for g in range(model.ngeom)
        if model.geom_bodyid[g] == self.obj_body_id and (model.geom_contype[g] != 0 or model.geom_conaffinity[g] != 0)
    ]

    # Identify shelf rack collision geoms vs ALL robot collision geoms (base/crane/head/arm/hand)
    # for honest physical rack-contact grading!
    self.rack_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "shoe_shelf_rack")
    self.rack_geom_ids = set(
        g for g in range(model.ngeom)
        if model.geom_bodyid[g] == self.rack_body_id
        and (model.geom_contype[g] != 0 or model.geom_conaffinity[g] != 0)
    ) if self.rack_body_id >= 0 else set()
    self._obj_geom_id_set = set(self.obj_geom_ids)
    self.robot_arm_geom_ids = set()
    self.base_geom_ids = set()
    for g in range(model.ngeom):
      if model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0:
        continue
      bid = int(model.geom_bodyid[g])
      if bid in (0, self.rack_body_id, self.obj_body_id, self.partner_body_id):
        continue
      bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or ""
      if bname.startswith("shelf_decor") or bname.startswith("distractor"):
        continue
      self.robot_arm_geom_ids.add(g)
      if bname == "base_link":
        self.base_geom_ids.add(g)

    self.init_pos = self._site_or_body_pos(data, self.obj_site_id, self.obj_body_id)
    self.init_quat = data.xquat[self.obj_body_id].copy()
    self.partner_init_pos = self._site_or_body_pos(data, self.partner_site_id, self.partner_body_id)
    self.partner_init_yaw = _body_yaw_rad(data, self.partner_body_id)

    self.elapsed_s = 0.0
    self.collision_violations = 0
    self.rack_collision_steps = 0
    self.base_shoe_collision_steps = 0
    self.rack_collision_geoms: set[str] = set()
    self.max_rack_penetration_mm = 0.0
    self.min_guard_clearance_m = 1.0
    self.hand_latched = False
    self.latch_reason = ""
    self._deliberate_contact_started = False
    self.pre_contact_disp_m = 0.0
    self.pre_contact_tilt_deg = 0.0
    self.max_lowest_z_m = 0.0
    self.peak_sustained_ma = 0.0
    self.max_temp_c = 28.0

  @staticmethod
  def _site_or_body_pos(data: mujoco.MjData, site_id: int, body_id: int) -> np.ndarray:
    if site_id >= 0:
      return data.site_xpos[site_id].copy()
    return data.xpos[body_id].copy()

  def update(
      self,
      data: mujoco.MjData,
      dt_s: float,
      collision_blocked: bool,
      min_clearance_m: float,
      hand_sliders_cmd: np.ndarray,
      hand_latched: bool,
      latch_reason: str,
      peak_sustained_ma: float,
      max_temp_c: float,
  ) -> None:
    self.elapsed_s += dt_s
    if collision_blocked:
      self.collision_violations += 1
    self.min_guard_clearance_m = min(self.min_guard_clearance_m, float(min_clearance_m))
    if hand_latched and not self.hand_latched:
      self.hand_latched = True
      self.latch_reason = latch_reason
    self.peak_sustained_ma = max(self.peak_sustained_ma, float(peak_sustained_ma))
    self.max_temp_c = max(self.max_temp_c, float(max_temp_c))

    # Inspect live MuJoCo contacts between robot arm/hand and shelf rack geoms!
    # Any contact with upper/lower tiers, posts, or braces (or hard >3 mm press on target tier) is a real collision.
    if self.rack_geom_ids and self.robot_arm_geom_ids:
      step_hit = False
      for ci in range(int(data.ncon)):
        con = data.contact[ci]
        g1, g2 = int(con.geom1), int(con.geom2)
        if g1 in self.robot_arm_geom_ids and g2 in self.rack_geom_ids:
          rg, rk = g1, g2
        elif g2 in self.robot_arm_geom_ids and g1 in self.rack_geom_ids:
          rg, rk = g2, g1
        else:
          continue
        rname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, rg) or f"g{rg}"
        kname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, rk) or f"g{rk}"
        pen_mm = max(0.0, -float(con.dist) * 1000.0)
        # Allow ultra-light (< 1.5 mm) fingertip brush against target tier support deck during release,
        # but strictly flag ANY contact with base/crane/head, non-target tiers, posts, braces, or > 1.5 mm press!
        tier_tok = f"tier_{self.target_tier}_support"
        synth_tok = f"tier{self.target_tier}_col"
        is_target_deck = (
            (tier_tok in kname or synth_tok in kname)
            and ("tip" in rname or "dist" in rname)
            and (rg not in self.base_geom_ids)
        )
        if (not is_target_deck) or pen_mm > 1.5:
          step_hit = True
          self.max_rack_penetration_mm = max(self.max_rack_penetration_mm, pen_mm)
          if len(self.rack_collision_geoms) < 12:
            self.rack_collision_geoms.add(f"{rname}<->{kname}")
      if step_hit:
        self.rack_collision_steps += 1

    obj_pos = self._site_or_body_pos(data, self.obj_site_id, self.obj_body_id)
    obj_quat = data.xquat[self.obj_body_id].copy()
    lowest_z = _object_lowest_z(self.model, data, self.obj_geom_ids)
    self.max_lowest_z_m = max(self.max_lowest_z_m, lowest_z)

    # Strictly flag base running over ungrasped floor shoe (lowest_z < 0.08 m)
    if self.base_geom_ids and self._obj_geom_id_set and lowest_z < 0.08:
      for ci in range(int(data.ncon)):
        con = data.contact[ci]
        g1, g2 = int(con.geom1), int(con.geom2)
        if (g1 in self.base_geom_ids and g2 in self._obj_geom_id_set) or (
            g2 in self.base_geom_ids and g1 in self._obj_geom_id_set
        ):
          self.base_shoe_collision_steps += 1
          break

    hand_pos = data.site_xpos[self.grasp_site_id] if self.grasp_site_id >= 0 else np.zeros(3)
    if not self._deliberate_contact_started:
      if float(np.max(hand_sliders_cmd[1:])) > 0.12 or float(np.linalg.norm(hand_pos - obj_pos)) < 0.11:
        self._deliberate_contact_started = True
      else:
        self.pre_contact_disp_m = max(self.pre_contact_disp_m, float(np.linalg.norm(obj_pos[:2] - self.init_pos[:2])))
        self.pre_contact_tilt_deg = max(self.pre_contact_tilt_deg, _quat_angle_deg(self.init_quat, obj_quat))

  def finalize(self, data: mujoco.MjData, policy_status: str) -> ShelfPairReport:
    obj_pos = self._site_or_body_pos(data, self.obj_site_id, self.obj_body_id)
    partner_pos = self._site_or_body_pos(data, self.partner_site_id, self.partner_body_id)
    final_lowest_z = _object_lowest_z(self.model, data, self.obj_geom_ids)
    upright_tilt = _body_upright_tilt_deg(data, self.obj_body_id)

    partner_disp = float(np.linalg.norm(partner_pos - self.partner_init_pos))
    obj_yaw = _body_yaw_rad(data, self.obj_body_id)
    partner_yaw = _body_yaw_rad(data, self.partner_body_id)

    # Measure pair spacing & alignment in partner shoe's frame (lateral = along shelf X, depth = along shelf Y)
    dx_cm = abs(float(obj_pos[0] - partner_pos[0])) * 100.0
    dy_cm = abs(float(obj_pos[1] - partner_pos[1])) * 100.0
    raw_yaw_diff = abs(((math.degrees(obj_yaw - partner_yaw) + 180.0) % 360.0) - 180.0)
    parallel_yaw_err = min(raw_yaw_diff, 180.0 - raw_yaw_diff)

    yam_q = data.qpos[3:9].copy()
    unfold_err = float(np.max(np.abs(yam_q - ARM_POSES["unfold"])))
    retreated = unfold_err < 0.25

    g1 = (
        self.collision_violations == 0
        and self.rack_collision_steps == 0
        and self.base_shoe_collision_steps == 0
        and self.min_guard_clearance_m >= 0.005
        and not self.hand_latched
        and partner_disp <= 0.045
    )
    g2 = (self.pre_contact_disp_m < 0.025) and (self.pre_contact_tilt_deg < 12.0)
    g3 = self.max_lowest_z_m >= 0.30
    on_tier2 = (self.target_shelf_z - 0.025 <= final_lowest_z <= self.target_shelf_z + 0.035)
    g4 = (
        g3
        and on_tier2
        and upright_tilt <= 22.0
        and (8.0 <= dx_cm <= 22.0)
        and (dy_cm <= 7.0)
        and (parallel_yaw_err <= 25.0)
        and retreated
    )
    g5 = (not self.hand_latched) and (self.max_temp_c < 48.0)

    reasons: list[str] = []
    if not g1:
      if self.hand_latched:
        reasons.append(f"G1:hand_latched({self.latch_reason})")
      if self.collision_violations > 0:
        reasons.append(f"G1:collisions({self.collision_violations})")
      if self.rack_collision_steps > 0:
        sample_g = ",".join(sorted(self.rack_collision_geoms)[:3])
        reasons.append(f"G1:rack_hit(steps={self.rack_collision_steps},pen={self.max_rack_penetration_mm:.1f}mm,{sample_g})")
      if self.base_shoe_collision_steps > 0:
        reasons.append(f"G1:base_hit_shoe(steps={self.base_shoe_collision_steps})")
      if partner_disp > 0.045:
        reasons.append(f"G1:partner_bumped({partner_disp*100:.1f}cm)")
    if not g2:
      reasons.append(f"G2:approach_knock(disp={self.pre_contact_disp_m*100:.1f}cm)")
    if not g3:
      reasons.append(f"G3:no_shelf_lift(max_z={self.max_lowest_z_m*100:.1f}cm)")
    if g3 and not g4:
      sub = []
      if not on_tier2:
        sub.append(f"not_on_tier2(z={final_lowest_z*100:.1f}cm)")
      if upright_tilt > 22.0:
        sub.append(f"tilted({upright_tilt:.1f}deg)")
      if not (8.0 <= dx_cm <= 21.0):
        sub.append(f"pair_dx={dx_cm:.1f}cm")
      if dy_cm > 7.0:
        sub.append(f"pair_dy={dy_cm:.1f}cm")
      if parallel_yaw_err > 25.0:
        sub.append(f"yaw_err={parallel_yaw_err:.1f}deg")
      if not retreated:
        sub.append(f"no_retreat(err={unfold_err:.2f}rad)")
      reasons.append("G4_shelf:" + ",".join(sub))
    if not g5:
      reasons.append(f"G5:electrical(sust={self.peak_sustained_ma:.0f}mA)")

    return ShelfPairReport(
        object_name=self.obj_name,
        object_state=self.obj_state,
        regime=self.regime_name,
        seed=self.seed,
        policy_name=self.policy_name,
        head_mode=self.head_mode,
        policy_status=policy_status,
        elapsed_s=round(self.elapsed_s, 2),
        g1_safety=g1,
        g2_clean_approach=g2,
        g3_grasp_lift=g3,
        g4_shelf_pair_align=g4,
        g5_electrical=g5,
        overall_pass=bool(g1 and g2 and g3 and g4 and g5),
        failure_reasons=reasons,
        collision_violations=self.collision_violations,
        rack_collision_steps=self.rack_collision_steps,
        base_shoe_collision_steps=self.base_shoe_collision_steps,
        rack_collision_geoms=sorted(self.rack_collision_geoms),
        max_rack_penetration_mm=round(self.max_rack_penetration_mm, 2),
        min_guard_clearance_mm=round(self.min_guard_clearance_m * 1000.0, 2),
        hand_latched=self.hand_latched,
        partner_disp_cm=round(partner_disp * 100.0, 2),
        max_lowest_z_m=round(self.max_lowest_z_m, 4),
        final_lowest_z_m=round(final_lowest_z, 4),
        final_upright_tilt_deg=round(upright_tilt, 1),
        pair_lateral_dx_cm=round(dx_cm, 2),
        pair_depth_dy_cm=round(dy_cm, 2),
        pair_yaw_err_deg=round(parallel_yaw_err, 1),
        pair_toe_align_deg=round(raw_yaw_diff, 1),
        retreated_to_unfold=retreated,
        peak_sustained_ma=round(self.peak_sustained_ma, 1),
        max_temp_c=round(self.max_temp_c, 1),
    )

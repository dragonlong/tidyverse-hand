"""Real2Sim 3D Shoe & 4-Tier Shoe-Rack Asset Integration for DragonBot V0.3 Benchmark.

Vendors and attaches the user's actual real2sim MuJoCo assets without modifying their
collision hulls or baked photo PBR textures:
  - `real_sand_shoe` (`sand_shoes/{left,right}_shoe.xml`):
      Sand Under Armour trainer pair — 266 x 111.6 x 86 mm, 310 g, 82 convex hulls/shoe
      (open collar, footbed, segmented heel & tongue pull-loops).
  - `real_olive_shoe` (`shoe_assets/{left,right}_shoe.xml`):
      Olive ASICS running shoe pair — 300 x 112.8 x 90 mm, 300 g, 61 convex hulls/shoe
      (hollow ankle collar, tongue, contoured sole).
  - `shoe_shelf_mujoco` (`shoe_shelf_mujoco/rack.xml`):
      Metric 4-tier black steel & gray fabric shoe rack with coat hooks —
      0.835 m post spacing X, 0.250 m fabric depth Y, front opening facing -Y,
      tier center heights [0.1705, 0.3595, 0.5395, 0.7225] m, 17.0 cm Layer-2 headroom!
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Optional

import mujoco
import numpy as np

REAL2SIM_ASSETS_DIR = Path(__file__).resolve().parent / "real2sim_assets"

# Exact metric geometry from shoe_shelf_mujoco/geometry.json
REAL_RACK_POST_SPACING_X = 0.835
REAL_RACK_PANEL_LEN_X = 0.790
REAL_RACK_PANEL_DEPTH_Y = 0.250
REAL_RACK_TIER_Z: dict[int, float] = {
    1: 0.1705,
    2: 0.3595,
    3: 0.5395,
    4: 0.7225,
}
REAL_RACK_BAY_CLEAR_H_M = 0.170  # clear vertical gap between Tier 2 & Tier 3 front rods

# Verified placement in stationary DragonBot V0.3 workspace (Base OFF):
# - Front posts at x = 0.46 +- 0.4175 = [+0.0425, +0.8775], y = 0.50 - 0.12 = +0.38 m
#   -> >= 12.5 cm clear of DragonBot base (y <= 0.255) & 100% clear of floor sweet spot!
# - Fabric front lip at y = 0.375 m, center at y = 0.500 m, rear at y = 0.625 m.
REAL_RACK_DEFAULT_POS = (0.46, 0.50, 0.0)
REAL_RACK_DEFAULT_PARTNER_XY = (0.34, 0.495)
REAL_RACK_DEFAULT_PARTNER_YAW_RAD = 0.5 * math.pi  # +90 deg: toe pointing +Y into shelf
REAL_RACK_DEFAULT_SLOT_OFFSET_X = 0.145            # wider real shoes (~112 mm wide -> ~14.5 cm center-to-center)

REAL2SIM_SHOE_XML_MAP: dict[str, tuple[Path, str]] = {
    "real_sand_shoe": (REAL2SIM_ASSETS_DIR / "sand_shoes" / "right_shoe.xml", "real_sand_shoe_left"),
    "real_sand_shoe_right": (REAL2SIM_ASSETS_DIR / "sand_shoes" / "right_shoe.xml", "real_sand_shoe_left"),
    "real_sand_shoe_left": (REAL2SIM_ASSETS_DIR / "sand_shoes" / "left_shoe.xml", "real_sand_shoe_right"),
    "real_olive_shoe": (REAL2SIM_ASSETS_DIR / "shoe_assets" / "right_shoe.xml", "real_olive_shoe_left"),
    "real_olive_shoe_right": (REAL2SIM_ASSETS_DIR / "shoe_assets" / "right_shoe.xml", "real_olive_shoe_left"),
    "real_olive_shoe_left": (REAL2SIM_ASSETS_DIR / "shoe_assets" / "left_shoe.xml", "real_olive_shoe_right"),
}


def get_partner_shoe_name(obj_name: str) -> str:
  """Returns the opposite-foot matching partner shoe for a real2sim shoe (or self for synthetic)."""
  if obj_name in REAL2SIM_SHOE_XML_MAP:
    return REAL2SIM_SHOE_XML_MAP[obj_name][1]
  return obj_name


def get_real2sim_shoe_xml(obj_name: str) -> Path:
  if obj_name not in REAL2SIM_SHOE_XML_MAP:
    raise ValueError(f"Unknown real2sim shoe '{obj_name}'. Valid: {list(REAL2SIM_SHOE_XML_MAP)}")
  p = REAL2SIM_SHOE_XML_MAP[obj_name][0]
  if not p.exists():
    raise FileNotFoundError(f"Real2Sim shoe asset not found: {p}")
  return p


def get_real_rack_xml() -> Path:
  p = REAL2SIM_ASSETS_DIR / "shoe_shelf_mujoco" / "rack.xml"
  if not p.exists():
    raise FileNotFoundError(f"Real2Sim rack asset not found: {p}")
  return p


def add_real2sim_shoe_to_spec(
    scene_spec: mujoco.MjSpec,
    obj_name: str,
    pos: np.ndarray,
    quat: np.ndarray,
    friction_slide: Optional[float] = None,
    mass_scale: float = 1.0,
    body_name: str = "target_object",
    name_prefix: str = "",
) -> str:
  """Attaches a real2sim shoe MJCF (all convex hulls + photo PBR textures) to `scene_spec`."""
  xml_path = get_real2sim_shoe_xml(obj_name)
  sub = mujoco.MjSpec.from_file(str(xml_path))
  src_body = sub.worldbody.bodies[0]

  # Normalize body origin inside sub-spec so the attachment frame controls exact world spawn pose
  src_body.pos = [0.0, 0.0, 0.0]
  src_body.quat = [1.0, 0.0, 0.0, 0.0]

  # Scale inertia/mass if requested
  if abs(float(mass_scale) - 1.0) > 1e-6:
    if src_body.mass > 0.0:
      src_body.mass = float(src_body.mass) * float(mass_scale)
      src_body.inertia = [float(v) * float(mass_scale) for v in src_body.inertia]

  # Optional domain-randomized friction override (preserving sole > upper ratio)
  if friction_slide is not None:
    mu_u = float(friction_slide)
    mu_s = max(0.72, min(0.98, mu_u + 0.22))
    for g in src_body.geoms:
      if g.group == 3:
        is_sole = "sole" in (g.name or "").lower()
        g.friction = [mu_s, 0.004, 0.0002] if is_sole else [mu_u, 0.003, 0.0001]

  # Add standard grader center site (group 4, hidden in camera RGB renders)
  s_cen = src_body.add_site()
  s_cen.name = "bench_center_site"
  s_cen.pos = [0.0, 0.0, 0.044]
  s_cen.size = [0.006, 0.006, 0.006]
  s_cen.rgba = [0.95, 0.25, 0.25, 0.35]
  s_cen.group = 4

  # Attach via world frame with unique asset/geom prefix
  attach_pfx = name_prefix if name_prefix else f"{body_name}_"
  fr = scene_spec.worldbody.add_frame()
  fr.pos = [float(pos[0]), float(pos[1]), float(pos[2])]
  fr.quat = [float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])]
  attached = fr.attach_body(src_body, attach_pfx, "")

  # Restore canonical body, freejoint & center-site names expected by SimDragonbotEnv / Graders
  attached.name = body_name
  for j in attached.joints:
    j.name = f"{body_name}_freejoint"
  expected_site = (
      "obj_center_site"
      if body_name == "target_object"
      else ("partner_obj_center_site" if body_name == "partner_shoe" else f"{name_prefix}obj_center_site")
  )
  for st in attached.sites:
    if st.name.endswith("bench_center_site"):
      st.name = expected_site
  return body_name


def add_real_shoe_shelf_to_spec(
    scene_spec: mujoco.MjSpec,
    partner_shoe_name: str = "real_sand_shoe_left",
    partner_xy: tuple[float, float] = REAL_RACK_DEFAULT_PARTNER_XY,
    partner_yaw_rad: float = REAL_RACK_DEFAULT_PARTNER_YAW_RAD,
    rack_pos: tuple[float, float, float] = REAL_RACK_DEFAULT_POS,
    target_tier: int = 2,
    add_decor_shoes: bool = True,
) -> dict[str, Any]:
  """Attaches the real 4-tier `shoe_shelf_mujoco` rack + opposite-foot partner shoe on `target_tier`."""
  from simulation.dragonbot_grasp_bench.assets import _euler_zyx_to_quat_wxyz, add_benchmark_object_to_spec

  rack_xml = get_real_rack_xml()
  sub_rack = mujoco.MjSpec.from_file(str(rack_xml))
  rack_body = sub_rack.worldbody.bodies[0]

  fr = scene_spec.worldbody.add_frame()
  fr.pos = [float(rack_pos[0]), float(rack_pos[1]), float(rack_pos[2])]
  fr.quat = [1.0, 0.0, 0.0, 0.0]
  attached_rack = fr.attach_body(rack_body, "real_", "")
  attached_rack.name = "shoe_shelf_rack"

  tier_z = float(REAL_RACK_TIER_Z.get(int(target_tier), REAL_RACK_TIER_Z[2]))

  # Place movable matching partner shoe upright directly on target tier (`z = tier_z + 0.003`)
  actual_partner = get_partner_shoe_name(partner_shoe_name) if partner_shoe_name in ("real_sand_shoe", "real_olive_shoe") else partner_shoe_name
  q_partner = _euler_zyx_to_quat_wxyz(0.0, 0.0, float(partner_yaw_rad))
  if actual_partner.startswith("real_"):
    add_real2sim_shoe_to_spec(
        scene_spec,
        obj_name=actual_partner,
        pos=np.array([float(partner_xy[0]), float(partner_xy[1]), float(tier_z + 0.003)], dtype=np.float64),
        quat=q_partner,
        body_name="partner_shoe",
        name_prefix="partner_",
    )
  else:
    add_benchmark_object_to_spec(
        scene_spec,
        obj_name=actual_partner,
        state="upright",
        xy=partner_xy,
        yaw_rad=partner_yaw_rad,
        body_name="partner_shoe",
        name_prefix="partner_",
    )
    for b in scene_spec.worldbody.bodies:
      if b.name == "partner_shoe":
        b.pos = [float(partner_xy[0]), float(partner_xy[1]), float(tier_z + 0.003)]
        break

  # Populate Layer 1 with a tidy pair of the OTHER real shoe for visual & geometric realism!
  if add_decor_shoes and int(target_tier) != 1:
    other_pair = (
        ("real_olive_shoe_left", "real_olive_shoe_right")
        if "sand" in actual_partner
        else ("real_sand_shoe_left", "real_sand_shoe_right")
    )
    z_t1 = float(REAL_RACK_TIER_Z[1] + 0.003)
    q_t1 = _euler_zyx_to_quat_wxyz(0.0, 0.0, REAL_RACK_DEFAULT_PARTNER_YAW_RAD)
    for k, (sname, sx) in enumerate(zip(other_pair, (rack_pos[0] - 0.14, rack_pos[0] + 0.01))):
      add_real2sim_shoe_to_spec(
          scene_spec,
          obj_name=sname,
          pos=np.array([sx, rack_pos[1], z_t1], dtype=np.float64),
          quat=q_t1,
          body_name=f"shelf_decor_shoe_{k}",
          name_prefix=f"decor{k}_",
      )

  slot_offset_x = REAL_RACK_DEFAULT_SLOT_OFFSET_X
  expected_slot_xy = (float(partner_xy[0] + slot_offset_x), float(partner_xy[1]))
  return {
      "shelf_asset": "real",
      "target_tier": int(target_tier),
      "rack_pos": [float(v) for v in rack_pos],
      "rack_x_span": [round(rack_pos[0] - 0.5 * REAL_RACK_PANEL_LEN_X, 4), round(rack_pos[0] + 0.5 * REAL_RACK_PANEL_LEN_X, 4)],
      "shelf_tier1_z": REAL_RACK_TIER_Z[1],
      "shelf_tier2_z": REAL_RACK_TIER_Z[2],
      "shelf_tier3_z": REAL_RACK_TIER_Z[3],
      "shelf_tier4_z": REAL_RACK_TIER_Z[4],
      "target_shelf_z": tier_z,
      "bay_clear_h_m": REAL_RACK_BAY_CLEAR_H_M if int(target_tier) < 4 else 0.24,
      "shelf_front_y": float(rack_pos[1] - 0.5 * REAL_RACK_PANEL_DEPTH_Y),
      "shelf_center_y": float(rack_pos[1]),
      "shelf_back_y": float(rack_pos[1] + 0.5 * REAL_RACK_PANEL_DEPTH_Y),
      "partner_shoe_name": actual_partner,
      "partner_xy": [float(partner_xy[0]), float(partner_xy[1])],
      "partner_yaw_rad": float(partner_yaw_rad),
      "expected_slot_xy": [float(expected_slot_xy[0]), float(expected_slot_xy[1])],
  }

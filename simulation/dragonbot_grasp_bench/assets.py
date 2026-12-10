"""Realistic MuJoCo benchmark objects for DragonBot V0.2 manipulation.

All objects follow `mujoco_asset_standards.md`:
  - Strict SI units (m, kg, rad), +Z up, +X front, +Y left.
  - Visual geoms in group=2 with contype=0, conaffinity=0, density=0, mass=0.
  - Collision geoms in group=3 with contype=1, conaffinity=1, condim=4, visible
    semi-transparent rgba, and realistic mass/inertia distribution.
  - Running shoe preserves a TRUE hollow collar cavity (~76 x 60 x 64 mm) using
    separate sole, toebox, rigid heel-counter, medial wall, and lateral wall colliders.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Literal, Optional

import mujoco
import numpy as np

ObjectName = Literal[
    "bottle_250g",
    "bottle_520g",
    "shoe_280g",
    "shoe_340g",
    "box_250g",
    "cad_runner_asics",
    "cad_sneaker_wide",
    "cad_loafer_low",
    "cad_sandal_slide",
    "cad_boot_high",
    "cad_sneaker_slim",
    "real_sand_shoe",
    "real_sand_shoe_left",
    "real_sand_shoe_right",
    "real_olive_shoe",
    "real_olive_shoe_left",
    "real_olive_shoe_right",
]
ObjectState = Literal["upright", "lying", "on_side_left", "on_side_right", "upside_down"]


@dataclass(frozen=True)
class ObjectSpec:
  name: ObjectName
  family: Literal["bottle", "shoe", "box"]
  mass_kg: float
  friction_range: tuple[float, float]
  nominal_size_m: tuple[float, float, float]  # (L, W, H) upright
  supported_states: tuple[ObjectState, ...]
  instruction: str


OBJECT_SPECS: dict[str, ObjectSpec] = {
    "bottle_250g": ObjectSpec(
        name="bottle_250g",
        family="bottle",
        mass_kg=0.250,
        friction_range=(0.25, 0.35),
        nominal_size_m=(0.065, 0.065, 0.200),
        supported_states=("upright", "lying"),
        instruction="Pick up the half-full PET water bottle, lift it cleanly, and place it back down.",
    ),
    "bottle_520g": ObjectSpec(
        name="bottle_520g",
        family="bottle",
        mass_kg=0.520,
        friction_range=(0.25, 0.35),
        nominal_size_m=(0.065, 0.065, 0.200),
        supported_states=("upright", "lying"),
        instruction="Pick up the full 520g PET water bottle, lift it cleanly, and place it back down.",
    ),
    "shoe_280g": ObjectSpec(
        name="shoe_280g",
        family="shoe",
        mass_kg=0.280,
        friction_range=(0.55, 0.75),
        nominal_size_m=(0.250, 0.095, 0.090),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the olive running shoe, lift it cleanly, and place it back down.",
    ),
    "shoe_340g": ObjectSpec(
        name="shoe_340g",
        family="shoe",
        mass_kg=0.340,
        friction_range=(0.55, 0.75),
        nominal_size_m=(0.250, 0.095, 0.090),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the heavy running shoe, lift it cleanly, and place it back down.",
    ),
    "box_250g": ObjectSpec(
        name="box_250g",
        family="box",
        mass_kg=0.250,
        friction_range=(0.50, 0.62),
        nominal_size_m=(0.070, 0.070, 0.110),
        supported_states=("upright", "lying"),
        instruction="Pick up the reference box, lift it cleanly, and place it back down.",
    ),
    "cad_runner_asics": ObjectSpec(
        name="cad_runner_asics",
        family="shoe",
        mass_kg=0.285,
        friction_range=(0.55, 0.68),
        nominal_size_m=(0.260, 0.098, 0.094),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the sculpted running shoe, lift it cleanly, and place it back down.",
    ),
    "cad_sneaker_wide": ObjectSpec(
        name="cad_sneaker_wide",
        family="shoe",
        mass_kg=0.380,
        friction_range=(0.50, 0.64),
        nominal_size_m=(0.275, 0.106, 0.102),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the wide heavy court sneaker, lift it cleanly, and place it back down.",
    ),
    "cad_loafer_low": ObjectSpec(
        name="cad_loafer_low",
        family="shoe",
        mass_kg=0.240,
        friction_range=(0.36, 0.46),
        nominal_size_m=(0.255, 0.088, 0.068),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the low-profile smooth leather loafer, lift it cleanly, and place it back down.",
    ),
    "cad_sandal_slide": ObjectSpec(
        name="cad_sandal_slide",
        family="shoe",
        mass_kg=0.180,
        friction_range=(0.40, 0.52),
        nominal_size_m=(0.260, 0.096, 0.054),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the EVA slide sandal, lift it cleanly, and place it back down.",
    ),
    "cad_boot_high": ObjectSpec(
        name="cad_boot_high",
        family="shoe",
        mass_kg=0.460,
        friction_range=(0.48, 0.62),
        nominal_size_m=(0.270, 0.102, 0.145),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the tall heavy ankle boot, lift it cleanly, and place it back down.",
    ),
    "cad_sneaker_slim": ObjectSpec(
        name="cad_sneaker_slim",
        family="shoe",
        mass_kg=0.230,
        friction_range=(0.56, 0.70),
        nominal_size_m=(0.220, 0.076, 0.080),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the slim canvas sneaker, lift it cleanly, and place it back down.",
    ),
    # Real2Sim photo-reconstructed shoe assets (sand_shoes & shoe_assets)
    "real_sand_shoe": ObjectSpec(
        name="real_sand_shoe",
        family="shoe",
        mass_kg=0.310,
        friction_range=(0.58, 0.72),
        nominal_size_m=(0.266, 0.1116, 0.086),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the beige sand trainer shoe, lift it cleanly, and place it back down.",
    ),
    "real_sand_shoe_right": ObjectSpec(
        name="real_sand_shoe_right",
        family="shoe",
        mass_kg=0.310,
        friction_range=(0.58, 0.72),
        nominal_size_m=(0.266, 0.1116, 0.086),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the right beige sand trainer shoe, lift it cleanly, and place it back down.",
    ),
    "real_sand_shoe_left": ObjectSpec(
        name="real_sand_shoe_left",
        family="shoe",
        mass_kg=0.310,
        friction_range=(0.58, 0.72),
        nominal_size_m=(0.266, 0.1116, 0.086),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the left beige sand trainer shoe, lift it cleanly, and place it back down.",
    ),
    "real_olive_shoe": ObjectSpec(
        name="real_olive_shoe",
        family="shoe",
        mass_kg=0.300,
        friction_range=(0.58, 0.72),
        nominal_size_m=(0.300, 0.1128, 0.090),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the olive ASICS running shoe, lift it cleanly, and place it back down.",
    ),
    "real_olive_shoe_right": ObjectSpec(
        name="real_olive_shoe_right",
        family="shoe",
        mass_kg=0.300,
        friction_range=(0.58, 0.72),
        nominal_size_m=(0.300, 0.1128, 0.090),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the right olive ASICS running shoe, lift it cleanly, and place it back down.",
    ),
    "real_olive_shoe_left": ObjectSpec(
        name="real_olive_shoe_left",
        family="shoe",
        mass_kg=0.300,
        friction_range=(0.58, 0.72),
        nominal_size_m=(0.300, 0.1128, 0.090),
        supported_states=("upright", "on_side_left", "on_side_right", "upside_down"),
        instruction="Pick up the left olive ASICS running shoe, lift it cleanly, and place it back down.",
    ),
}

REAL2SIM_SHOE_NAMES: tuple[ObjectName, ...] = (
    "real_sand_shoe",
    "real_olive_shoe",
)

# Diverse 6-shoe sculpted CAD evaluation suite (6 models x 4 states = 24 cells!)
CAD_SHOE_NAMES: tuple[ObjectName, ...] = (
    "cad_runner_asics",
    "cad_sneaker_wide",
    "cad_loafer_low",
    "cad_sandal_slide",
    "cad_boot_high",
    "cad_sneaker_slim",
)

CAD_SHOE_CELLS: list[tuple[ObjectName, ObjectState]] = [
    (name, st)
    for name in CAD_SHOE_NAMES
    for st in ("upright", "on_side_left", "on_side_right", "upside_down")
]

# Canonical benchmark cells matching docs/SIM2REAL_BENCHMARK_SPEC.md §3.2
BENCHMARK_CELLS: list[tuple[ObjectName, ObjectState]] = [
    ("bottle_250g", "upright"),
    ("bottle_250g", "lying"),
    ("bottle_520g", "upright"),
    ("bottle_520g", "lying"),
    ("shoe_280g", "upright"),
    ("shoe_280g", "on_side_left"),
    ("shoe_280g", "on_side_right"),
    ("shoe_280g", "upside_down"),
    ("box_250g", "upright"),
    ("box_250g", "lying"),
]


def get_object_spec(name: str) -> ObjectSpec:
  if name not in OBJECT_SPECS:
    raise ValueError(f"Unknown benchmark object '{name}'. Valid: {list(OBJECT_SPECS)}")
  return OBJECT_SPECS[name]


def _euler_zyx_to_quat_wxyz(roll: float, pitch: float, yaw: float) -> np.ndarray:
  """Converts intrinsic ZYX (yaw, pitch, roll) radians to MuJoCo [w, x, y, z] quat."""
  cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
  cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
  cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
  return np.array(
      [
          cr * cp * cy + sr * sp * sy,
          sr * cp * cy - cr * sp * sy,
          cr * sp * cy + sr * cp * sy,
          cr * cp * sy - sr * sp * cy,
      ],
      dtype=np.float64,
  )


def compute_spawn_pose(
    obj_name: str,
    state: ObjectState,
    xy: tuple[float, float],
    yaw_rad: float,
) -> tuple[np.ndarray, np.ndarray]:
  """Computes resting (pos [3], quat_wxyz [4]) above z=0 floor for `(obj_name, state)`."""
  spec = get_object_spec(obj_name)
  x, y = float(xy[0]), float(xy[1])

  if spec.family == "bottle":
    if state == "upright":
      # Origin at bottom center of bottle (z_min = 0.0)
      return np.array([x, y, 0.001], dtype=np.float64), _euler_zyx_to_quat_wxyz(0.0, 0.0, yaw_rad)
    if state == "lying":
      # Rotate +Z bottle axis into horizontal (+X after yaw), shift origin so cylinder center is at (x, y)
      # Bottle length 0.20 m -> body origin is at bottom cap, so shift back along axis by -0.095 m
      quat = _euler_zyx_to_quat_wxyz(0.0, 0.5 * math.pi, yaw_rad)
      dx = -0.095 * math.cos(yaw_rad)
      dy = -0.095 * math.sin(yaw_rad)
      return np.array([x + dx, y + dy, 0.034], dtype=np.float64), quat
    raise ValueError(f"Unsupported state '{state}' for bottle")

  if spec.family == "shoe":
    _, nom_w, nom_h = spec.nominal_size_m
    if state == "upright":
      return np.array([x, y, 0.001], dtype=np.float64), _euler_zyx_to_quat_wxyz(0.0, 0.0, yaw_rad)
    if state == "on_side_left":
      # Roll +90 deg so left (+Y) side rests on floor (half-width + 2 mm margin)
      return np.array([x, y, 0.5 * nom_w + 0.003], dtype=np.float64), _euler_zyx_to_quat_wxyz(0.5 * math.pi, 0.0, yaw_rad)
    if state == "on_side_right":
      # Roll -90 deg so right (-Y) side rests on floor
      return np.array([x, y, 0.5 * nom_w + 0.003], dtype=np.float64), _euler_zyx_to_quat_wxyz(-0.5 * math.pi, 0.0, yaw_rad)
    if state == "upside_down":
      # Flip 180 deg around X; highest upright point is nom_h -> spawn at nom_h + 2 mm
      return np.array([x, y, nom_h + 0.002], dtype=np.float64), _euler_zyx_to_quat_wxyz(math.pi, 0.0, yaw_rad)
    raise ValueError(f"Unsupported state '{state}' for shoe")

  if spec.family == "box":
    if state == "upright":
      return np.array([x, y, 0.001], dtype=np.float64), _euler_zyx_to_quat_wxyz(0.0, 0.0, yaw_rad)
    if state == "lying":
      quat = _euler_zyx_to_quat_wxyz(0.0, 0.5 * math.pi, yaw_rad)
      dx = -0.055 * math.cos(yaw_rad)
      dy = -0.055 * math.sin(yaw_rad)
      return np.array([x + dx, y + dy, 0.036], dtype=np.float64), quat
    raise ValueError(f"Unsupported state '{state}' for box")

  raise ValueError(f"Unknown family: {spec.family}")


def _add_vis_geom(body, name: str, gtype, pos, size, rgba, quat=None):
  g = body.add_geom()
  g.name = name
  g.type = gtype
  g.pos = list(pos)
  g.size = list(size)
  if quat is not None:
    g.quat = list(quat)
  g.group = 2
  g.contype = 0
  g.conaffinity = 0
  g.density = 0.0
  g.mass = 0.0
  g.rgba = list(rgba)
  return g


def _add_col_geom(body, name: str, gtype, pos, size, mass: float, friction: list[float], rgba, quat=None, condim: int = 4):
  g = body.add_geom()
  g.name = name
  g.type = gtype
  g.pos = list(pos)
  g.size = list(size)
  if quat is not None:
    g.quat = list(quat)
  g.group = 3
  g.contype = 1
  g.conaffinity = 1
  g.condim = int(condim)
  g.mass = float(mass)
  g.friction = list(friction)
  g.solref = [0.008, 1.0]
  g.solimp = [0.92, 0.99, 0.001, 0.5, 2.0]
  g.rgba = list(rgba)
  return g


def add_benchmark_object_to_spec(
    scene_spec: mujoco.MjSpec,
    obj_name: str,
    state: ObjectState,
    xy: tuple[float, float],
    yaw_rad: float,
    friction_slide: Optional[float] = None,
    mass_scale: float = 1.0,
    body_name: str = "target_object",
    name_prefix: str = "",
) -> str:
  """Adds the target (or distractor) object with `<freejoint/>` directly into `scene_spec` and returns body name."""
  spec = get_object_spec(obj_name)
  mu = float(friction_slide) if friction_slide is not None else float(np.mean(spec.friction_range))
  fric = [mu, 0.005, 0.0005]
  total_mass = spec.mass_kg * float(mass_scale)
  pfx = str(name_prefix)

  pos, quat = compute_spawn_pose(obj_name, state, xy, yaw_rad)

  # Real2Sim photo-reconstructed shoe assets attach their full XML sub-spec directly
  if obj_name.startswith("real_"):
    from simulation.dragonbot_grasp_bench.real2sim_assets import add_real2sim_shoe_to_spec

    return add_real2sim_shoe_to_spec(
        scene_spec=scene_spec,
        obj_name=obj_name,
        pos=pos,
        quat=quat,
        friction_slide=friction_slide,
        mass_scale=mass_scale,
        body_name=body_name,
        name_prefix=name_prefix,
    )

  body = scene_spec.worldbody.add_body()
  body.name = body_name
  body.pos = pos.tolist()
  body.quat = quat.tolist()
  fj = body.add_freejoint()
  fj.name = f"{body_name}_freejoint"

  if spec.family == "bottle":
    # 65 mm dia (r=0.0325) x 200 mm tall Kirkland 500 mL PET water bottle
    # Half-full (250g) has water in bottom 105 mm -> lower CoM; full (520g) fills to 165 mm.
    is_half = obj_name == "bottle_250g"
    m_bot = total_mass * (0.76 if is_half else 0.44)
    m_mid = total_mass * (0.14 if is_half else 0.34)
    m_shd = total_mass * (0.06 if is_half else 0.16)
    m_cap = total_mass * (0.04 if is_half else 0.06)

    # Collision geoms (group=3, condim=6 with realistic ribbed-PET rolling resistance ~3 mm)
    fric_bottle = [mu, 0.005, 0.003]
    _add_col_geom(
        body, f"{pfx}bottle_base_col", mujoco.mjtGeom.mjGEOM_CYLINDER,
        [0.0, 0.0, 0.045], [0.0325, 0.045, 0.0], m_bot, fric_bottle, [0.20, 0.75, 0.35, 0.50], condim=6,
    )
    _add_col_geom(
        body, f"{pfx}bottle_waist_col", mujoco.mjtGeom.mjGEOM_CYLINDER,
        [0.0, 0.0, 0.115], [0.0315, 0.025, 0.0], m_mid, fric_bottle, [0.25, 0.55, 0.90, 0.45], condim=6,
    )
    _add_col_geom(
        body, f"{pfx}bottle_shoulder_col", mujoco.mjtGeom.mjGEOM_CYLINDER,
        [0.0, 0.0, 0.155], [0.025, 0.015, 0.0], m_shd, fric_bottle, [0.25, 0.55, 0.90, 0.45], condim=6,
    )
    _add_col_geom(
        body, f"{pfx}bottle_neck_cap_col", mujoco.mjtGeom.mjGEOM_CYLINDER,
        [0.0, 0.0, 0.185], [0.0155, 0.015, 0.0], m_cap, fric_bottle, [0.95, 0.55, 0.15, 0.50], condim=6,
    )

    # Visual geoms (group=2): crisp water-blue PET + Kirkland red/white label + white cap
    water_h = 0.050 if is_half else 0.075
    _add_vis_geom(
        body, f"{pfx}bottle_water_vis", mujoco.mjtGeom.mjGEOM_CYLINDER,
        [0.0, 0.0, water_h], [0.0320, water_h, 0.0], [0.55, 0.78, 0.95, 0.88],
    )
    _add_vis_geom(
        body, f"{pfx}bottle_upper_pet_vis", mujoco.mjtGeom.mjGEOM_CYLINDER,
        [0.0, 0.0, 0.120], [0.0318, 0.025, 0.0], [0.80, 0.90, 0.96, 0.75],
    )
    _add_vis_geom(
        body, f"{pfx}bottle_label_white_vis", mujoco.mjtGeom.mjGEOM_CYLINDER,
        [0.0, 0.0, 0.095], [0.0328, 0.022, 0.0], [0.95, 0.95, 0.96, 1.0],
    )
    _add_vis_geom(
        body, f"{pfx}bottle_label_red_vis", mujoco.mjtGeom.mjGEOM_CYLINDER,
        [0.0, 0.0, 0.095], [0.0330, 0.008, 0.0], [0.82, 0.14, 0.16, 1.0],
    )
    _add_vis_geom(
        body, f"{pfx}bottle_shoulder_vis", mujoco.mjtGeom.mjGEOM_CYLINDER,
        [0.0, 0.0, 0.156], [0.0245, 0.016, 0.0], [0.78, 0.88, 0.95, 0.80],
    )
    _add_vis_geom(
        body, f"{pfx}bottle_cap_vis", mujoco.mjtGeom.mjGEOM_CYLINDER,
        [0.0, 0.0, 0.186], [0.0155, 0.014, 0.0], [0.95, 0.96, 0.98, 1.0],
    )

    # Semantic reference sites (group=4, used ONLY by grader / visualization)
    s_bot = body.add_site()
    s_bot.name = f"{pfx}obj_center_site"
    s_bot.pos = [0.0, 0.0, 0.100]
    s_bot.size = [0.006, 0.006, 0.006]
    s_bot.rgba = [0.95, 0.25, 0.25, 0.35]
    s_bot.group = 4

  elif spec.family == "shoe" and obj_name.startswith("cad_"):
    # Sculpted multi-convex-hull CAD shoe preserving true hollow collar cavity / arched slide strap!
    from simulation.dragonbot_grasp_bench.cad_shoes import SHOE_CAD_SPECS, ensure_cad_shoe_meshes

    cad_spec = SHOE_CAD_SPECS[obj_name]
    parts = ensure_cad_shoe_meshes(obj_name)
    fric_sole = [max(0.62, mu + 0.08), 0.010, 0.001]
    fric_upper = [mu, 0.008, 0.001]

    for pname, pinfo in parts.items():
      mesh_name = f"{pfx}{obj_name}_{pname}_mesh"
      m_asset = scene_spec.add_mesh()
      m_asset.name = mesh_name
      m_asset.file = str(pinfo["path"])
      m_asset.maxhullvert = 64

      # Collision mesh geom (group=3, carries real distributed mass)
      gc = body.add_geom()
      gc.name = f"{pfx}{obj_name}_{pname}_col"
      gc.type = mujoco.mjtGeom.mjGEOM_MESH
      gc.meshname = mesh_name
      gc.group = 3
      gc.contype = 1
      gc.conaffinity = 1
      gc.condim = 4
      gc.mass = float(total_mass * pinfo["mass_frac"])
      gc.friction = fric_sole if pinfo["is_sole"] else fric_upper
      gc.solref = [0.008, 1.0]
      gc.solimp = [0.92, 0.99, 0.001, 0.5, 2.0]
      gc.rgba = [0.22, 0.72, 0.38, 0.45] if pinfo["is_sole"] else [0.85, 0.55, 0.18, 0.45]

      # Visual mesh geom (group=2, contype=0, conaffinity=0, mass=0)
      gv = body.add_geom()
      gv.name = f"{pfx}{obj_name}_{pname}_vis"
      gv.type = mujoco.mjtGeom.mjGEOM_MESH
      gv.meshname = mesh_name
      gv.group = 2
      gv.contype = 0
      gv.conaffinity = 0
      gv.density = 0.0
      gv.mass = 0.0
      gv.rgba = list(pinfo["rgba"])

    s_cen = body.add_site()
    s_cen.name = f"{pfx}obj_center_site"
    s_cen.pos = [0.0, 0.0, 0.45 * cad_spec.collar_height_m]
    s_cen.size = [0.006, 0.006, 0.006]
    s_cen.rgba = [0.95, 0.25, 0.25, 0.35]
    s_cen.group = 4

  elif spec.family == "shoe":
    # Realistic 250 x 95 x 90 mm hollow-collar ASICS running shoe
    # +X = toe (+0.125 m), -X = heel (-0.125 m), +Y = medial/left, -Y = lateral/right, +Z = up
    # TRUE hollow collar cavity at x in [-0.098, -0.020], y in [-0.030, +0.030], z in [0.024, 0.088]!
    fric_sole = [max(0.65, mu + 0.08), 0.010, 0.001]
    fric_upper = [mu, 0.008, 0.001]

    # 1. Outsole + midsole (two slabs so midfoot has slight waist, dead-flat z=0..0.024)
    _add_col_geom(
        body, f"{pfx}shoe_sole_rear_col", mujoco.mjtGeom.mjGEOM_BOX,
        [-0.062, 0.0, 0.012], [0.060, 0.043, 0.012], total_mass * 0.28, fric_sole, [0.20, 0.75, 0.35, 0.50],
    )
    _add_col_geom(
        body, f"{pfx}shoe_sole_front_col", mujoco.mjtGeom.mjGEOM_BOX,
        [0.058, 0.0, 0.012], [0.062, 0.046, 0.012], total_mass * 0.27, fric_sole, [0.20, 0.75, 0.35, 0.50],
    )
    # 2. Forefoot / vamp / toebox (x in [-0.020, +0.120], tapers down toward toe)
    _add_col_geom(
        body, f"{pfx}shoe_vamp_col", mujoco.mjtGeom.mjGEOM_BOX,
        [0.024, 0.0, 0.045], [0.044, 0.042, 0.021], total_mass * 0.14, fric_upper, [0.25, 0.55, 0.90, 0.45],
    )
    _add_col_geom(
        body, f"{pfx}shoe_toe_col", mujoco.mjtGeom.mjGEOM_BOX,
        [0.090, 0.0, 0.036], [0.030, 0.038, 0.012], total_mass * 0.07, fric_upper, [0.25, 0.55, 0.90, 0.45],
    )
    # 3. Rigid rear heel counter wall (x in [-0.122, -0.098], y in [-0.040, +0.040], z in [0.024, 0.088])
    _add_col_geom(
        body, f"{pfx}shoe_heel_wall_col", mujoco.mjtGeom.mjGEOM_BOX,
        [-0.110, 0.0, 0.056], [0.012, 0.040, 0.032], total_mass * 0.10, fric_upper, [0.95, 0.55, 0.15, 0.50],
    )
    # 4. Left (+Y) & Right (-Y) padded ankle collar walls -> leaves 60 mm wide open cavity!
    _add_col_geom(
        body, f"{pfx}shoe_collar_left_col", mujoco.mjtGeom.mjGEOM_BOX,
        [-0.060, 0.038, 0.054], [0.040, 0.008, 0.030], total_mass * 0.06, fric_upper, [0.90, 0.80, 0.15, 0.50],
    )
    _add_col_geom(
        body, f"{pfx}shoe_collar_right_col", mujoco.mjtGeom.mjGEOM_BOX,
        [-0.060, -0.038, 0.054], [0.040, 0.008, 0.030], total_mass * 0.06, fric_upper, [0.90, 0.80, 0.15, 0.50],
    )
    # 5. Front tongue crest (x in [-0.024, -0.012], z in [0.064, 0.088])
    _add_col_geom(
        body, f"{pfx}shoe_tongue_col", mujoco.mjtGeom.mjGEOM_BOX,
        [-0.018, 0.0, 0.076], [0.007, 0.026, 0.012], total_mass * 0.02, fric_upper, [0.90, 0.80, 0.15, 0.50],
    )

    # Visual geoms (group=2): Olive-green ASICS upper + crisp white foam midsole + dark interior footbed
    olive = [0.30, 0.37, 0.24, 1.0]
    olive_dark = [0.20, 0.25, 0.17, 1.0]
    white_sole = [0.92, 0.91, 0.88, 1.0]
    charcoal_in = [0.12, 0.13, 0.14, 1.0]
    lace_col = [0.78, 0.78, 0.72, 1.0]

    _add_vis_geom(body, f"{pfx}shoe_sole_rear_vis", mujoco.mjtGeom.mjGEOM_BOX, [-0.062, 0.0, 0.012], [0.060, 0.043, 0.012], white_sole)
    _add_vis_geom(body, f"{pfx}shoe_sole_front_vis", mujoco.mjtGeom.mjGEOM_BOX, [0.058, 0.0, 0.012], [0.062, 0.046, 0.012], white_sole)
    _add_vis_geom(body, f"{pfx}shoe_insole_vis", mujoco.mjtGeom.mjGEOM_BOX, [-0.060, 0.0, 0.0245], [0.039, 0.030, 0.002], charcoal_in)
    _add_vis_geom(body, f"{pfx}shoe_vamp_vis", mujoco.mjtGeom.mjGEOM_BOX, [0.024, 0.0, 0.045], [0.044, 0.042, 0.021], olive)
    _add_vis_geom(body, f"{pfx}shoe_toe_vis", mujoco.mjtGeom.mjGEOM_BOX, [0.090, 0.0, 0.036], [0.030, 0.038, 0.012], olive)
    _add_vis_geom(body, f"{pfx}shoe_laces_vis", mujoco.mjtGeom.mjGEOM_BOX, [0.028, 0.0, 0.067], [0.034, 0.020, 0.003], lace_col)
    _add_vis_geom(body, f"{pfx}shoe_heel_wall_vis", mujoco.mjtGeom.mjGEOM_BOX, [-0.110, 0.0, 0.056], [0.012, 0.040, 0.032], olive_dark)
    _add_vis_geom(body, f"{pfx}shoe_collar_left_vis", mujoco.mjtGeom.mjGEOM_BOX, [-0.060, 0.038, 0.054], [0.040, 0.008, 0.030], olive)
    _add_vis_geom(body, f"{pfx}shoe_collar_right_vis", mujoco.mjtGeom.mjGEOM_BOX, [-0.060, -0.038, 0.054], [0.040, 0.008, 0.030], olive)
    _add_vis_geom(body, f"{pfx}shoe_tongue_vis", mujoco.mjtGeom.mjGEOM_BOX, [-0.018, 0.0, 0.076], [0.007, 0.026, 0.012], olive_dark)

    s_cen = body.add_site()
    s_cen.name = f"{pfx}obj_center_site"
    s_cen.pos = [0.0, 0.0, 0.042]
    s_cen.size = [0.006, 0.006, 0.006]
    s_cen.rgba = [0.95, 0.25, 0.25, 0.35]
    s_cen.group = 4

    s_cav = body.add_site()
    s_cav.name = f"{pfx}shoe_collar_cavity_site"
    s_cav.type = mujoco.mjtGeom.mjGEOM_BOX
    s_cav.pos = [-0.060, 0.0, 0.056]
    s_cav.size = [0.036, 0.028, 0.028]
    s_cav.rgba = [0.15, 0.80, 0.85, 0.30]
    s_cav.group = 4

  elif spec.family == "box":
    # 70 x 70 x 110 mm reference box (250 g, mu=0.55)
    _add_col_geom(
        body, f"{pfx}box_body_col", mujoco.mjtGeom.mjGEOM_BOX,
        [0.0, 0.0, 0.055], [0.035, 0.035, 0.055], total_mass, fric, [0.20, 0.75, 0.35, 0.50],
    )
    _add_vis_geom(
        body, f"{pfx}box_body_vis", mujoco.mjtGeom.mjGEOM_BOX,
        [0.0, 0.0, 0.055], [0.035, 0.035, 0.055], [0.76, 0.58, 0.38, 1.0],
    )
    _add_vis_geom(
        body, f"{pfx}box_band_vis", mujoco.mjtGeom.mjGEOM_BOX,
        [0.0, 0.0, 0.055], [0.0355, 0.0355, 0.015], [0.16, 0.52, 0.62, 1.0],
    )
    s_cen = body.add_site()
    s_cen.name = f"{pfx}obj_center_site"
    s_cen.pos = [0.0, 0.0, 0.055]
    s_cen.size = [0.006, 0.006, 0.006]
    s_cen.rgba = [0.95, 0.25, 0.25, 0.35]
    s_cen.group = 4

  return body_name

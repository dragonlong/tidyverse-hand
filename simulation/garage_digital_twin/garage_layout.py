"""True 2-car garage layout (v4) calibrated to all current photos + measurements.

True Garage Compass Frame (matching wide front photo 1d870d75.jpg looking NORTH):
  +Y (North Wall, y = +3.00 m):
      House door -> Water heater -> Narrow metal shelf -> Husky #2 (Left, 1.96 m)
      -> Husky #1 (Right, 1.96 m) side-by-side flush to NE corner!
  +X (East Wall, x = +2.60 m, going North -> South):
      Husky #1 depth (0.61 m) -> Small 4-tier parts shelf -> Long narrow Autonomous
      standing desk (EXACT 199.5 cm x 60 cm under black slatwall) -> Black shoe
      shelf / coat rack -> 3D printer tent -> Green bike & trash bins!
  -Y (South Wall, y = -3.00 m):
      2-Car Garage Door (open to driveway).
  -X (West Half, x in [-3.00, -0.30], width 2.70 m):
      RESERVED FOR ROOMMATE'S BMW SEDAN (4.75m x 1.85m backed into left bay +
      ~70 cm door-swing & walk-around buffer up to the center floor expansion joint
      at x = -0.30 m!). Zero robotics gear may cross West of x = -0.30 m.
"""

from __future__ import annotations

import dataclasses
import math


# True 2-car garage dimensions (5.60 m W x 6.00 m D)
WALL_WEST_X = -3.00
WALL_EAST_X = 2.60
WALL_NORTH_Y = 3.00
WALL_SOUTH_Y = -3.00
WALL_HEIGHT = 2.75

# Concrete center floor expansion joint separating BMW 330e bay (West) & Lab bay (East)
BMW_LINE_X = -0.30

# Roommate's BMW 330e (G20 PHEV sedan: 4.713m L x 1.827m W body, 2.068m w/ mirrors, 1.445m H)
# Backed into West bay (20 cm off West wall x=-3.00 -> x in [-2.80, -0.97], mirror tip at -0.85 m)
# Leaves ~67 cm driver-door swing & front-left J1772 charge-port clearance to x=-0.30!
BMW_X = -1.89
BMW_Y = -0.58            # spans y in [-2.94, +1.78] -> ~59 cm walkway behind trunk to Husky #2!
BMW_W = 1.83
BMW_L = 4.71
BMW_H = 1.45

# Both 77" (1.96 m) Husky 5-tier welded racks ALREADY side-by-side on North Wall!
HUSKY_W = 1.96
HUSKY_DEPTH = 0.61
HUSKY_HEIGHT = 1.98
HUSKY1_X = 1.58          # Right Husky: x in [+0.60, +2.56]
HUSKY2_X = -0.40         # Left Husky:  x in [-1.38, +0.58] (directly in front of sprinkler pipes)
HUSKY_Y = WALL_NORTH_Y - HUSKY_DEPTH * 0.5 - 0.02  # y = +2.675 (front edge y = +2.37)

HUSKY_TIER_ZS = {
    1: 0.14,   # Bottom shelf
    2: 0.58,   # Tier 2 (recommended for 8-GPU server + White PC tower)
    3: 1.06,   # Tier 3
    4: 1.48,   # Tier 4
    5: 1.88,   # Tier 5
}

# EXACT measured Autonomous standing desk on East Wall under black slatwall!
DESK_LEN = 1.995         # 199.5 cm along Y
DESK_DEPTH = 0.60        # 60.0 cm along X
DESK_X = WALL_EAST_X - DESK_DEPTH * 0.5 - 0.02  # x = +2.28 (front edge x = +1.98)
DESK_Y = 0.48            # spans y in [-0.52, +1.48]

# Wooden command desk (1.36 m x 0.66 m)
WOOD_DESK_W = 1.36
WOOD_DESK_D = 0.66

# Exact IKEA Soderhamn corner modular sofa (0.99 m x 0.99 m x 0.83 m)
SOFA_W = 0.99
SOFA_D = 0.99
SOFA_H = 0.83

# Compact 2-seater charcoal loveseat sofa beside orange desk (1.22 m x 0.70 m x 0.76 m; photo IMG_8154)
LOVESEAT_W = 1.22
LOVESEAT_D = 0.70
LOVESEAT_H = 0.76

# 8-GPU 4U Server (76 cm L x 44 cm W x 21 cm H)
SERVER_L = 0.76
SERVER_W = 0.44
SERVER_H = 0.21

# Dedicated Robot Calibration & Test Arena bounds per layout option (all strictly East of x = -0.30!)
# Option 1 (CURRENT REAL SETUP - Face Side West!): x in [-0.20, +1.90] (2.10m W) x y in [-1.05, +2.05] (3.10m D = 6.51 m^2)
# Option 0 (Face Outside / Open Garage Door):       x in [-0.20, +1.90] (2.10m W) x y in [-0.95, +2.05] (3.00m D = 6.30 m^2)
# Option 2 (Face Side East — East Wall Power):      x in [-0.20, +1.90] (2.10m W) x y in [-0.95, +2.05] (3.00m D = 6.30 m^2)
ARENA_CENTER_XY = (0.85, 0.50)
ARENA_HALF_W = 1.05      # 2.10 m wide (x in [-0.20, +1.90], 10 cm East of BMW line!)
ARENA_HALF_D = 1.55      # 3.10 m deep in Option 1 (y in [-1.05, +2.05])


def arena_bounds_for_layout(south_layout: int) -> tuple[float, float, float, float]:
  """Returns (center_x, center_y, half_w, half_d) for the empty center debugging arena."""
  if south_layout == 1:
    return (0.85, 0.50, 1.05, 1.55)   # 2.10 m x 3.10 m = 6.51 m^2 (Face Side West - Real Setup!)
  return (0.85, 0.55, 1.05, 1.50)     # 2.10 m x 3.00 m = 6.30 m^2 (Face Outside or Side East)

VIVE_TRIPOD_H = 2.18
NUM_STAGES = 6


@dataclasses.dataclass(frozen=True)
class Pose6D:
  """Position (m) + intrinsic ZYX Euler angles (roll, pitch, yaw in degrees)."""

  x: float
  y: float
  z: float
  roll: float = 0.0
  pitch: float = 0.0
  yaw: float = 0.0


@dataclasses.dataclass(frozen=True)
class StageInfo:
  """Human-readable title and action checklist for each stage from current state."""

  index: int
  short_name: str
  title: str
  summary: str
  steps: tuple[str, ...]


STAGES: tuple[StageInfo, ...] = (
    StageInfo(
        index=0,
        short_name="0: Real Now",
        title="Stage 0: Real Current Garage (Sideways-West Desk + 4 Live Vive Stations)",
        summary="Exact 1:1 digital twin of your latest photos (IMG_8154-8156): Sideways-West orange desk, 4 Vive tripods & unveiled DragonBot!",
        steps=(
            "Orange/wood desk is Face Sideways West (yaw=+90 deg) w/ White PC tucked under South end & charcoal loveseat behind it.",
            "All 4 HTC Vive Base Stations are deployed: 2x bronze camera tripods (SW @ 1.38m, NW @ 1.45m) + 2x tall black tripods (NE @ 1.82m, SE @ 1.88m).",
            "DragonBot is unveiled in front of the 199.5cm x 60cm grey desk (white 3-tier cart tucked underneath; yellow towel over 8-GPU server on Husky #1 Tier 1).",
            "IKEA Soderhamn corner sofa + grey side table (Piper arm) sit in the NW corner; white table w/ lamps sits by the East printer tent.",
        ),
    ),
    StageInfo(
        index=1,
        short_name="1: Rack Gear",
        title="Stage 1: Lift 8-GPU Server & Consolidate Center Tables onto Husky Racks",
        summary="Clear the center floor by loading heavy compute & gear vertically onto Husky #1 and #2.",
        steps=(
            "Lift 8-GPU server from Husky #1 bottom shelf up to Tier 2 (58cm + 3/4-in birch plywood pad); set White PC Tower beside it.",
            "Move Bambu A1 Mini blue acrylic enclosure onto Husky #2 Tier 2 (off floor, clear of BMW trunk & out of Vive IR!).",
            "Roll the white 3-tier cart under the 199.5cm x 60cm standing desk; move Piper arm onto the standing desk.",
            "Remove empty white table & grey side table from the central floor (fold/store or dock neatly in South lounge).",
        ),
    ),
    StageInfo(
        index=2,
        short_name="2: Sofa+Desk",
        title="Stage 2: Zone South Bay — Face Outside (Open Garage Door) or Side!",
        summary="Orient both your wooden desk chair and IKEA corner sofa toward the open garage door (or sideways), strictly East of BMW.",
        steps=(
            "Face Outside (default): Place wooden monitor desk near the South opening facing out (-Y) so you sit looking straight outside with zero monitor glare!",
            "Or toggle 'Face Side (East)': Desk faces East wall with the open garage door on your right and DragonBot's arena on your left.",
            "Rotate the 1m x 1m IKEA Soderhamn corner sofa (L-backs on BMW line & arena side) so it opens toward the sunny garage door!",
            "Fold/remove the now-empty white metal table so your chair and sofa have wide-open legroom.",
        ),
    ),
    StageInfo(
        index=3,
        short_name="3: Vive 4x",
        title="Stage 3: Place All 4 HTC Vive Base Stations (Zero BMW Intrusion!)",
        summary="Keep your 2 East-Wall tripods and add 2 West-side stations safely East of the BMW door-swing line.",
        steps=(
            "Keep your 2 existing East-Wall tripods (NE by parts shelf, SE by shoe shelf), raised to 2.18m & pitched -30 deg.",
            "Station 3 (NW): Clamp directly to the Husky #1/#2 steel upright post (x=+0.58, y=+2.32) or tight tripod—0 floor legs near BMW!",
            "Station 4 (SW): Place along the expansion line just north of the IKEA sofa (x=-0.18, y=-0.65)—100% East of BMW door swing!",
            "Mount Vive Trackers on: (1) DragonBot base, (2) YAM wrist, (3) East-Wall shoe shelf, (4) desk calibration wand.",
        ),
    ),
    StageInfo(
        index=4,
        short_name="4: Unveil",
        title="Stage 4: Tape BMW Safety Boundary & Roll Out DragonBot",
        summary="Mark the concrete expansion joint, uncover DragonBot, and dock it at the 199.5cm x 60cm workbench.",
        steps=(
            "Lay high-visibility yellow/green floor tape along the center expansion joint (x=-0.30m) as the BMW virtual safety fence.",
            "Remove the yellow striped dust towel from DragonBot (under the wooden desk) and stow on Husky #1 Tier 4.",
            "Roll DragonBot to its Parking / Charging Dock right beside the 199.5cm x 60cm Autonomous standing desk.",
            "Verify zero loose cables across the epoxy floor and check BMW door clearance (~62 cm to expansion joint).",
        ),
    ),
    StageInfo(
        index=5,
        short_name="5: Calibrate",
        title="Stage 5: Dedicated 2.1m x 2.5m Vive-Tracked Calibration Arena Ready!",
        summary="5.25 m^2 dedicated arena with 4/4 Vive tracking, East-Wall shoe-shelf access, and 100% protected BMW bay.",
        steps=(
            "Dedicated 2.10m x 2.50m (5.25 m^2) arena strictly inside your East half—never encroaches on roommate's BMW!",
            "Click 'Run DragonBot Calibration Sweep' to preview holonomic square + 360 yaw + East-Wall shoe-shelf approach.",
            "View and teleop live from either the 199.5cm x 60cm standing desk or the South-East wooden monitor desk.",
            "Later server stage: add heavy UPS on Husky #1 Tier 1 directly below the 8-GPU server + switch/PDU on Tier 3.",
        ),
    ),
)


def euler_deg_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> list[float]:
  """Converts intrinsic ZYX Euler angles (degrees) to MuJoCo [w, x, y, z]."""
  r = math.radians(roll_deg) * 0.5
  p = math.radians(pitch_deg) * 0.5
  y = math.radians(yaw_deg) * 0.5
  cr, sr = math.cos(r), math.sin(r)
  cp, sp = math.cos(p), math.sin(p)
  cy, sy = math.cos(y), math.sin(y)
  return [
      cr * cp * cy + sr * sp * sy,
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
  ]


def _slerp_quat(q0: list[float], q1: list[float], t: float) -> list[float]:
  dot = sum(a * b for a, b in zip(q0, q1))
  if dot < 0.0:
    q1 = [-b for b in q1]
    dot = -dot
  if dot > 0.9995:
    res = [a + t * (b - a) for a, b in zip(q0, q1)]
    norm = math.sqrt(sum(c * c for c in res)) or 1.0
    return [c / norm for c in res]
  theta_0 = math.acos(max(-1.0, min(1.0, dot)))
  sin_0 = math.sin(theta_0)
  s0 = math.sin((1.0 - t) * theta_0) / sin_0
  s1 = math.sin(t * theta_0) / sin_0
  return [s0 * a + s1 * b for a, b in zip(q0, q1)]


def smoothstep(t: float) -> float:
  t = max(0.0, min(1.0, t))
  return t * t * (3.0 - 2.0 * t)


def interpolate_pose(p0: Pose6D, p1: Pose6D, alpha: float) -> tuple[list[float], list[float]]:
  s = smoothstep(alpha)
  pos = [p0.x + s * (p1.x - p0.x), p0.y + s * (p1.y - p0.y), p0.z + s * (p1.z - p0.z)]
  return pos, _slerp_quat(euler_deg_to_quat(p0.roll, p0.pitch, p0.yaw), euler_deg_to_quat(p1.roll, p1.pitch, p1.yaw), s)


def vive_station_poses(south_layout: int = 1, stage: int = 0) -> list[tuple[str, float, float, float, float, str]]:
  """Returns (name, x, y, yaw_deg, height_m, tripod_style) for all 4 HTC Vive Base Stations.

  Stage 0 matches exact real positions & heights from photos IMG_8154, IMG_8155, IMG_8156:
    - vive_station_1 (NE): Tall black tripod by small parts shelf (x=1.98, y=1.84, H=1.82m)
    - vive_station_2 (SE): Tall black tripod by shoe shelf & floor lamp (x=1.92, y=-1.32, H=1.88m)
    - vive_station_3 (NW): Bronze camera tripod in front of Husky #1 (x=0.76, y=1.86, H=1.45m)
    - vive_station_4 (SW): Bronze camera tripod by NW corner of orange desk (x=-0.10, y=-0.68, H=1.38m)
  Stage 3+ elevates all 4 tripods to optimal 2.15m overhead height for zero-occlusion full-arena tracking.
  """
  cx, cy, _, _ = arena_bounds_for_layout(south_layout)
  if stage <= 2:
    # Exact real-world tripod locations & heights from photos IMG_8154-8156!
    specs = [
        ("vive_station_1", 1.98, 1.84, 1.82, "black"),   # NE: tall black tripod by small parts shelf
        ("vive_station_2", 1.92, -1.32, 1.88, "black"),  # SE: tall black tripod by shoe shelf & lamp
        ("vive_station_3", 0.76, 1.86, 1.45, "bronze"),  # NW: bronze tripod in front of Husky #1
        ("vive_station_4", -0.10, -0.68, 1.38, "bronze"),  # SW: bronze tripod by orange desk NW corner
    ]
  else:
    # Optimized elevated overhead positions (all 4 @ 2.15m, wider perimeter)
    sw_y = -1.05 if south_layout == 1 else -0.90
    se_y = -1.32 if south_layout == 1 else -1.05
    specs = [
        ("vive_station_1", 1.96, 2.02, 2.15, "black"),
        ("vive_station_2", 1.94, se_y, 2.15, "black"),
        ("vive_station_3", 0.58, 2.24, 2.15, "bronze"),
        ("vive_station_4", -0.14, sw_y, 2.15, "bronze"),
    ]
  return [(n, x, y, math.degrees(math.atan2(cy - y, cx - x)), h, st) for n, x, y, h, st in specs]


def compute_stage_layout(
    stage: int,
    south_layout: int = 1,
    server_tier: int = 2,
    show_towel: bool = False,
) -> dict[str, Pose6D]:
  """Computes exact 6-DoF target poses for all movable mocap bodies across Stages 0..5.

  Stage 0 reflects the exact real garage shown in IMG_8154, IMG_8155, IMG_8156:
    - Orange/wood desk ALREADY Face Sideways West (yaw=+90 deg) w/ White PC underneath
    - Charcoal 2-seater loveseat tucked SE behind the orange desk
    - All 4 HTC Vive Base Stations ALREADY deployed & tracking!
    - DragonBot ALREADY unveiled in front of the 199.5cm x 60cm grey standing desk!
  """
  stage = max(0, min(NUM_STAGES - 1, int(stage)))

  # 1. Autonomous 199.5 cm x 60 cm standing desk top height (East wall; 36.2 in = 0.920 m surface -> z_center = 0.902)
  desk_z = 0.902 if stage == 0 else (0.95 if stage == 1 else 0.78)

  # 2. 8-GPU Server (Stage 0: Husky #1 Tier 1 w/ yellow towel draped on top -> Stage 1+: Tier 2 w/ birch pad)
  tier_z = HUSKY_TIER_ZS.get(server_tier, HUSKY_TIER_ZS[2])
  if stage == 0:
    gpu_server = Pose6D(HUSKY1_X - 0.12, HUSKY_Y, HUSKY_TIER_ZS[1] + 0.02 + SERVER_H * 0.5, yaw=0.0)
  else:
    gpu_server = Pose6D(HUSKY1_X - 0.35, HUSKY_Y, tier_z + 0.026 + SERVER_H * 0.5, yaw=0.0)

  # 3. White PC Tower Case (Stage 0: ALREADY tucked under South end of Sideways-West orange desk, photo IMG_8154!)
  if stage == 0:
    white_pc = Pose6D(0.18, -2.30, 0.24, yaw=90.0)
  elif stage <= 2 and south_layout == 1:
    white_pc = Pose6D(0.18, -2.30, 0.24, yaw=90.0)
  else:
    white_pc = Pose6D(HUSKY1_X + 0.56, HUSKY_Y, tier_z + 0.026 + 0.24, yaw=0.0)

  # 4. Bambu A1 Mini in Blue Acrylic Enclosure (Husky #2 Tier 1 -> Tier 2)
  if stage == 0:
    printer_enclosure = Pose6D(HUSKY2_X + 0.32, HUSKY_Y, HUSKY_TIER_ZS[1] + 0.02, yaw=0.0)
  else:
    printer_enclosure = Pose6D(HUSKY2_X + 0.32, HUSKY_Y, HUSKY_TIER_ZS[2] + 0.02, yaw=0.0)

  # 5. White Metal Table (ALREADY moved beside East printer tent holding lamps, photo IMG_8156!)
  white_table = Pose6D(1.82, -1.78, 0.0, yaw=90.0)

  # 6. Small Grey Side Table (Stage 0: beside IKEA corner sofa in NW holding Piper arm -> Stage 1+: cleared)
  if stage == 0:
    grey_side_table = Pose6D(0.84, 1.32, 0.0, yaw=0.0)
  else:
    grey_side_table = Pose6D(2.24, 1.52, -5.0, yaw=0.0)

  # 7. White 3-Tier Rolling Cart (tucked under center of 199.5cm standing desk right beside DragonBot, photo IMG_8159!)
  rolling_cart = Pose6D(DESK_X - 0.02, DESK_Y + 0.14, 0.0, yaw=90.0)

  # 8 & 9. Orange/Wood Desk (Face Sideways West!) + Office Chair + IKEA Corner Sofa + Charcoal Loveseat + Stool
  if stage == 0:
    # Exact real current state from IMG_8154, IMG_8155, IMG_8156:
    wood_desk = Pose6D(0.16, -1.78, 0.0, yaw=90.0)      # Face Sideways West (monitor on SW, laptop center, kb NW!)
    office_chair = Pose6D(0.84, -1.76, 0.0, yaw=90.0)   # Chair on East side facing West (-X)
    loveseat = Pose6D(0.92, -2.54, 0.0, yaw=180.0)      # Compact charcoal 2-seater loveseat South of desk!
    sofa = Pose6D(0.28, 1.66, 0.0, yaw=-90.0)           # IKEA Soderhamn corner sofa in NW corner near Husky #1
    wood_stool = Pose6D(0.26, 0.85, -5.0, yaw=0.0)
  else:
    if south_layout == 1:
      # OPTION 1 (REAL ADOPTED LAYOUT — Face Sideways West! 2.10m x 3.10m = 6.51 m^2 open arena!):
      wood_desk = Pose6D(0.16, -1.78, 0.0, yaw=90.0)
      office_chair = Pose6D(0.84, -1.76, 0.0, yaw=90.0)
      loveseat = Pose6D(0.96, -2.56, 0.0, yaw=180.0)
      # Move NW IKEA corner sofa out of the robot arena so the full 2.10m x 3.10m center is clear!
      sofa = Pose6D(0.28, 1.66, -5.0 if stage >= 2 else 0.0, yaw=-90.0)
      wood_stool = Pose6D(0.26, 0.85, -5.0, yaw=0.0)
    elif south_layout == 0:
      # OPTION 0 (Alternate — Face Straight Outside -Y! 2.10m x 3.00m = 6.30 m^2):
      wood_desk = Pose6D(1.22, -2.44, 0.0, yaw=180.0)
      office_chair = Pose6D(1.22, -1.72, 0.0, yaw=180.0)
      sofa = Pose6D(0.23, -1.52, 0.0, yaw=-90.0)
      loveseat = Pose6D(0.96, -2.56, -5.0, yaw=180.0)
      wood_stool = Pose6D(0.16, -2.42, 0.0, yaw=0.0)
    else:
      # OPTION 2 (Alternate — Face Sideways East +X! 2.10m x 3.00m = 6.30 m^2):
      wood_desk = Pose6D(1.48, -2.18, 0.0, yaw=-90.0)
      office_chair = Pose6D(0.82, -2.18, 0.0, yaw=-90.0)
      sofa = Pose6D(0.23, -1.52, 0.0, yaw=-90.0)
      loveseat = Pose6D(0.96, -2.56, -5.0, yaw=180.0)
      wood_stool = Pose6D(0.23, -2.42, 0.0, yaw=0.0)

  # 10. Yellow/Teal Striped Dust Towel (ALREADY removed from DragonBot & draped over 8-GPU server in IMG_8155!)
  rx0, ry0, rth0 = compute_robot_target(0, south_layout=south_layout)
  if show_towel:
    robot_towel = Pose6D(rx0, ry0, 0.0, yaw=math.degrees(rth0))
  else:
    robot_towel = Pose6D(HUSKY1_X, HUSKY_Y, -5.0, yaw=0.0)

  # 11. ALL 4 HTC Vive Base Stations on Tripods — ALREADY LIVE IN STAGE 0!
  vive_poses: dict[str, Pose6D] = {}
  for vname, vx, vy, vyaw, _, _ in vive_station_poses(south_layout, stage=stage):
    vive_poses[vname] = Pose6D(vx, vy, 0.0, yaw=vyaw)

  # External HTC Vive Trackers (2 trackers visible on grey standing desk in IMG_8155 + 1 on shoe shelf!)
  vive_tracker_shelf = Pose6D(WALL_EAST_X - 0.18, -0.98, 0.74, yaw=0.0)
  vive_tracker_wand = Pose6D(DESK_X - 0.08, DESK_Y + 0.12, desk_z + 0.03, yaw=0.0)

  res = {
      "desk_top": Pose6D(DESK_X, DESK_Y, desk_z, yaw=0.0),
      "gpu_server": gpu_server,
      "white_pc": white_pc,
      "printer_enclosure": printer_enclosure,
      "white_table": white_table,
      "grey_side_table": grey_side_table,
      "rolling_cart": rolling_cart,
      "sofa": sofa,
      "loveseat": loveseat,
      "wood_stool": wood_stool,
      "wood_desk": wood_desk,
      "office_chair": office_chair,
      "robot_towel": robot_towel,
      "vive_tracker_shelf": vive_tracker_shelf,
      "vive_tracker_wand": vive_tracker_wand,
  }
  res.update(vive_poses)
  return res


def compute_robot_target(stage: int, south_layout: int = 1) -> tuple[float, float, float]:
  """Returns DragonBot base target (x, y, theta_rad) for a given stage & layout."""
  if stage <= 3:
    # Vive-measured parking pose (IMG_8159 + Tracker 2 @ front-left corner [1.461, 0.607, 0.406]m):
    # Facing North (+Y, +90 deg) parallel to the 199.5cm East standing desk!
    return (1.66, 0.40, math.pi * 0.5)
  if stage == 4:
    return (1.56, 0.48, math.pi * 0.5)
  cx, cy, _, _ = arena_bounds_for_layout(south_layout)
  return (cx, cy, 0.0)


def compute_spatial_metrics(
    stage: int,
    south_layout: int = 0,
    server_tier: int = 2,
    robot_xy: tuple[float, float] = (1.66, 0.40),
) -> dict[str, object]:
  """Computes real-time arena dimensions, BMW 330e buffer, Vive & server status."""
  bmw_right_edge = BMW_X + BMW_W * 0.5  # -0.975 m (body); mirror tip -0.855 m
  bmw_buffer_cm = (BMW_LINE_X - bmw_right_edge) * 100.0  # ~67.5 cm driver-door + PHEV charge clearance!
  acx, acy, ahw, ahd = arena_bounds_for_layout(south_layout)

  if stage == 0:
    robot_trapped = False
    clear_w = 1.65
    clear_d = 1.85
    min_clearance_cm = 38.0
  else:
    robot_trapped = False
    x_min = acx - ahw
    x_max = acx + ahw
    y_min = acy - ahd
    y_max = acy + ahd
    clear_w = x_max - x_min
    clear_d = y_max - y_min
    rx, ry = robot_xy
    robot_r = 0.38  # Full circumradius of real 550mm x 510mm TidyBot2 Kinova frame (hypot(0.275, 0.255)=0.375m)
    dists = [rx - x_min - robot_r, x_max - rx - robot_r, y_max - ry - robot_r, ry - y_min - robot_r]
    min_clearance_cm = max(0.0, min(dists) * 100.0)

  tier_z = HUSKY_TIER_ZS.get(server_tier, HUSKY_TIER_ZS[2])
  if stage == 0:
    server_status = "Husky #1 Tier 1 (w/ yellow towel draped on top)"
  else:
    server_status = f"Husky #1 Tier {server_tier} (z={tier_z:.2f}m + birch pad) | 0 overhang"

  if stage <= 2:
    vive_status = "4/4 Live Stations Active (2x Bronze SW/NW 1.4m + 2x Black NE/SE 1.85m)"
  else:
    vive_status = "4/4 Stations @ 2.15m (-30 deg) | 0 BMW 330e overlap"

  if stage == 0:
    sofa_status = "Side-West Desk + Charcoal Loveseat SE + IKEA Sofa NW (real setup)"
  elif south_layout == 1:
    sofa_status = "Opt 1 (Real): Face Side West | Loveseat SE | 6.51 m^2 arena"
  elif south_layout == 0:
    sofa_status = "Opt 0: Face Outside (-Y open door!) | Sofa SE | 6.30 m^2 arena"
  else:
    sofa_status = "Opt 2: Face Side East (door on right!) | Sofa SE | 6.30 m^2 arena"

  desk_z = 0.92 if stage == 0 else (0.95 if stage == 1 else 0.78)

  return {
      "robot_trapped": robot_trapped,
      "clear_arena_w_m": clear_w,
      "clear_arena_d_m": clear_d,
      "clear_arena_area_m2": clear_w * clear_d,
      "bmw_buffer_cm": bmw_buffer_cm,
      "min_robot_clearance_cm": min_clearance_cm,
      "desk_height_m": desk_z,
      "server_status": server_status,
      "vive_status": vive_status,
      "sofa_status": sofa_status,
  }

"""Shared MuJoCo Studio Event/Snapshot messages for the Garage Digital Twin (v4)."""

from __future__ import annotations

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class GarageConfigSnapshot(messages.Snapshot):
  """UI -> sim: layout configuration & stage selection."""

  stage: int = 0
  south_layout: int = 1           # 1 = Face Side West (Real Setup!), 0 = Face Outside, 2 = Face Side East
  server_tier: int = 2            # 1 (0.14m current), 2 (0.58m recommended), 3 (1.06m)
  show_bmw: bool = True           # Show roommate's BMW sedan + door-opening safety buffer
  show_zones: bool = True         # Floor zones (BMW bay, safety line, robot arena, dock)
  show_vive_fov: bool = True      # HTC Vive 4-station IR sightlines & tracking volume
  show_towel: bool = False        # Towel already removed from DragonBot (draped on 8-GPU server)
  smooth_transition: bool = True  # Animate furniture smoothly between stages


@dataclasses.dataclass(frozen=True)
class SetStageEvent(messages.Event):
  """UI -> sim: jump or transition to a specific rearrangement stage (0..5)."""

  stage: int = 0


@dataclasses.dataclass(frozen=True)
class ToggleTourEvent(messages.Event):
  """UI -> sim: start or stop automatic step-by-step rearrangement tour (0 -> 5)."""


@dataclasses.dataclass(frozen=True)
class ToggleCalibrationSweepEvent(messages.Event):
  """UI -> sim: run/stop DragonBot calibration sweep inside the Vive-tracked arena."""


@dataclasses.dataclass(frozen=True)
class ManualBaseTwist(messages.Snapshot):
  """UI -> sim: manual holonomic base Twist (vx, vy, wz) for testing DragonBot."""

  vx: float = 0.0
  vy: float = 0.0
  wz: float = 0.0


@dataclasses.dataclass(frozen=True)
class GarageTelemetry(messages.Snapshot):
  """sim -> UI: live rearrangement progress, BMW clearance, Vive & robot state."""

  stage: int = 0
  target_stage: int = 0
  stage_title: str = "Stage 0: Current Garage (Right Now)"
  transition_pct: float = 100.0
  tour_running: bool = False
  calib_running: bool = False
  calib_phase: str = "UNDER WOOD DESK"
  sim_time: float = 0.0
  robot_trapped: bool = True
  clear_arena_w_m: float = 0.0
  clear_arena_d_m: float = 0.0
  clear_arena_area_m2: float = 0.0
  bmw_buffer_cm: float = 0.0
  min_robot_clearance_cm: float = 0.0
  desk_height_m: float = 0.84
  server_status: str = "Husky #1 Tier 1 (bottom floor level)"
  vive_status: str = "2/4 East-Wall stations only"
  sofa_status: str = "Blocking center floor in front of Husky racks"
  base_x: float = 1.48
  base_y: float = -1.60
  base_th_deg: float = 90.0


@dataclasses.dataclass(frozen=True)
class ViveSourceSnapshot(messages.Snapshot):
  """UI -> sim: live HTC Vive tracking input mode & visualization options."""

  source: str = "direct_usb"      # "direct_usb", "udp", "mock_desk", "mock_dual", "off"
  drive_robot_base: bool = False  # Drive DragonBot base from fused 2-tracker (or 1-tracker) pose
  show_live_trail: bool = True    # Show 3D breadcrumb trail behind Tracker 0
  show_live_lh: bool = True       # Show solved Base Station 2.0 markers
  yaw_offset_deg: float = 0.0     # Fine Z-yaw rotation aligning libsurvive -> Garage frame


@dataclasses.dataclass(frozen=True)
class ViveAnchorEvent(messages.Event):
  """UI -> sim: 1-click coordinate anchor or save calibration."""

  action: str = "wood_desk"       # "wood_desk", "arena_center", "dragonbot_base", "reset", "save_calib", "clear_trail"


@dataclasses.dataclass(frozen=True)
class ViveTrackerTelemetry:
  """Single live HTC Vive tracker reading in Garage coordinates."""

  name: str = ""
  serial: str = ""
  tracking_valid: bool = False
  x: float = 0.0
  y: float = 0.0
  z: float = 0.0
  roll_deg: float = 0.0
  pitch_deg: float = 0.0
  yaw_deg: float = 0.0
  hz: float = 0.0
  battery_pct: int = 0
  charging: bool = False


@dataclasses.dataclass(frozen=True)
class ViveTelemetrySnapshot(messages.Snapshot):
  """sim -> UI: live HTC Vive status, tracker 6-DOF poses, and 2-tracker base fusion."""

  source: str = "direct_usb"
  status: str = "Initializing libsurvive..."
  anchor_name: str = "auto_wood_desk"
  yaw_offset_deg: float = 0.0
  drive_robot_base: bool = False
  num_lighthouses: int = 0
  trackers: tuple[ViveTrackerTelemetry, ...] = ()
  base_valid: bool = False
  base_mode: str = "NONE"
  base_x: float = 0.0
  base_y: float = 0.0
  base_yaw_deg: float = 0.0
  baseline_measured_cm: float = 0.0
  baseline_err_mm: float = 0.0
  calib_saved_msg: str = ""

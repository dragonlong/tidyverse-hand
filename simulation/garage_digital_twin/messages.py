"""Shared MuJoCo Studio Event/Snapshot messages for the Garage Digital Twin (v4)."""

from __future__ import annotations

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class GarageConfigSnapshot(messages.Snapshot):
  """UI -> sim: layout configuration & stage selection."""

  stage: int = 0
  south_layout: int = 0           # 0 = Sofa SW + Wood Desk SE (Recommended), 1 = Wood Desk SW + Sofa SE
  server_tier: int = 2            # 1 (0.14m current), 2 (0.58m recommended), 3 (1.06m)
  show_bmw: bool = True           # Show roommate's BMW sedan + door-opening safety buffer
  show_zones: bool = True         # Floor zones (BMW bay, safety line, robot arena, dock)
  show_vive_fov: bool = True      # HTC Vive 4-station IR sightlines & tracking volume
  show_towel: bool = True         # Yellow striped dust towel over DragonBot in Stages 0-3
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

"""Shared immutable Event and Snapshot messages for the DragonBot Workspace Explorer."""

from __future__ import annotations

from dataclasses import dataclass, field
from mujoco.studio import messages


@dataclass(frozen=True)
class SetViewConfigEvent(messages.Event):
  slice_mode: str          # "3d_shell" | "xz_slice" | "xy_slice"
  slice_z_m: float         # height for xy_slice (0.04 .. 1.15 m)
  slice_y_m: float         # lateral offset for xz_slice (-0.50 .. +0.50 m)
  show_safe: bool
  show_self_cut: bool
  show_floor_cut: bool
  show_sphere_ref: bool
  show_floor_rings: bool


@dataclass(frozen=True)
class SetProbeTargetEvent(messages.Event):
  target_xyz: tuple[float, float, float]
  pitch_deg: float
  roll_deg: float
  yaw_deg: float
  floor_clearance_mm: float


@dataclass(frozen=True)
class WorkspaceSnapshot(messages.Snapshot):
  slice_mode: str = "xz_slice"
  slice_z_m: float = 0.08
  slice_y_m: float = 0.0
  show_safe: bool = True
  show_self_cut: bool = True
  show_floor_cut: bool = True
  show_sphere_ref: bool = True
  show_floor_rings: bool = True

  target_xyz: list[float] = field(default_factory=lambda: [0.62, 0.0, 0.15])
  pitch_deg: float = 45.0
  roll_deg: float = 0.0
  yaw_deg: float = 0.0
  floor_clearance_mm: float = 15.0

  probe_status: str = "SAFE"     # SAFE | FLOOR_CUT | SELF_COLLIDE | OUT_OF_REACH
  probe_detail: str = ""
  ik_pos_err_mm: float = 0.0
  ik_rot_err_deg: float = 0.0
  min_clearance_mm: float = 50.0
  arm_q: list[float] = field(default_factory=lambda: [0.0] * 6)
  bumper_dist_cm: float = 34.5

  # Summary metrics from calibrated workspace cache
  shoulder_pos: list[float] = field(default_factory=lambda: [0.135, 0.016, 0.489])
  max_radius_m: float = 0.837
  safe_vox_count: int = 0
  self_vox_count: int = 0
  floor_vox_count: int = 0
  slice_x_min: float = 0.0
  slice_x_max: float = 0.0
  slice_y_min: float = 0.0
  slice_y_max: float = 0.0
  slice_z_min: float = 0.0
  slice_z_max: float = 0.0

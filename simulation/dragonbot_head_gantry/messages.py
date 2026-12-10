"""Shared immutable Event and Snapshot messages for the DragonCrane v2.1 2-DOF Head Studio viewer."""

from __future__ import annotations

from dataclasses import dataclass
from mujoco.studio import messages


@dataclass(frozen=True)
class SetHeadControlEvent(messages.Event):
  pan_deg: float          # -90 .. +90 deg (+ = left, - = right)
  tilt_deg: float         # -15 .. +68 deg (+ = down, - = up)
  auto_demo: bool         # True = smooth continuous 2-DOF demo sweep
  arm_pose: str           # "home" | "unfold" | "floor_shoe" | "shelf_mid"
  show_fov_cone: bool     # Toggle 64-deg D455 FOV frustum rays
  assembly_mode: bool     # True = Floor Assembly (2x 1220mm rails flat on ground), False = Mounted on DragonBot


@dataclass(frozen=True)
class HeadGantrySnapshot(messages.Snapshot):
  pan_cmd_deg: float = 0.0
  tilt_cmd_deg: float = 50.0
  pan_act_deg: float = 0.0
  tilt_act_deg: float = 50.0
  pan_torque_nm: float = 0.0
  tilt_torque_nm: float = 0.0
  mast_flex_mm: float = 0.0
  auto_demo: bool = False
  arm_pose: str = "unfold"
  show_fov_cone: bool = False
  assembly_mode: bool = True
  collision_ok: bool = True
  collision_note: str = "CLEAR (0 contacts)"
  sim_time_s: float = 0.0
  demo_phase: str = "Floor Assembly (Static Reference)"

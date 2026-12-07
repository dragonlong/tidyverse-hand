"""Snapshot & Event message definitions for the Dragonbot Digital Twin Studio."""

from __future__ import annotations

from dataclasses import dataclass, field
from mujoco.studio import messages


@dataclass
class TwinSnapshot(messages.Snapshot):
  # Connection & safety gate
  bridge_connected: bool = False
  bridge_armed: bool = False
  bridge_estop: bool = False
  bridge_fault: str = ""
  bridge_latency_ms: float = 0.0

  # Arm control & telemetry
  arm_mode: str = "joint"  # "joint" | "cartesian"
  sim_arm_q: list[float] = field(default_factory=lambda: [0.0] * 6)
  target_arm_q: list[float] = field(default_factory=lambda: [0.0] * 6)
  real_arm_q: list[float] = field(default_factory=lambda: [0.0] * 6)
  has_real_arm: bool = False
  max_arm_err_rad: float = 0.0
  ee_pos_base: list[float] = field(default_factory=lambda: [0.20, 0.0, 0.55])
  ee_rpy_deg: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
  ik_pos_err_mm: float = 0.0
  ik_rot_err_deg: float = 0.0

  # Self-collision guard status
  collision_safe: bool = True
  min_clearance_mm: float = 100.0
  collision_msg: str = "CLEAR"
  floor_clearance_mm: float = 25.0

  # Aero Hand control & telemetry
  hand_preset: str = "open"
  hand_sliders: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
  has_real_hand: bool = False
  hand_max_current_ma: float = 0.0
  hand_max_temp_c: float = 0.0

  # Holonomic base & MacBook SpaceMouse HID
  base_pose: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
  base_jog_vel: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
  real_base_vel: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
  sm_connected: bool = False
  sm_name: str = ""
  sm_vel: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
  sm_btn_left: bool = False
  sm_btn_right: bool = False
  sm_enabled: bool = True
  sm_require_deadman: bool = True
  sm_max_xy: float = 0.20
  sm_max_wz: float = 0.60

  # Visualization toggles
  show_camera_frustums: bool = True


@dataclass
class SetArmMode(messages.Event):
  mode: str = "joint"


@dataclass
class SetArmJoints(messages.Event):
  q: list[float] = field(default_factory=lambda: [0.0] * 6)


@dataclass
class StepArmJoint(messages.Event):
  joint_idx: int = 0
  delta_deg: float = 0.0


@dataclass
class SetCartesianTarget(messages.Event):
  pos_base: list[float] = field(default_factory=lambda: [0.20, 0.0, 0.55])
  rpy_deg: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])


@dataclass
class ApplyArmPreset(messages.Event):
  preset: str = "home"


@dataclass
class SetHandPreset(messages.Event):
  preset: str = "open"


@dataclass
class SetHandSliders(messages.Event):
  sliders: list[float] = field(default_factory=lambda: [0.0] * 6)


@dataclass
class SetBaseJog(messages.Event):
  vx: float = 0.0
  vy: float = 0.0
  wz: float = 0.0


@dataclass
class SetFloorClearance(messages.Event):
  clearance_mm: float = 25.0


@dataclass
class BridgeAction(messages.Event):
  action: str = ""  # "connect" | "sync_from_real" | "arm" | "disarm" | "park" | "estop"


@dataclass
class SetSpaceMouseConfig(messages.Event):
  enabled: bool = True
  require_deadman: bool = True
  max_xy: float = 0.20
  max_wz: float = 0.60


@dataclass
class SetShowCameraFrustums(messages.Event):
  show: bool = True

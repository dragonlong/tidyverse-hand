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
  send_arm_real: bool = False      # Default OFF for Stage 2 (Hand-Only); enable explicitly for Stage 3!
  send_hand_real: bool = True
  send_base_real: bool = False     # Default OFF (Base locked out for Stages 0-3)
  real_arm_max_vel: float = 0.40   # rad/s safe cap when armed (0.15..0.55)
  safety_guard_alert: str = ""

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
  finger_floor_clearance_mm: float = 25.0

  # Aero Hand control & telemetry
  hand_preset: str = "open"
  hand_sliders: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
  hand_control_mode: str = "pinch_2dof"  # "pinch_2dof" (DEFAULT!) | "full_5f"
  pinch_open_ref_mm: float = 95.0
  pinch_curr_mm: float = 95.0
  pinch_closure_01: float = 0.0
  dry_run_active: bool = False
  dry_run_hold_s: float = 5.0
  dry_run_phase: str = ""
  has_real_hand: bool = False
  hand_max_current_ma: float = 0.0
  hand_thumb_current_ma: float = 0.0
  hand_f4_current_ma: float = 0.0
  hand_max_temp_c: float = 0.0
  hand_latched: bool = False
  max_hand_current_ma: float = 1500.0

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

  # Visualization toggles & V0.3 2-DOF Pan-Tilt Head
  show_camera_frustums: bool = True
  robot_version: str = "v03"
  head_pan_tilt_deg: list[float] = field(default_factory=lambda: [0.0, 0.0])

  # Quest 3 Dual-Hand Teleop, Clutch, Anti-Jitter & Ego Recording / Replay
  q3_listening: bool = False
  q3_active: bool = False
  q3_left_active: bool = False
  q3_right_active: bool = False
  q3_left_hz: float = 0.0
  q3_right_hz: float = 0.0
  q3_transport: str = "udp"
  q3_port: int = 9000
  q3_side: str = "right"
  q3_host_ip: str = "127.0.0.1"
  q3_hz: float = 0.0
  q3_frame_count: int = 0
  q3_control_mode: str = "split_lr"    # "split_lr" (L=Arm+Mode, R=Hand) | "right_only"
  q3_clutch_mode: str = "left_pinch"   # "left_pinch" | "sm_lbtn" | "always"
  q3_clutch_engaged: bool = False
  q3_left_pinch_mm: float = 100.0
  q3_left_mid_pinch_mm: float = 100.0
  q3_left_ring_pinch_mm: float = 100.0
  q3_left_index_pinched: bool = False
  q3_left_middle_pinched: bool = False
  q3_left_ring_pinched: bool = False
  q3_left_landmarks_3d: list[list[float]] = field(default_factory=list)
  q3_drive_hand: bool = False          # Safe STANDBY by default until user arms hand!
  q3_drive_arm: bool = True
  q3_drive_rot: bool = True
  q3_rot_mode: str = "free_6dof"       # "claw_soft3d" | "floor_claw_4dof" | "free_6dof" | "pos_3dof"
  claw_stick_axis: str = "forward_x"   # "forward_x" | "lateral_y" | "bottle_z"
  claw_roll_deg: float = 10.0          # Parallel-gripper wrist roll (-90..+45 deg)
  claw_pitch_deg: float = 28.0         # Equal-height parallel-claw wrist pitch (10..65 deg)
  claw_yaw_deg: float = -64.0
  claw_thumb_lock: bool = False        # Keep thumb_abd >= 70 deg for parallel-jaw grip
  q3_precision_mode: bool = False      # Agile 1.50x default (hold TRIGGER for Fine 0.40x)
  q3_arm_scale: float = 1.50
  q3_filter_preset: str = "balanced"
  q3_track_state: str = "WAITING"
  q3_glitches_rejected: int = 0
  q3_confidence: float = 1.0
  q3_pinch_mm: float = 100.0
  q3_has_head: bool = False
  q3_recording: bool = False
  q3_rec_frames: int = 0
  q3_rec_path: str = ""
  q3_replaying: bool = False
  q3_replay_progress: float = 0.0
  q3_status_msg: str = ""

  # Interactive audio feedback & live shoe contact/grasp telemetry
  audio_enabled: bool = True
  shoe_contact_fingers: int = 0
  shoe_grasp_locked: bool = False
  shoe_height_cm: float = 0.0

  # WebXR Multimodal Physical Left Quest 3 Controller + Right Bare Hand + Haptics
  xr_server_running: bool = False
  xr_connected: bool = False
  xr_left_ctrl_active: bool = False
  xr_left_ctrl_hz: float = 0.0
  xr_right_hand_active: bool = False
  xr_right_hand_hz: float = 0.0
  xr_lc_grip_val: float = 0.0
  xr_lc_grip: bool = False
  xr_lc_trigger_val: float = 0.0
  xr_lc_trigger: bool = False
  xr_lc_btn_x: bool = False
  xr_lc_btn_y: bool = False
  xr_lc_btn_stick: bool = False
  xr_lc_stick_xy: list[float] = field(default_factory=lambda: [0.0, 0.0])
  xr_lc_vis_pos: list[float] = field(default_factory=list)
  xr_lc_vis_rot: list[float] = field(default_factory=list)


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
  finger_clearance_mm: float = 25.0


@dataclass
class BridgeAction(messages.Event):
  action: str = ""  # "connect" | "sync_from_real" | "arm" | "disarm" | "park" | "estop" | "reset_hand"


@dataclass
class SetRealSafetyGates(messages.Event):
  send_arm_real: bool = False
  send_hand_real: bool = True
  send_base_real: bool = False
  real_arm_max_vel: float = 0.40


@dataclass
class SetSpaceMouseConfig(messages.Event):
  enabled: bool = True
  require_deadman: bool = True
  max_xy: float = 0.20
  max_wz: float = 0.60


@dataclass
class SetShowCameraFrustums(messages.Event):
  show: bool = True


@dataclass
class SetHeadPanTilt(messages.Event):
  pan_deg: float = 0.0
  tilt_deg: float = 0.0


@dataclass
class SetQuest3Config(messages.Event):
  enabled: bool = True
  transport: str = "udp"
  port: int = 9000
  side: str = "right"
  control_mode: str = "split_lr"
  clutch_mode: str = "left_pinch"
  drive_hand: bool = False
  drive_arm: bool = True
  drive_rot: bool = True
  rot_mode: str = ""             # "" = unchanged | "floor_claw_4dof" | "free_6dof" | "pos_3dof"
  claw_roll_deg: float = -999.0  # -999.0 = unchanged | -90..+45 deg
  claw_pitch_deg: float = -999.0 # -999.0 = unchanged | 10..65 deg
  claw_thumb_lock: bool | None = None
  hand_control_mode: str = ""    # "" = unchanged | "pinch_2dof" | "full_5f"
  precision_mode: bool = False
  arm_scale: float = 1.50
  filter_preset: str = "balanced"
  audio_enabled: bool = True


@dataclass
class Quest3Action(messages.Event):
  action: str = ""  # "anchor_wrist" | "ready_and_anchor" | "reset_shoe" | "start_record" | "stop_record" | "replay_latest" | "stop_replay" | "test_sound" | "toggle_dry_run" | "set_pinch_u" | "set_dry_run_hold"
  pinch_u: float = -1.0
  dry_run_hold_s: float = -1.0

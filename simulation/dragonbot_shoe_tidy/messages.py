"""Shared Studio Event/Snapshot messages for Dragonbot mobile shoe tidying."""

from __future__ import annotations

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class ShoeSceneConfig(messages.Snapshot):
  """UI -> sim: configurable start pose of the flipped left shoe on the floor."""

  shoe_x: float = 0.68
  shoe_y: float = -0.42
  shoe_yaw_deg: float = -18.0
  auto_start: bool = True


@dataclasses.dataclass(frozen=True)
class ManualBaseTwist(messages.Snapshot):
  """UI -> sim: manual body-frame holonomic Twist (mirrors /spacemouse/cmd_vel)."""

  vx: float = 0.0
  vy: float = 0.0
  wz: float = 0.0


@dataclasses.dataclass(frozen=True)
class RunShoeTidyEvent(messages.Event):
  """UI -> sim: reset scene and run the full mobile shoe-tidying sequence."""


@dataclasses.dataclass(frozen=True)
class ResetShoeSceneEvent(messages.Event):
  """UI -> sim: reset robot to origin and flipped shoe onto floor without starting."""


@dataclasses.dataclass(frozen=True)
class ShoeTidyTelemetry(messages.Snapshot):
  """sim -> UI: live whole-body mobile manipulation & holonomic Twist telemetry."""

  phase: str = "IDLE"
  running: bool = False
  finished: bool = False
  sim_time: float = 0.0
  base_x: float = 0.0
  base_y: float = 0.0
  base_th_deg: float = 0.0
  cmd_vx: float = 0.0
  cmd_vy: float = 0.0
  cmd_wz: float = 0.0
  xy_err_cm: float = 0.0
  pair_dist_cm: float = 0.0
  shoe_z_cm: float = 0.0
  upright_cos: float = -1.0
  heading_cos: float = 0.0
  hand_contacts: int = 0
  passed: bool = False

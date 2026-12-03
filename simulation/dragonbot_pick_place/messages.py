"""Shared Studio Event/Snapshot messages for Dragonbot Pick-and-Place."""

from __future__ import annotations

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class PickPlaceConfig(messages.Snapshot):
  """UI -> sim: configurable pick/place tabletop coordinates."""

  pick_y: float = -0.18
  place_y: float = 0.20
  auto_start: bool = True


@dataclasses.dataclass(frozen=True)
class RunPickPlaceEvent(messages.Event):
  """UI -> sim: reset scene and start pick-and-place execution."""


@dataclasses.dataclass(frozen=True)
class ResetSceneEvent(messages.Event):
  """UI -> sim: reset robot & object to ready pose without starting."""


@dataclasses.dataclass(frozen=True)
class PickPlaceTelemetry(messages.Snapshot):
  """sim -> UI: live pick-and-place status and physical measurements."""

  phase: str = "IDLE"
  running: bool = False
  finished: bool = False
  sim_time: float = 0.0
  xy_err_cm: float = 0.0
  z_above_cm: float = 0.0
  upright_cos: float = 1.0
  hand_contacts: int = 0
  passed: bool = False

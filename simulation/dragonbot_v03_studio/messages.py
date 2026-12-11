"""Shared messages for DragonBot V0.3 Calibrated Animation & Showcase Studio."""

from __future__ import annotations

from dataclasses import dataclass
from mujoco.studio import messages


@dataclass(frozen=True)
class V03ControlEvent(messages.Event):
  animate: bool | None = None
  anim_speed: float | None = None
  arm_preset: str | None = None
  hand_sliders: tuple[float, float, float, float, float, float] | None = None
  show_frustums: bool | None = None
  reset_anim: bool = False


@dataclass(frozen=True)
class V03Snapshot(messages.Snapshot):
  animate: bool = True
  anim_speed: float = 1.0
  phase_label: str = "Unfold"
  arm_preset: str = "unfold"
  show_frustums: bool = True
  hand_sliders: tuple[float, float, float, float, float, float] = (0.105, 0.0, 0.0, 0.0, 0.0, 0.0)
  index_mcp_pip_deg: tuple[float, float] = (0.0, 0.0)
  thumb_abd_flx_deg: tuple[float, float] = (10.5, 0.0)
  yam_q_deg: tuple[float, float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

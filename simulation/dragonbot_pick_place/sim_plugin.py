"""Simulation-side MuJoCo Studio plugin for Dragonbot tabletop pick-and-place."""

from __future__ import annotations

from pathlib import Path
import sys

import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin

_DIR = Path(__file__).resolve().parent
if str(_DIR) not in sys.path:
  sys.path.insert(0, str(_DIR))

import messages as user_messages
from pick_place_controller import DragonbotPickPlaceController
from scene_builder import (
    DEFAULT_PICK_XY,
    DEFAULT_PLACE_XY,
    DRAGONBOT_XML,
    OBJ_HALF_H,
    build_pick_place_spec,
)

_WATCH_FILES = [
    str(DRAGONBOT_XML),
    str(DRAGONBOT_XML.parent.parent / "assets" / "aero_hand" / "right_hand_wrist.xml"),
]


class SimPlugin(plugin.SimPlugin):
  """Builds the Dragonbot pick-and-place scene and executes the live controller."""

  pick_y: float = DEFAULT_PICK_XY[1]
  place_y: float = DEFAULT_PLACE_XY[1]
  auto_start: bool = True
  reset_requested: bool = True
  start_after_reset: bool = True
  ctrl: DragonbotPickPlaceController | None = None
  max_lift_clearance_m: float = 0.0

  def _pick_xy(self) -> tuple[float, float]:
    return (DEFAULT_PICK_XY[0], float(self.pick_y))

  def _place_xy(self) -> tuple[float, float]:
    return (DEFAULT_PLACE_XY[0], float(self.place_y))

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    spec = build_pick_place_spec(
        pick_xy=self._pick_xy(),
        place_xy=self._place_xy(),
    )
    self.handle.set_model(spec, watch=_WATCH_FILES)
    return True

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    self.ctrl = DragonbotPickPlaceController(
        event.model,
        pick_xy=self._pick_xy(),
        place_xy=self._place_xy(),
    )
    self.max_lift_clearance_m = 0.0
    if self.reset_requested:
      self.reset_requested = False
      auto = self.start_after_reset
      self.start_after_reset = False
      self.ctrl.reset_scene(event.data, auto_start=auto)

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      self.handle.reload()

  @messages.handler
  def on_config(self, snapshot: user_messages.PickPlaceConfig) -> None:
    self.pick_y = snapshot.pick_y
    self.place_y = snapshot.place_y
    self.auto_start = snapshot.auto_start
    self.reset_requested = True
    self.start_after_reset = snapshot.auto_start
    self.handle.reload()

  @messages.handler
  def on_run_pick_place(self, event: user_messages.RunPickPlaceEvent) -> None:
    del event
    self.reset_requested = True
    self.start_after_reset = True
    self.handle.reload()

  @messages.handler
  def on_reset_scene(self, event: user_messages.ResetSceneEvent) -> None:
    del event
    self.reset_requested = True
    self.start_after_reset = False
    self.handle.reload()

  @messages.handler
  def on_pre_step(self, event: messages.PreStepEvent) -> None:
    if self.ctrl is not None:
      self.ctrl.step_control(event.data)

  @messages.handler
  def on_post_step(self, event: messages.PostStepEvent) -> None:
    if self.ctrl is None:
      return
    st = self.ctrl.measure_status(event.data)
    if "Lift" in st["phase"] or "Transit" in st["phase"]:
      self.max_lift_clearance_m = max(
          self.max_lift_clearance_m, st["z_above_table_m"] - OBJ_HALF_H
      )
    passed = (
        st["finished"]
        and self.max_lift_clearance_m >= 0.08
        and st["xy_err_m"] <= 0.055
        and abs(st["z_above_table_m"] - OBJ_HALF_H) <= 0.015
        and st["upright_cos"] >= 0.90
        and st["hand_contacts"] == 0
    )
    self.handle.send_to_viewer(
        user_messages.PickPlaceTelemetry(
            phase=st["phase"],
            running=st["running"],
            finished=st["finished"],
            sim_time=float(event.data.time),
            xy_err_cm=st["xy_err_m"] * 100.0,
            z_above_cm=st["z_above_table_m"] * 100.0,
            upright_cos=st["upright_cos"],
            hand_contacts=st["hand_contacts"],
            passed=passed,
        )
    )

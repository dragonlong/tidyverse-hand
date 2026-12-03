"""Simulation-side MuJoCo Studio plugin for Dragonbot mobile shoe tidying."""

from __future__ import annotations

import math
from pathlib import Path
import sys

from mujoco.studio import messages
from mujoco.studio import plugin

_DIR = Path(__file__).resolve().parent
if str(_DIR) not in sys.path:
  sys.path.insert(0, str(_DIR))

import messages as user_messages
from scene_builder import (
    DEFAULT_FLOOR_SHOE_XY,
    DEFAULT_FLOOR_SHOE_YAW_DEG,
    DRAGONBOT_XML,
    UPPER_TIER_Z,
    build_shoe_tidy_spec,
)
from shoe_tidy_controller import DragonbotShoeTidyController

_WATCH_FILES = [
    str(DRAGONBOT_XML),
    str(DRAGONBOT_XML.parent.parent / "assets" / "aero_hand" / "right_hand_wrist.xml"),
]


class SimPlugin(plugin.SimPlugin):
  """Builds the mobile shoe-tidying scene and executes the whole-body controller."""

  shoe_x: float = DEFAULT_FLOOR_SHOE_XY[0]
  shoe_y: float = DEFAULT_FLOOR_SHOE_XY[1]
  shoe_yaw_deg: float = DEFAULT_FLOOR_SHOE_YAW_DEG
  reset_requested: bool = True
  start_after_reset: bool = True
  ctrl: DragonbotShoeTidyController | None = None
  max_lift_z_m: float = 0.0

  def _shoe_xy(self) -> tuple[float, float]:
    return (float(self.shoe_x), float(self.shoe_y))

  @messages.handler
  def on_load_model(self, event: messages.LoadModelEvent) -> bool:
    if event.path:
      return False
    spec = build_shoe_tidy_spec(
        floor_shoe_xy=self._shoe_xy(),
        floor_shoe_yaw_deg=self.shoe_yaw_deg,
    )
    self.handle.set_model(spec, watch=_WATCH_FILES)
    return True

  @messages.handler
  def on_post_model(self, event: messages.PostModelEvent) -> None:
    self.ctrl = DragonbotShoeTidyController(
        event.model,
        floor_shoe_xy=self._shoe_xy(),
        floor_shoe_yaw_deg=self.shoe_yaw_deg,
    )
    self.max_lift_z_m = 0.0
    if self.reset_requested:
      self.reset_requested = False
      auto = self.start_after_reset
      self.start_after_reset = False
      self.ctrl.reset_scene(event.data, auto_start=auto)

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins:
      self.reset_requested = True
      self.start_after_reset = True
      self.handle.reload()

  @messages.handler
  def on_config(self, snapshot: user_messages.ShoeSceneConfig) -> None:
    self.shoe_x = snapshot.shoe_x
    self.shoe_y = snapshot.shoe_y
    self.shoe_yaw_deg = snapshot.shoe_yaw_deg
    self.reset_requested = True
    self.start_after_reset = snapshot.auto_start
    self.handle.reload()

  @messages.handler
  def on_manual_twist(self, snapshot: user_messages.ManualBaseTwist) -> None:
    if self.ctrl is not None:
      if abs(snapshot.vx) > 1e-4 or abs(snapshot.vy) > 1e-4 or abs(snapshot.wz) > 1e-4:
        # Take over from autonomous sequence cleanly if user jogs manually
        self.ctrl.state.running = False
        self.ctrl.state.phase_name = "MANUAL JOG"
      self.ctrl.set_manual_base_vel(snapshot.vx, snapshot.vy, snapshot.wz)

  @messages.handler
  def on_run_shoe_tidy(self, event: user_messages.RunShoeTidyEvent) -> None:
    del event
    self.reset_requested = True
    self.start_after_reset = True
    self.handle.reload()

  @messages.handler
  def on_reset_scene(self, event: user_messages.ResetShoeSceneEvent) -> None:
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
    self.max_lift_z_m = max(self.max_lift_z_m, st["z_m"])
    passed = (
        st["finished"]
        and self.max_lift_z_m >= UPPER_TIER_Z + 0.08
        and abs(st["z_m"] - UPPER_TIER_Z) <= 0.025
        and st["xy_err_m"] <= 0.075
        and st["upright_cos"] >= 0.88
        and st["heading_cos"] >= 0.75
        and st["hand_contacts"] == 0
    )
    bp = st["base_pose"]
    bv = st["base_cmd_vel"]
    self.handle.send_to_viewer(
        user_messages.ShoeTidyTelemetry(
            phase=st["phase"],
            running=st["running"],
            finished=st["finished"],
            sim_time=float(event.data.time),
            base_x=float(bp[0]),
            base_y=float(bp[1]),
            base_th_deg=math.degrees(float(bp[2])),
            cmd_vx=float(bv[0]),
            cmd_vy=float(bv[1]),
            cmd_wz=float(bv[2]),
            xy_err_cm=st["xy_err_m"] * 100.0,
            pair_dist_cm=st["pair_dist_m"] * 100.0,
            shoe_z_cm=st["z_m"] * 100.0,
            upright_cos=st["upright_cos"],
            heading_cos=st["heading_cos"],
            hand_contacts=st["hand_contacts"],
            passed=passed,
        )
    )

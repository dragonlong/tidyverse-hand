"""Viewer-side Dear ImGui Studio plugin for Dragonbot Pick-and-Place."""

from __future__ import annotations

from pathlib import Path
import sys

from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

_DIR = Path(__file__).resolve().parent
if str(_DIR) not in sys.path:
  sys.path.insert(0, str(_DIR))

import messages as user_messages

imgui = app_plugins.imgui


class ViewerPlugin(plugin.ViewerPlugin):
  """Dear ImGui panel to trigger, configure, and monitor Dragonbot pick-and-place."""

  pick_y: float = -0.18
  place_y: float = 0.20
  telemetry: user_messages.PickPlaceTelemetry = user_messages.PickPlaceTelemetry()
  window_open: bool = True

  @messages.handler
  def on_telemetry(self, snapshot: user_messages.PickPlaceTelemetry) -> None:
    self.telemetry = snapshot

  def _send_config(self, auto_start: bool) -> None:
    self.viewer.send_to_sim(
        user_messages.PickPlaceConfig(
            pick_y=self.pick_y,
            place_y=self.place_y,
            auto_start=auto_start,
        )
    )

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    del event
    if not self.window_open:
      return
    expanded, self.window_open = imgui.Begin(
        "Dragonbot Pick & Place###DragonbotPickPlaceWindow", self.window_open
    )
    try:
      if not expanded:
        return

      imgui.TextUnformatted("TidyBot2 + YAM v1 + Aero Hand (Tendon Grasp)")
      imgui.Separator()

      if imgui.Button("Run Pick & Place"):
        self.viewer.send_to_sim(user_messages.RunPickPlaceEvent())
      imgui.SameLine()
      if imgui.Button("Reset Ready"):
        self.viewer.send_to_sim(user_messages.ResetSceneEvent())

      imgui.Separator()
      pick_changed, self.pick_y = imgui.SliderFloat(
          "Pick Pad Y (m)", self.pick_y, -0.30, -0.05
      )
      place_changed, self.place_y = imgui.SliderFloat(
          "Place Pad Y (m)", self.place_y, 0.05, 0.30
      )
      if pick_changed or place_changed:
        self._send_config(auto_start=False)

      imgui.Separator()
      t = self.telemetry
      status = "PASS" if t.passed else ("RUNNING" if t.running else ("FINISHED" if t.finished else "IDLE"))
      if imgui.BeginTable("PickPlaceTelemetryTable", 2):
        rows = [
            ("Status", status),
            ("Phase", t.phase),
            ("Sim Time", f"{t.sim_time:.2f} s"),
            ("Target XY Error", f"{t.xy_err_cm:.2f} cm"),
            ("Object Z (table)", f"{t.z_above_cm:.2f} cm"),
            ("Upright cos", f"{t.upright_cos:.3f}"),
            ("Hand Contacts", f"{t.hand_contacts}"),
        ]
        for label, val in rows:
          imgui.TableNextRow()
          imgui.TableSetColumnIndex(0)
          imgui.TextUnformatted(label)
          imgui.TableSetColumnIndex(1)
          imgui.TextUnformatted(val)
        imgui.EndTable()
    finally:
      imgui.End()

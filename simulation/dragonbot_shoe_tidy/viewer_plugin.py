"""Viewer-side Dear ImGui Studio plugin for Dragonbot mobile shoe tidying."""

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
  """Dear ImGui panel for autonomous shoe tidying & manual holonomic base Twist jog."""

  shoe_x: float = 0.68
  shoe_y: float = -0.42
  shoe_yaw_deg: float = -18.0
  jog_vx: float = 0.0
  jog_vy: float = 0.0
  jog_wz: float = 0.0
  telemetry: user_messages.ShoeTidyTelemetry = user_messages.ShoeTidyTelemetry()
  window_open: bool = True

  @messages.handler
  def on_telemetry(self, snapshot: user_messages.ShoeTidyTelemetry) -> None:
    self.telemetry = snapshot

  def _send_config(self, auto_start: bool) -> None:
    self.viewer.send_to_sim(
        user_messages.ShoeSceneConfig(
            shoe_x=self.shoe_x,
            shoe_y=self.shoe_y,
            shoe_yaw_deg=self.shoe_yaw_deg,
            auto_start=auto_start,
        )
    )

  def _send_jog(self) -> None:
    self.viewer.send_to_sim(
        user_messages.ManualBaseTwist(
            vx=self.jog_vx,
            vy=self.jog_vy,
            wz=self.jog_wz,
        )
    )

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    del event
    if not self.window_open:
      return
    expanded, self.window_open = imgui.Begin(
        "Dragonbot Shoe Tidying###DragonbotShoeTidyWindow", self.window_open
    )
    try:
      if not expanded:
        return

      imgui.TextUnformatted("Holonomic Base (vx,vy,wz) + YAM + Aero Hand")
      imgui.Separator()

      if imgui.Button("Run Shoe Tidying"):
        self.jog_vx = self.jog_vy = self.jog_wz = 0.0
        self.viewer.send_to_sim(user_messages.RunShoeTidyEvent())
      imgui.SameLine()
      if imgui.Button("Reset Scene"):
        self.jog_vx = self.jog_vy = self.jog_wz = 0.0
        self.viewer.send_to_sim(user_messages.ResetShoeSceneEvent())

      imgui.Separator()
      imgui.TextUnformatted("Manual Holonomic Twist (/spacemouse/cmd_vel):")
      jvx, self.jog_vx = imgui.SliderFloat("Body vx (m/s)", self.jog_vx, -0.50, 0.50)
      jvy, self.jog_vy = imgui.SliderFloat("Body vy (m/s)", self.jog_vy, -0.50, 0.50)
      jwz, self.jog_wz = imgui.SliderFloat("Yaw wz (rad/s)", self.jog_wz, -1.50, 1.50)
      if jvx or jvy or jwz:
        self._send_jog()
      if imgui.Button("Stop Base Twist (0,0,0)"):
        self.jog_vx = self.jog_vy = self.jog_wz = 0.0
        self._send_jog()

      imgui.Separator()
      imgui.TextUnformatted("Flipped Left Shoe Start Pose (Floor):")
      cx, self.shoe_x = imgui.SliderFloat("Floor X (m)", self.shoe_x, 0.45, 0.90)
      cy, self.shoe_y = imgui.SliderFloat("Floor Y (m)", self.shoe_y, -0.65, -0.20)
      cyaw, self.shoe_yaw_deg = imgui.SliderFloat("Floor Yaw (deg)", self.shoe_yaw_deg, -45.0, 20.0)
      if cx or cy or cyaw:
        self._send_config(auto_start=False)

      imgui.Separator()
      t = self.telemetry
      status = "PASS" if t.passed else ("RUNNING" if t.running else ("FINISHED" if t.finished else "IDLE"))
      if imgui.BeginTable("ShoeTidyTelemetryTable", 2):
        rows = [
            ("Status", status),
            ("Phase", t.phase),
            ("Sim Time", f"{t.sim_time:.2f} s"),
            ("Base Pose", f"({t.base_x:+.2f}, {t.base_y:+.2f} m, {t.base_th_deg:+.1f} deg)"),
            ("Cmd Twist", f"vx={t.cmd_vx:+.2f} vy={t.cmd_vy:+.2f} wz={t.cmd_wz:+.2f}"),
            ("Slot XY Error", f"{t.xy_err_cm:.1f} cm"),
            ("Dist to Right Pair", f"{t.pair_dist_cm:.1f} cm"),
            ("Shoe Z Height", f"{t.shoe_z_cm:.1f} cm"),
            ("Upright / Heading", f"{t.upright_cos:+.2f} / {t.heading_cos:+.2f}"),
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

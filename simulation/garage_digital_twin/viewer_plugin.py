"""Viewer-side Dear ImGui Studio plugin for the true 2-car Garage Digital Twin (v4)."""

from __future__ import annotations

from pathlib import Path
import sys

from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

_DIR = Path(__file__).resolve().parent
if str(_DIR) not in sys.path:
  sys.path.insert(0, str(_DIR))

from garage_layout import NUM_STAGES, STAGES
import messages as user_messages

imgui = app_plugins.imgui


class ViewerPlugin(plugin.ViewerPlugin):
  """Dear ImGui panel for 6-stage rearrangement from current state (w/ BMW bay)."""

  stage: int = 0
  south_layout: int = 0
  server_tier: int = 2
  show_bmw: bool = True
  show_zones: bool = True
  show_vive_fov: bool = True
  show_towel: bool = True
  smooth_transition: bool = True
  jog_vx: float = 0.0
  jog_vy: float = 0.0
  jog_wz: float = 0.0
  telemetry: user_messages.GarageTelemetry = user_messages.GarageTelemetry()
  window_open: bool = True

  @messages.handler
  def on_telemetry(self, snapshot: user_messages.GarageTelemetry) -> None:
    self.telemetry = snapshot
    self.stage = snapshot.target_stage

  def _send_config(self) -> None:
    self.viewer.send_to_sim(
        user_messages.GarageConfigSnapshot(
            stage=self.stage,
            south_layout=self.south_layout,
            server_tier=self.server_tier,
            show_bmw=self.show_bmw,
            show_zones=self.show_zones,
            show_vive_fov=self.show_vive_fov,
            show_towel=self.show_towel,
            smooth_transition=self.smooth_transition,
        )
    )

  def _send_stage(self, new_stage: int) -> None:
    self.stage = max(0, min(NUM_STAGES - 1, int(new_stage)))
    self.jog_vx = self.jog_vy = self.jog_wz = 0.0
    self.viewer.send_to_sim(user_messages.SetStageEvent(stage=self.stage))

  def _send_jog(self) -> None:
    self.viewer.send_to_sim(user_messages.ManualBaseTwist(vx=self.jog_vx, vy=self.jog_vy, wz=self.jog_wz))

  def build_stage_nav_gui(self) -> None:
    t = self.telemetry
    if imgui.Button("< Prev Stage##prev_stage") and self.stage > 0:
      self._send_stage(self.stage - 1)
    imgui.SameLine()
    if imgui.Button("Next Stage >##next_stage") and self.stage < NUM_STAGES - 1:
      self._send_stage(self.stage + 1)
    imgui.SameLine()
    tour_lbl = "Stop Tour##tour" if t.tour_running else "Play Full Tour (0->5)##tour"
    if imgui.Button(tour_lbl):
      self.viewer.send_to_sim(user_messages.ToggleTourEvent())

    changed, new_stage = imgui.SliderInt("Stage (0=Now .. 5=Calibrate)", self.stage, 0, NUM_STAGES - 1)
    if changed:
      self._send_stage(new_stage)
    for idx in range(NUM_STAGES):
      if idx > 0:
        imgui.SameLine()
      if imgui.Button(f"{idx}##jump_{idx}"):
        self._send_stage(idx)

  def build_stage_checklist_gui(self) -> None:
    info = STAGES[max(0, min(NUM_STAGES - 1, self.stage))]
    imgui.TextWrapped(info.title)
    imgui.TextWrapped(info.summary)
    imgui.Spacing()
    for step_idx, line in enumerate(info.steps, start=1):
      imgui.TextWrapped(f"  {step_idx}. {line}")

  def build_layout_options_gui(self) -> None:
    changed = False

    imgui.TextUnformatted("Seating View (Open Garage Door):")
    if imgui.Button("0: Face Outside (6.3m2)*##sl0"):
      self.south_layout = 0
      changed = True
    imgui.SameLine()
    if imgui.Button("1: Side West (7.1m2)##sl1"):
      self.south_layout = 1
      changed = True
    imgui.SameLine()
    if imgui.Button("2: Side East (6.3m2)##sl2"):
      self.south_layout = 2
      changed = True

    imgui.TextUnformatted("8-GPU Server Tier (Husky #1):")
    for tier_id, lbl in ((1, "T1 (Now)"), (2, "T2 (0.58m)*"), (3, "T3")):
      imgui.SameLine()
      if imgui.Button(f"{lbl}##tier_{tier_id}"):
        self.server_tier = tier_id
        changed = True

    c_bmw, self.show_bmw = imgui.Checkbox("Show BMW 330e", self.show_bmw)
    imgui.SameLine()
    c_zones, self.show_zones = imgui.Checkbox("Zones & Tape", self.show_zones)
    imgui.SameLine()
    c_vive, self.show_vive_fov = imgui.Checkbox("Vive IR Rays", self.show_vive_fov)
    c_towel, self.show_towel = imgui.Checkbox("Dust Towel (Stages 0-3)", self.show_towel)
    imgui.SameLine()
    c_anim, self.smooth_transition = imgui.Checkbox("Animate", self.smooth_transition)

    if changed or c_bmw or c_zones or c_vive or c_towel or c_anim:
      self._send_config()

  def build_robot_test_gui(self) -> None:
    t = self.telemetry
    calib_lbl = "Stop Calibration Sweep##calib" if t.calib_running else "Run DragonBot Calibration Sweep##calib"
    if imgui.Button(calib_lbl):
      self.jog_vx = self.jog_vy = self.jog_wz = 0.0
      self.viewer.send_to_sim(user_messages.ToggleCalibrationSweepEvent())

    if self.stage >= 4:
      jvx, self.jog_vx = imgui.SliderFloat("Base vx (m/s)", self.jog_vx, -0.45, 0.45)
      jvy, self.jog_vy = imgui.SliderFloat("Base vy (m/s)", self.jog_vy, -0.45, 0.45)
      jwz, self.jog_wz = imgui.SliderFloat("Base wz (rad/s)", self.jog_wz, -1.20, 1.20)
      if jvx or jvy or jwz:
        self._send_jog()
      if imgui.Button("Stop Base (0,0,0)##stop_base"):
        self.jog_vx = self.jog_vy = self.jog_wz = 0.0
        self._send_jog()
    else:
      imgui.TextWrapped("Advance to Stage 4 or 5 to unveil DragonBot & test safely East of the BMW line.")

  def build_audit_table_gui(self) -> None:
    t = self.telemetry
    if imgui.BeginTable("GarageAuditTable", 2):
      rows = [
          ("Active Stage", f"{t.target_stage}/5 ({t.transition_pct:.0f}%)"),
          ("Robot Status", "UNDER WOOD DESK" if t.robot_trapped else t.calib_phase),
          ("Clear Robot Arena", f"{t.clear_arena_w_m:.2f}m x {t.clear_arena_d_m:.2f}m ({t.clear_arena_area_m2:.2f} m^2)"),
          ("BMW 330e Buffer", f"{t.bmw_buffer_cm:.0f} cm door/charge lane (0 overlap)"),
          ("Min Robot Margin", f"{t.min_robot_clearance_cm:.0f} cm"),
          ("Long Desk (East)", f"199.5cm x 60.0cm (H={t.desk_height_m:.2f}m)"),
          ("8-GPU Server", t.server_status),
          ("IKEA Sofa (1x1m)", t.sofa_status),
          ("HTC Vive 4-Station", t.vive_status),
          ("DragonBot Pose", f"({t.base_x:+.2f}, {t.base_y:+.2f} m, {t.base_th_deg:+.0f} deg)"),
      ]
      for label, val in rows:
        imgui.TableNextRow()
        imgui.TableSetColumnIndex(0)
        imgui.TextUnformatted(label)
        imgui.TableSetColumnIndex(1)
        imgui.TextUnformatted(val)
      imgui.EndTable()

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    del event
    if not self.window_open:
      return
    expanded, self.window_open = imgui.Begin(
        "Garage Digital Twin & Planner###GarageDigitalTwinWindow", self.window_open
    )
    try:
      if not expanded:
        return
      self.build_stage_nav_gui()
      imgui.Separator()
      self.build_stage_checklist_gui()
      imgui.Separator()
      self.build_layout_options_gui()
      imgui.Separator()
      self.build_robot_test_gui()
      imgui.Separator()
      self.build_audit_table_gui()
    finally:
      imgui.End()

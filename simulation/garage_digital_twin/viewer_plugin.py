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
  south_layout: int = 1
  server_tier: int = 2
  show_bmw: bool = True
  show_zones: bool = True
  show_vive_fov: bool = True
  show_towel: bool = False
  smooth_transition: bool = True
  jog_vx: float = 0.0
  jog_vy: float = 0.0
  jog_wz: float = 0.0
  telemetry: user_messages.GarageTelemetry = user_messages.GarageTelemetry()
  vive_tel: user_messages.ViveTelemetrySnapshot = user_messages.ViveTelemetrySnapshot()
  vive_source: str = "direct_usb"
  vive_drive_robot_base: bool = True
  vive_show_trail: bool = True
  vive_show_lh: bool = True
  vive_yaw_offset_deg: float = 0.0
  window_open: bool = True

  @messages.handler
  def on_telemetry(self, snapshot: user_messages.GarageTelemetry) -> None:
    self.telemetry = snapshot
    self.stage = snapshot.target_stage

  @messages.handler
  def on_vive_telemetry(self, snapshot: user_messages.ViveTelemetrySnapshot) -> None:
    self.vive_tel = snapshot
    self.vive_source = snapshot.source
    self.vive_drive_robot_base = snapshot.drive_robot_base
    self.vive_yaw_offset_deg = snapshot.yaw_offset_deg

  def _send_vive_source(self) -> None:
    self.viewer.send_to_sim(
        user_messages.ViveSourceSnapshot(
            source=self.vive_source,
            drive_robot_base=self.vive_drive_robot_base,
            show_live_trail=self.vive_show_trail,
            show_live_lh=self.vive_show_lh,
            yaw_offset_deg=self.vive_yaw_offset_deg,
        )
    )

  def _send_vive_anchor(self, action: str) -> None:
    self.viewer.send_to_sim(user_messages.ViveAnchorEvent(action=action))

  def _toggle_button(self, label: str, stable_id: str, active: bool) -> bool:
    shown = f"* {label}###{stable_id}" if active else f"{label}###{stable_id}"
    imgui.PushStyleVar(imgui.StyleVar.Alpha, 1.0 if active else 0.45)
    try:
      return bool(imgui.Button(shown))
    finally:
      imgui.PopStyleVar()

  def build_live_vive_gui(self) -> None:
    vt = self.vive_tel
    imgui.TextUnformatted("Live HTC Vive 3D Tracking (Desktop + 2x Base Closed Loop)")
    imgui.TextWrapped(f"Status: {vt.status}")

    # Input source toggle bar
    modes = (
        ("direct_usb", "Direct USB", "vive_src_usb"),
        ("udp", "UDP :19876", "vive_src_udp"),
        ("mock_desk", "Mock Desk", "vive_src_mock1"),
        ("mock_dual", "Mock 2x Base", "vive_src_mock2"),
        ("off", "Off", "vive_src_off"),
    )
    src_changed = False
    for idx, (mode_key, lbl, sid) in enumerate(modes):
      if idx > 0:
        imgui.SameLine()
      if self._toggle_button(lbl, sid, self.vive_source == mode_key):
        self.vive_source = mode_key
        src_changed = True

    # 1-Click Garage Frame Anchor buttons
    if imgui.Button("Zero -> Wood Desk###vive_zero_desk"):
      self._send_vive_anchor("wood_desk")
    imgui.SameLine()
    if imgui.Button("Align 199.5cm Desk###vive_desk_2pt"):
      self._send_vive_anchor("desk_edge_2pt")
    imgui.SameLine()
    if imgui.Button("Zero -> Arena###vive_zero_arena"):
      self._send_vive_anchor("arena_center")
    imgui.SameLine()
    if imgui.Button("Zero -> Base###vive_zero_base"):
      self._send_vive_anchor("dragonbot_base")
    imgui.SameLine()
    if imgui.Button("Save Calib###vive_save_calib"):
      self._send_vive_anchor("save_calib")

    # Yaw alignment + display & closed-loop toggles
    c_yaw, self.vive_yaw_offset_deg = imgui.SliderFloat(
        "Frame Yaw Align (deg)###vive_yaw_align", self.vive_yaw_offset_deg, -180.0, 180.0
    )
    c_drv, self.vive_drive_robot_base = imgui.Checkbox(
        "Drive DragonBot Base from Vive###vive_drive_base", self.vive_drive_robot_base
    )
    imgui.SameLine()
    c_tr, self.vive_show_trail = imgui.Checkbox("3D Trail###vive_trail", self.vive_show_trail)
    imgui.SameLine()
    c_lh, self.vive_show_lh = imgui.Checkbox("Solved BS2###vive_lh", self.vive_show_lh)
    imgui.SameLine()
    if imgui.Button("Clear Trail###vive_clr_trail"):
      self._send_vive_anchor("clear_trail")
    imgui.SameLine()
    if imgui.Button("Pair Idle Dongle###vive_pair_btn"):
      self._send_vive_anchor("pair_dongles")
    imgui.SameLine()
    if imgui.Button("Re-Solve BS2###vive_resolve_btn"):
      self._send_vive_anchor("resolve_lh")

    if src_changed or c_yaw or c_drv or c_tr or c_lh:
      self._send_vive_source()

    if vt.calib_saved_msg:
      imgui.TextWrapped(f"Calib: {vt.calib_saved_msg}")

    # Live 6-DOF tracker & 2-tracker base fusion telemetry table
    if imgui.BeginTable("LiveViveTelemetryTable", 2):
      rows = [
          ("Anchor / Base Stations", f"{vt.anchor_name} | {vt.num_lighthouses} Base Station(s) solved"),
      ]
      for tr in vt.trackers:
        lock_tag = "LOCK" if tr.tracking_valid else "WAIT"
        sid_short = tr.serial[-8:] if tr.serial else "pairing"
        rows.append((
            f"{tr.name} ({sid_short}) [{lock_tag}]",
            f"({tr.x:+.3f}, {tr.y:+.3f}, {tr.z:+.3f})m | rpy({tr.roll_deg:+.0f},{tr.pitch_deg:+.0f},{tr.yaw_deg:+.0f}) | {tr.hz:.0f}Hz {tr.battery_pct}%",
        ))
      if vt.base_valid:
        dist_str = f"dist={vt.baseline_measured_cm:.1f}cm (err {vt.baseline_err_mm:.1f}mm)" if vt.base_mode == "DUAL_TRACKER" else "1-tracker fallback"
        rows.append((
            f"2x Base Fusion ({vt.base_mode})",
            f"x={vt.base_x:+.3f}m y={vt.base_y:+.3f}m yaw={vt.base_yaw_deg:+.1f}deg | {dist_str}",
        ))
      for label, val in rows:
        imgui.TableNextRow()
        imgui.TableSetColumnIndex(0)
        imgui.TextUnformatted(label)
        imgui.TableSetColumnIndex(1)
        imgui.TextUnformatted(val)
      imgui.EndTable()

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
    if self._toggle_button("1: Side West (Real)*", "sl1", self.south_layout == 1):
      self.south_layout = 1
      changed = True
    imgui.SameLine()
    if self._toggle_button("0: Face Outside", "sl0", self.south_layout == 0):
      self.south_layout = 0
      changed = True
    imgui.SameLine()
    if self._toggle_button("2: Side East", "sl2", self.south_layout == 2):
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
      self.build_live_vive_gui()
      imgui.Separator()
      if imgui.CollapsingHeader("Garage Rearrangement & Calibration Planner###GaragePlannerSec"):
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

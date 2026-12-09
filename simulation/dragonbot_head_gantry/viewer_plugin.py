"""Viewer-side Dear ImGui panel for DragonCrane v2.1 (2-DOF SO-101 Pan-Tilt Head Inspection)."""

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


def _colored_text(text: str, rgba: tuple[float, float, float, float]) -> None:
  imgui.PushStyleColor(imgui.Col.Text, imgui.Vec4(*rgba))
  try:
    imgui.TextUnformatted(text)
  finally:
    imgui.PopStyleColor(1)


def _toggle_btn(
    label: str,
    wid: str,
    active: bool,
    rgb: tuple[float, float, float] = (0.16, 0.58, 0.88),
) -> bool:
  r, g, b = rgb if active else (0.30, 0.33, 0.38)
  alpha = 1.0 if active else 0.45
  txt = f"* {label}###{wid}" if active else f"{label}###{wid}"
  imgui.PushStyleVar(imgui.StyleVar.Alpha, alpha)
  imgui.PushStyleColor(imgui.Col.Button, imgui.Vec4(r, g, b, 1.0))
  imgui.PushStyleColor(imgui.Col.ButtonHovered, imgui.Vec4(min(1.0, r + 0.12), min(1.0, g + 0.12), min(1.0, b + 0.12), 1.0))
  imgui.PushStyleColor(imgui.Col.ButtonActive, imgui.Vec4(max(0.0, r - 0.08), max(0.0, g - 0.08), max(0.0, b - 0.08), 1.0))
  try:
    return bool(imgui.Button(txt))
  finally:
    imgui.PopStyleColor(3)
    imgui.PopStyleVar(1)


class ViewerPlugin(plugin.ViewerPlugin):
  """Interactive Dear ImGui control panel for DragonCrane v2.1 2-DOF Pan-Tilt Head."""

  snap: user_messages.HeadGantrySnapshot = user_messages.HeadGantrySnapshot()

  @messages.handler
  def on_snapshot(self, snapshot: user_messages.HeadGantrySnapshot) -> None:
    self.snap = snapshot

  def _send(
      self,
      pan_deg: float | None = None,
      tilt_deg: float | None = None,
      auto_demo: bool | None = None,
      arm_pose: str | None = None,
      show_fov_cone: bool | None = None,
  ) -> None:
    s = self.snap
    self.viewer.send_to_sim(
        user_messages.SetHeadControlEvent(
            pan_deg=s.pan_cmd_deg if pan_deg is None else float(pan_deg),
            tilt_deg=s.tilt_cmd_deg if tilt_deg is None else float(tilt_deg),
            auto_demo=s.auto_demo if auto_demo is None else bool(auto_demo),
            arm_pose=s.arm_pose if arm_pose is None else arm_pose,
            show_fov_cone=s.show_fov_cone if show_fov_cone is None else bool(show_fov_cone),
        )
    )

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    s = self.snap
    imgui.SetNextWindowPos(imgui.Vec2(14, 14), imgui.Cond.FirstUseEver)
    imgui.SetNextWindowSize(imgui.Vec2(375, 535), imgui.Cond.FirstUseEver)
    if not imgui.Begin("DragonCrane v2.1 — 2-DOF SO-101 Head###crane_panel"):
      imgui.End()
      return

    _colored_text("Actual STL Assembly + Live STS3215 Dynamics", (0.55, 0.88, 1.0, 1.0))
    imgui.TextUnformatted("Tip: Switch Camera dropdown -> 'head_cam' or 'neck_closeup'")
    imgui.Separator()

    # Mode: Auto-Demo vs Manual
    if _toggle_btn("Auto-Demo Sweep", "btn_demo", s.auto_demo, (0.18, 0.66, 0.36)):
      self._send(auto_demo=not s.auto_demo)
    imgui.SameLine()
    if _toggle_btn("FOV Cone Rays", "btn_fov", s.show_fov_cone, (0.85, 0.60, 0.14)):
      self._send(show_fov_cone=not s.show_fov_cone)

    _colored_text(f"Phase: {s.demo_phase}", (0.98, 0.85, 0.40, 1.0))
    imgui.Separator()

    # 2-DOF Manual Pan & Tilt Sliders
    imgui.TextUnformatted("2-DOF Pan-Tilt Control (STS3215 #1 & #2):")
    ch_p, new_pan = imgui.SliderFloat("Pan Yaw (+L/-R)###sl_pan", float(s.pan_cmd_deg), -90.0, 90.0, "%+.1f deg")
    if ch_p:
      self._send(pan_deg=new_pan, auto_demo=False)
    ch_t, new_tilt = imgui.SliderFloat("Tilt Pitch (+Down)###sl_tilt", float(s.tilt_cmd_deg), -15.0, 68.0, "%+.1f deg")
    if ch_t:
      self._send(tilt_deg=new_tilt, auto_demo=False)

    # Quick Head Presets
    imgui.TextUnformatted("Head Presets:")
    if _toggle_btn("Nav 20d", "pre_nav", not s.auto_demo and abs(s.tilt_cmd_deg - 20.0) < 2 and abs(s.pan_cmd_deg) < 2):
      self._send(pan_deg=0.0, tilt_deg=20.0, auto_demo=False)
    imgui.SameLine()
    if _toggle_btn("Balanced 50d", "pre_bal", not s.auto_demo and abs(s.tilt_cmd_deg - 50.0) < 2 and abs(s.pan_cmd_deg) < 2):
      self._send(pan_deg=0.0, tilt_deg=50.0, auto_demo=False)
    imgui.SameLine()
    if _toggle_btn("Floor 62d", "pre_flr", not s.auto_demo and abs(s.tilt_cmd_deg - 62.0) < 2 and abs(s.pan_cmd_deg) < 2):
      self._send(pan_deg=0.0, tilt_deg=62.0, auto_demo=False)

    if _toggle_btn("Peek Left +35d", "pre_pl", not s.auto_demo and s.pan_cmd_deg > 25):
      self._send(pan_deg=35.0, tilt_deg=58.0, auto_demo=False)
    imgui.SameLine()
    if _toggle_btn("Peek Right -35d", "pre_pr", not s.auto_demo and s.pan_cmd_deg < -25):
      self._send(pan_deg=-35.0, tilt_deg=58.0, auto_demo=False)
    imgui.SameLine()
    if _toggle_btn("Max +68d/90d", "pre_max", not s.auto_demo and s.tilt_cmd_deg > 66):
      self._send(pan_deg=90.0, tilt_deg=68.0, auto_demo=False)

    imgui.Separator()

    # YAM Arm Pose Presets
    imgui.TextUnformatted("YAM Arm Pose (Clearance & Occlusion Check):")
    for idx, (lbl, key) in enumerate([("Home", "home"), ("Unfold", "unfold"), ("Floor Shoe", "floor_shoe"), ("Mid Shelf", "shelf_mid")]):
      if idx > 0:
        imgui.SameLine()
      if _toggle_btn(lbl, f"arm_{key}", not s.auto_demo and s.arm_pose == key, (0.48, 0.36, 0.84)):
        self._send(arm_pose=key, auto_demo=False)

    imgui.Separator()

    # Live Dynamics & Safety Readout
    imgui.TextUnformatted("Live MuJoCo Dynamics Telemetry:")
    imgui.TextUnformatted(f"  Pan  Actual : {s.pan_act_deg:+6.1f} deg  |  Torque: {s.pan_torque_nm:+.3f} N*m ({100*abs(s.pan_torque_nm)/1.91:4.1f}% stall)")
    imgui.TextUnformatted(f"  Tilt Actual : {s.tilt_act_deg:+6.1f} deg  |  Torque: {s.tilt_torque_nm:+.3f} N*m ({100*abs(s.tilt_torque_nm)/1.91:4.1f}% stall)")
    imgui.TextUnformatted(f"  Mast Flex   : {s.mast_flex_mm:+.3f} mm  (15.7 Hz elastic boom mode)")
    col_rgba = (0.20, 0.95, 0.45, 1.0) if s.collision_ok else (0.98, 0.25, 0.25, 1.0)
    _colored_text(f"  Head Status : {s.collision_note}", col_rgba)

    imgui.End()

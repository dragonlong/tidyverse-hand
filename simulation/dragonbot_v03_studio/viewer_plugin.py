"""Viewer-side Dear ImGui control panel for Calibrated DragonBot V0.3 Animation Mode."""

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
  """Dear ImGui panel showing calibrated V0.3 animation, hand sliders & readouts."""

  snap: user_messages.V03Snapshot = user_messages.V03Snapshot()

  @messages.handler
  def on_snapshot(self, snapshot: user_messages.V03Snapshot) -> None:
    self.snap = snapshot

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    s = self.snap
    if not imgui.Begin("DragonBot V0.3 Calibrated###v03_calib_panel"):
      imgui.End()
      return
    try:
      imgui.TextUnformatted("Calibrated V0.3 (Dec 10, 2026)")
      imgui.TextUnformatted(f"Phase: {s.phase_label}")
      imgui.Separator()

      if _toggle_btn("Animation ON" if s.animate else "Animation OFF", "btn_anim", s.animate, (0.16, 0.68, 0.36)):
        self.viewer.send_to_sim(user_messages.V03ControlEvent(animate=not s.animate))
      imgui.SameLine()
      if imgui.Button("Restart###btn_rst"):
        self.viewer.send_to_sim(user_messages.V03ControlEvent(animate=True, reset_anim=True))
      imgui.SameLine()
      if _toggle_btn("FOV Frustums", "btn_fov", s.show_frustums, (0.20, 0.56, 0.85)):
        self.viewer.send_to_sim(user_messages.V03ControlEvent(show_frustums=not s.show_frustums))

      changed_sp, new_sp = imgui.SliderFloat("Speed###sl_speed", float(s.anim_speed), 0.25, 2.5, "%.2fx")
      if changed_sp:
        self.viewer.send_to_sim(user_messages.V03ControlEvent(anim_speed=float(new_sp)))

      imgui.Separator()
      imgui.TextUnformatted("Arm Presets (pauses animation):")
      for idx_p, (key, lbl) in enumerate([
          ("home", "Home"),
          ("unfold", "Unfold"),
          ("shoe_obs", "Shoe Obs"),
          ("floor_grasp", "Floor Grasp"),
          ("thumb_profile", "Thumb Profile"),
      ]):
        if idx_p in (1, 2, 4):
          imgui.SameLine()
        if _toggle_btn(lbl, f"preset_{key}", (not s.animate) and s.arm_preset == key):
          self.viewer.send_to_sim(user_messages.V03ControlEvent(arm_preset=key, animate=False))

      imgui.Separator()
      imgui.TextUnformatted("Calibrated Aero Hand (unilateral tendons):")
      imgui.TextUnformatted(
          f"Index MCP/PIP: {s.index_mcp_pip_deg[0]:4.1f} / {s.index_mcp_pip_deg[1]:4.1f} deg"
      )
      imgui.TextUnformatted(
          f"Thumb Abd/Flx: {s.thumb_abd_flx_deg[0]:4.1f} / {s.thumb_abd_flx_deg[1]:4.1f} deg"
      )
      sl_list = list(s.hand_sliders)
      names = ["Thumb Abd", "Thumb Flex", "Index", "Middle", "Ring", "Pinky"]
      changed_any = False
      for i, nm in enumerate(names):
        lo, hi = (0.105, 0.74) if i == 0 else (0.0, 1.0)
        ch, val = imgui.SliderFloat(f"{nm}###hsl_{i}", float(sl_list[i]), lo, hi, "%.2f")
        if ch:
          sl_list[i] = float(val)
          changed_any = True
      if changed_any:
        self.viewer.send_to_sim(user_messages.V03ControlEvent(hand_sliders=tuple(sl_list), animate=False))

      if imgui.Button("Open Hand###btn_hopen"):
        self.viewer.send_to_sim(user_messages.V03ControlEvent(hand_sliders=(0.105, 0.0, 0.0, 0.0, 0.0, 0.0), animate=False))
      imgui.SameLine()
      if imgui.Button("50% Wrap###btn_h50"):
        self.viewer.send_to_sim(user_messages.V03ControlEvent(hand_sliders=(0.72, 0.45, 0.50, 0.50, 0.50, 0.48), animate=False))
      imgui.SameLine()
      if imgui.Button("85% Wrap###btn_h85"):
        self.viewer.send_to_sim(user_messages.V03ControlEvent(hand_sliders=(0.72, 0.80, 0.85, 0.85, 0.85, 0.82), animate=False))

      imgui.Separator()
      q = s.yam_q_deg
      imgui.TextUnformatted(f"YAM (deg): [{q[0]:.0f}, {q[1]:.0f}, {q[2]:.0f}, {q[3]:.0f}, {q[4]:.0f}, {q[5]:.0f}]")
      imgui.TextUnformatted("Mounts: T_base_yam 1.87mm | Hand (9,6,52)mm")
      imgui.TextUnformatted("Cams: head 0.26px | wrist 2.86px | 5-dig cal")
    finally:
      imgui.End()

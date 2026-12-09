"""Viewer-side Dear ImGui panel for the DragonBot V0.2 3D Workspace Explorer."""

from __future__ import annotations

from pathlib import Path
import sys
import time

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


def _toggle_button(
    label: str,
    widget_id: str,
    selected: bool,
    active_rgb: tuple[float, float, float] = (0.16, 0.56, 0.86),
) -> bool:
  r, g, b = active_rgb if selected else (0.30, 0.33, 0.38)
  alpha = 1.0 if selected else 0.45
  display = f"* {label}###{widget_id}" if selected else f"{label}###{widget_id}"
  imgui.PushStyleVar(imgui.StyleVar.Alpha, alpha)
  imgui.PushStyleColor(imgui.Col.Button, imgui.Vec4(r, g, b, 1.0))
  imgui.PushStyleColor(imgui.Col.ButtonHovered, imgui.Vec4(min(1.0, r + 0.12), min(1.0, g + 0.12), min(1.0, b + 0.12), 1.0))
  imgui.PushStyleColor(imgui.Col.ButtonActive, imgui.Vec4(max(0.0, r - 0.08), max(0.0, g - 0.08), max(0.0, b - 0.08), 1.0))
  try:
    return bool(imgui.Button(display))
  finally:
    imgui.PopStyleColor(3)
    imgui.PopStyleVar(1)


class ViewerPlugin(plugin.ViewerPlugin):
  """Dear ImGui controls for slicing DragonBot's 3D reach sphere & testing IK targets."""

  snap: user_messages.WorkspaceSnapshot = user_messages.WorkspaceSnapshot()

  @messages.handler
  def on_snapshot(self, snapshot: user_messages.WorkspaceSnapshot) -> None:
    self.snap = snapshot

  def _emit_view(
      self,
      slice_mode: str | None = None,
      slice_z_m: float | None = None,
      slice_y_m: float | None = None,
      show_safe: bool | None = None,
      show_self_cut: bool | None = None,
      show_floor_cut: bool | None = None,
      show_sphere_ref: bool | None = None,
      show_floor_rings: bool | None = None,
  ) -> None:
    s = self.snap
    self.viewer.send_to_sim(
        user_messages.SetViewConfigEvent(
            slice_mode=s.slice_mode if slice_mode is None else slice_mode,
            slice_z_m=s.slice_z_m if slice_z_m is None else slice_z_m,
            slice_y_m=s.slice_y_m if slice_y_m is None else slice_y_m,
            show_safe=s.show_safe if show_safe is None else show_safe,
            show_self_cut=s.show_self_cut if show_self_cut is None else show_self_cut,
            show_floor_cut=s.show_floor_cut if show_floor_cut is None else show_floor_cut,
            show_sphere_ref=s.show_sphere_ref if show_sphere_ref is None else show_sphere_ref,
            show_floor_rings=s.show_floor_rings if show_floor_rings is None else show_floor_rings,
        )
    )

  def _emit_probe(
      self,
      xyz: list[float] | None = None,
      pitch: float | None = None,
      roll: float | None = None,
      yaw: float | None = None,
      floor_mm: float | None = None,
  ) -> None:
    s = self.snap
    p = s.target_xyz if xyz is None else xyz
    self.viewer.send_to_sim(
        user_messages.SetProbeTargetEvent(
            target_xyz=(float(p[0]), float(p[1]), float(p[2])),
            pitch_deg=s.pitch_deg if pitch is None else float(pitch),
            roll_deg=s.roll_deg if roll is None else float(roll),
            yaw_deg=s.yaw_deg if yaw is None else float(yaw),
            floor_clearance_mm=s.floor_clearance_mm if floor_mm is None else float(floor_mm),
        )
    )

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    s = self.snap
    imgui.SetNextWindowPos(imgui.Vec2(14, 14), imgui.Cond.FirstUseEver)
    imgui.SetNextWindowSize(imgui.Vec2(370, 620), imgui.Cond.FirstUseEver)
    if not imgui.Begin("DragonBot V0.2 — 3D Operating Range###ws_panel"):
      imgui.End()
      return

    _colored_text("Calibrated Reach Sphere (Cut by Ground + Base/Arm)", (0.55, 0.88, 1.0, 1.0))
    imgui.TextUnformatted(
        f"Shoulder: [{s.shoulder_pos[0]:.3f}, {s.shoulder_pos[1]:.3f}, {s.shoulder_pos[2]:.3f}] m  |  R={s.max_radius_m:.3f} m"
    )
    imgui.TextUnformatted(
        f"Front Bumper: x=+0.275 m  |  Floor Shoe Arc: x=[0.47, 0.74] m"
    )
    imgui.Separator()

    # 1. Slice Mode
    imgui.TextUnformatted("View Slice:")
    if _toggle_button("X-Z Side Cut", "mode_xz", s.slice_mode == "xz_slice"):
      self._emit_view(slice_mode="xz_slice")
    imgui.SameLine()
    if _toggle_button("X-Y Floor Slice", "mode_xy", s.slice_mode == "xy_slice"):
      self._emit_view(slice_mode="xy_slice")
    imgui.SameLine()
    if _toggle_button("3D Shell", "mode_3d", s.slice_mode == "3d_shell"):
      self._emit_view(slice_mode="3d_shell")

    if s.slice_mode == "xz_slice":
      changed, y_val = imgui.SliderFloat("Slice Y (m)###slice_y", float(s.slice_y_m), -0.45, 0.45, "%.2f m")
      if changed:
        self._emit_view(slice_y_m=y_val)
    elif s.slice_mode == "xy_slice":
      changed, z_val = imgui.SliderFloat("Slice Height Z (m)###slice_z", float(s.slice_z_m), 0.05, 1.05, "%.2f m")
      if changed:
        self._emit_view(slice_z_m=z_val)
      if imgui.Button("Shoe 0.08m###z_shoe"):
        self._emit_view(slice_z_m=0.08)
      imgui.SameLine()
      if imgui.Button("Bottle 0.15m###z_bot"):
        self._emit_view(slice_z_m=0.15)
      imgui.SameLine()
      if imgui.Button("Shelf 0.40m###z_shf"):
        self._emit_view(slice_z_m=0.40)
      imgui.SameLine()
      if imgui.Button("Desk 0.70m###z_dsk"):
        self._emit_view(slice_z_m=0.70)

    imgui.TextUnformatted(
        f"Active Safe Bounds: X=[{s.slice_x_min:.2f},{s.slice_x_max:.2f}] "
        f"Y=[{s.slice_y_min:.2f},{s.slice_y_max:.2f}] Z=[{s.slice_z_min:.2f},{s.slice_z_max:.2f}]"
    )
    imgui.Separator()

    # 2. Layer toggles
    imgui.TextUnformatted("Collision Cutaway Layers:")
    if _toggle_button("Safe (Green)", "lyr_safe", s.show_safe, (0.14, 0.68, 0.40)):
      self._emit_view(show_safe=not s.show_safe)
    imgui.SameLine()
    if _toggle_button("Self-Cut (Red)", "lyr_self", s.show_self_cut, (0.80, 0.22, 0.22)):
      self._emit_view(show_self_cut=not s.show_self_cut)
    imgui.SameLine()
    if _toggle_button("Floor-Cut (Amber)", "lyr_flr", s.show_floor_cut, (0.85, 0.56, 0.10)):
      self._emit_view(show_floor_cut=not s.show_floor_cut)

    if _toggle_button("Outer Sphere Ref", "lyr_sph", s.show_sphere_ref, (0.35, 0.50, 0.78)):
      self._emit_view(show_sphere_ref=not s.show_sphere_ref)
    imgui.SameLine()
    if _toggle_button("Floor Arcs", "lyr_rng", s.show_floor_rings, (0.18, 0.65, 0.55)):
      self._emit_view(show_floor_rings=not s.show_floor_rings)

    imgui.Separator()

    # 3. Live Interactive IK Target Probe
    _colored_text("Interactive 3D Grasp Probe (Live IK + CollisionGuard)", (0.95, 0.85, 0.45, 1.0))

    status_colors = {
        "SAFE": (0.20, 0.95, 0.45, 1.0),
        "FLOOR_CUT": (1.0, 0.72, 0.15, 1.0),
        "SELF_COLLIDE": (1.0, 0.28, 0.25, 1.0),
        "OUT_OF_REACH": (0.70, 0.72, 0.78, 1.0),
    }
    _colored_text(f"STATUS: {s.probe_status} — {s.probe_detail}", status_colors.get(s.probe_status, (1, 1, 1, 1)))
    imgui.TextUnformatted(
        f"Dist ahead of bumper: {s.bumper_dist_cm:+.1f} cm  |  IK err: {s.ik_pos_err_mm:.1f} mm / {s.ik_rot_err_deg:.1f} deg"
    )

    xyz = list(s.target_xyz)
    cx, xyz[0] = imgui.SliderFloat("Target X (m)###px", float(xyz[0]), 0.15, 0.95, "%.3f m")
    cy, xyz[1] = imgui.SliderFloat("Target Y (m)###py", float(xyz[1]), -0.55, 0.55, "%.3f m")
    cz, xyz[2] = imgui.SliderFloat("Target Z (m)###pz", float(xyz[2]), 0.01, 1.05, "%.3f m")
    cp, p_deg = imgui.SliderFloat("Hand Pitch (deg)###pp", float(s.pitch_deg), -30.0, 80.0, "%.0f deg")
    cr, r_deg = imgui.SliderFloat("Hand Roll (deg)###pr", float(s.roll_deg), -100.0, 100.0, "%.0f deg")
    cf, f_mm = imgui.SliderFloat("Floor Margin (mm)###pfm", float(s.floor_clearance_mm), 5.0, 50.0, "%.0f mm")
    if cx or cy or cz or cp or cr or cf:
      self._emit_probe(xyz=xyz, pitch=p_deg, roll=r_deg, floor_mm=f_mm)

    imgui.TextUnformatted("Quick Target Presets:")
    if imgui.Button("Bottle Now [0.72,-0.10,0.15]###pre_bot"):
      self._emit_probe(xyz=[0.72, -0.10, 0.15], pitch=45.0, roll=0.0)
    imgui.SameLine()
    if imgui.Button("Shoe Floor [0.60,0,0.06]###pre_shoe"):
      self._emit_probe(xyz=[0.60, 0.0, 0.06], pitch=45.0, roll=0.0)

    if imgui.Button("Shoe Shelf [0.75,0,0.40]###pre_shf"):
      self._emit_probe(xyz=[0.75, 0.0, 0.40], pitch=15.0, roll=0.0)
    imgui.SameLine()
    if imgui.Button("Base Cutout [0.35,0,0.15]###pre_self"):
      self._emit_probe(xyz=[0.35, 0.0, 0.15], pitch=45.0, roll=0.0)

    if imgui.Button("Floor Cut [0.58,0,0.02]###pre_flr"):
      self._emit_probe(xyz=[0.58, 0.0, 0.02], pitch=60.0, roll=0.0)
    imgui.SameLine()
    if imgui.Button("Outer Limit [0.88,0,0.10]###pre_out"):
      self._emit_probe(xyz=[0.88, 0.0, 0.10], pitch=45.0, roll=0.0)

    imgui.End()

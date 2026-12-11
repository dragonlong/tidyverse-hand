"""Viewer-side Dear ImGui panel for the Dragonbot Digital Twin & Calibration Studio."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import time

import mujoco
import numpy as np
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

_DIR = Path(__file__).resolve().parent
if str(_DIR) not in sys.path:
  sys.path.insert(0, str(_DIR))

from camera_feeds import CalibratedCameraStreamer
from collision_guard import YAM_JOINT_HIGH, YAM_JOINT_LOW
import messages as user_messages

imgui = app_plugins.imgui

_JOINT_LABELS = [
    "J1 Base Yaw",
    "J2 Shoulder",
    "J3 Elbow",
    "J4 Wrist Pitch",
    "J5 Wrist Yaw",
    "J6 Wrist Roll",
]

_HAND_SLIDER_LABELS = [
    "Thumb Abd",
    "Thumb Flex",
    "Index",
    "Middle",
    "Ring",
    "Pinky",
]

_ARM_PRESET_Q = {
    "home":    [0.0, 0.00, 0.00,  0.00, 0.0, 0.0],
    "ready":   [0.10, 1.65, 1.35, -0.35, 0.18, 0.0],
    "forward": [0.0, 1.45, 1.25,  0.20, 0.0, 0.0],
    "floor":   [0.0, 2.35, 1.15,  0.45, 0.0, 0.0],
}

# Canonical 21-landmark hand skeleton edges (OpenXR / hand-tracking-sdk JointName order)
_HAND_BONE_EDGES: tuple[tuple[int, int], ...] = (
    (0, 1), (1, 2), (2, 3), (3, 4),        # Thumb (tip=4)
    (0, 5), (5, 6), (6, 7), (7, 8),        # Index (tip=8 -> BTN 1 Green)
    (0, 9), (9, 10), (10, 11), (11, 12),   # Middle (tip=12 -> BTN 2 Cyan)
    (0, 13), (13, 14), (14, 15), (15, 16), # Ring (tip=16 -> BTN 3 Red)
    (0, 17), (17, 18), (18, 19), (19, 20), # Pinky (tip=20)
    (5, 9), (9, 13), (13, 17),             # Palm knuckle arch
)
_EYE3_FLAT = np.eye(3, dtype=np.float64).ravel()


def _make_sphere_geom(pos: np.ndarray, radius: float, rgba: tuple[float, float, float, float]) -> mujoco.MjvGeom:
  g = mujoco.MjvGeom()
  mujoco.mjv_initGeom(
      g,
      mujoco.mjtGeom.mjGEOM_SPHERE,
      np.array([radius, 0.0, 0.0], dtype=np.float64),
      np.asarray(pos, dtype=np.float64),
      _EYE3_FLAT,
      np.array(rgba, dtype=np.float32),
  )
  return g


def _make_capsule_geom(
    p0: np.ndarray, p1: np.ndarray, radius: float, rgba: tuple[float, float, float, float]
) -> mujoco.MjvGeom:
  g = mujoco.MjvGeom()
  mujoco.mjv_initGeom(
      g,
      mujoco.mjtGeom.mjGEOM_CAPSULE,
      np.zeros(3, dtype=np.float64),
      np.zeros(3, dtype=np.float64),
      _EYE3_FLAT,
      np.array(rgba, dtype=np.float32),
  )
  mujoco.mjv_connector(
      g,
      mujoco.mjtGeom.mjGEOM_CAPSULE,
      float(radius),
      np.asarray(p0, dtype=np.float64),
      np.asarray(p1, dtype=np.float64),
  )
  return g


def _make_box_geom(
    pos: np.ndarray, size: tuple[float, float, float], rot3x3: np.ndarray, rgba: tuple[float, float, float, float]
) -> mujoco.MjvGeom:
  g = mujoco.MjvGeom()
  mujoco.mjv_initGeom(
      g,
      mujoco.mjtGeom.mjGEOM_BOX,
      np.array(size, dtype=np.float64),
      np.asarray(pos, dtype=np.float64),
      np.asarray(rot3x3, dtype=np.float64).ravel(),
      np.array(rgba, dtype=np.float32),
  )
  return g


def _make_cylinder_geom(
    pos: np.ndarray, radius: float, half_len: float, rot3x3: np.ndarray, rgba: tuple[float, float, float, float]
) -> mujoco.MjvGeom:
  g = mujoco.MjvGeom()
  mujoco.mjv_initGeom(
      g,
      mujoco.mjtGeom.mjGEOM_CYLINDER,
      np.array([radius, half_len, 0.0], dtype=np.float64),
      np.asarray(pos, dtype=np.float64),
      np.asarray(rot3x3, dtype=np.float64).ravel(),
      np.array(rgba, dtype=np.float32),
  )
  return g


def _render_ctrl_button_row(
    badge: str,
    action_desc: str,
    pressed: bool,
    val_01: float | None,
    visible: bool,
    rgb: tuple[float, float, float],
) -> None:
  """Draws one annotated physical Quest 3 Controller button with live click & analog bar."""
  r, g, b = rgb
  state_txt = "PRESSED!" if (visible and pressed) else (f"{val_01 * 100.0:.0f}%" if (visible and val_01 is not None) else ("idle" if visible else "off"))
  btn_a = 1.0 if (visible and pressed) else (0.55 if visible else 0.25)
  imgui.PushStyleVar(imgui.StyleVar.Alpha, btn_a)
  imgui.PushStyleColor(imgui.Col.Button, imgui.Vec4(r, g, b, 1.0))
  imgui.PushStyleColor(imgui.Col.ButtonHovered, imgui.Vec4(r, g, b, 1.0))
  imgui.PushStyleColor(imgui.Col.ButtonActive, imgui.Vec4(r, g, b, 1.0))
  try:
    imgui.Button(f"{'* ' if (visible and pressed) else ''}{badge} [{state_txt}]###cbtn_{badge}")
  finally:
    imgui.PopStyleColor(3)
    imgui.PopStyleVar(1)
  imgui.SameLine()
  _colored_text(
      action_desc,
      (min(1.0, r + 0.25), min(1.0, g + 0.25), min(1.0, b + 0.25), 1.0)
      if (visible and pressed)
      else (0.86, 0.88, 0.92, 1.0),
  )
  if val_01 is not None:
    bar_col = (r, g, b, 1.0) if (visible and pressed) else (r * 0.72, g * 0.72, b * 0.72, 0.85)
    imgui.PushStyleColor(imgui.Col.PlotHistogram, imgui.Vec4(*bar_col))
    try:
      imgui.ProgressBar(float(val_01) if visible else 0.0, imgui.Vec2(-1.0, 12.0), f"{badge} squeeze: {state_txt}")
    finally:
      imgui.PopStyleColor(1)


def _render_pinch_button_row(
    badge: str,
    fingers_desc: str,
    action_desc: str,
    dist_mm: float,
    pressed: bool,
    visible: bool,
    rgb: tuple[float, float, float],
    thresh_mm: float = 32.0,
) -> None:
  """Draws one annotated virtual pinch-button indicator with live distance gauge."""
  r, g, b = rgb
  # Proximity fill: 0.0 when >= 95 mm apart, 1.0 when <= thresh_mm (clicked!)
  fill = max(0.0, min(1.0, (95.0 - dist_mm) / max(1.0, 95.0 - thresh_mm))) if visible else 0.0
  state_txt = "PRESSED!" if (visible and pressed) else (f"{dist_mm:.0f} mm" if visible else "hand not seen")

  # Highlighted pill badge showing exact button status
  btn_a = 1.0 if (visible and pressed) else (0.55 if visible else 0.25)
  imgui.PushStyleVar(imgui.StyleVar.Alpha, btn_a)
  imgui.PushStyleColor(imgui.Col.Button, imgui.Vec4(r, g, b, 1.0))
  imgui.PushStyleColor(imgui.Col.ButtonHovered, imgui.Vec4(r, g, b, 1.0))
  imgui.PushStyleColor(imgui.Col.ButtonActive, imgui.Vec4(r, g, b, 1.0))
  try:
    imgui.Button(f"{'* ' if pressed else ''}{badge} [{state_txt}]###pbtn_{badge}")
  finally:
    imgui.PopStyleColor(3)
    imgui.PopStyleVar(1)

  imgui.SameLine()
  _colored_text(
      f"{fingers_desc} -> {action_desc}",
      (min(1.0, r + 0.25), min(1.0, g + 0.25), min(1.0, b + 0.25), 1.0)
      if (visible and pressed)
      else (0.86, 0.88, 0.92, 1.0),
  )

  # Live proximity fill bar turning bright when clicked
  bar_col = (r, g, b, 1.0) if (visible and pressed) else (r * 0.75, g * 0.75, b * 0.75, 0.85)
  imgui.PushStyleColor(imgui.Col.PlotHistogram, imgui.Vec4(*bar_col))
  try:
    overlay = f"CLICKED! ({dist_mm:.0f} mm <= {thresh_mm:.0f} mm)" if (visible and pressed) else f"Pinch proximity ({state_txt})"
    imgui.ProgressBar(fill, imgui.Vec2(-1.0, 14.0), overlay)
  finally:
    imgui.PopStyleColor(1)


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
    active_rgb: tuple[float, float, float] = (0.16, 0.52, 0.86),
) -> bool:
  """Selectable toggle button: bright opaque when selected, dimmed (0.45 alpha) when unselected."""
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


def _action_button(
    label: str,
    widget_id: str,
    click_ts: dict[str, float],
    base_rgb: tuple[float, float, float] = (0.26, 0.34, 0.44),
    alpha: float = 0.90,
    flash_s: float = 0.35,
) -> bool:
  """One-shot action button that visibly flashes bright cyan/opaque on click."""
  now = time.monotonic()
  flashing = (now - click_ts.get(widget_id, -10.0)) < flash_s
  r, g, b = (0.20, 0.72, 0.90) if flashing else base_rgb
  a = 1.0 if flashing else alpha
  imgui.PushStyleVar(imgui.StyleVar.Alpha, a)
  imgui.PushStyleColor(imgui.Col.Button, imgui.Vec4(r, g, b, 1.0))
  imgui.PushStyleColor(imgui.Col.ButtonHovered, imgui.Vec4(min(1.0, r + 0.12), min(1.0, g + 0.12), min(1.0, b + 0.12), 1.0))
  imgui.PushStyleColor(imgui.Col.ButtonActive, imgui.Vec4(0.18, 0.78, 0.95, 1.0))
  try:
    pressed = bool(imgui.Button(f"{label}###{widget_id}"))
  finally:
    imgui.PopStyleColor(3)
    imgui.PopStyleVar(1)
  if pressed:
    click_ts[widget_id] = now
  return pressed


def _match_arm_preset(q: list[float]) -> str:
  if len(q) != 6:
    return ""
  for key, pq in _ARM_PRESET_Q.items():
    if max(abs(a - b) for a, b in zip(q, pq)) < 0.035:
      return key
  return ""


class ViewerPlugin(plugin.ViewerPlugin):
  """Interactive calibration, arm/hand control, self-collision HUD, and Robot-PC sync panel."""

  snap: user_messages.TwinSnapshot = user_messages.TwinSnapshot()
  window_open: bool = True

  # Local UI slider mirrors (synced from sim when idle)
  ui_q_deg: list[float] = [0.0] * 6
  ui_ee_pos: list[float] = [0.20, 0.0, 0.55]
  ui_ee_rpy: list[float] = [0.0, 0.0, 0.0]
  ui_hand: list[float] = [0.105, 0.0, 0.0, 0.0, 0.0, 0.0]
  ui_head_pt_deg: list[float] = [0.0, 0.0]
  ui_base: list[float] = [0.0, 0.0, 0.0]
  ui_sm_enabled: bool = True
  ui_sm_deadman: bool = True
  ui_sm_max_xy: float = 0.12
  ui_sm_max_wz: float = 0.40
  ui_q3_arm_scale: float = 1.50
  _initialized_from_sim: bool = False
  _click_ts: dict[str, float] = {}

  # Floating draggable/resizable calibrated camera window (wrist_cam + base_cam + optional head_cam)
  _cam_streamer: CalibratedCameraStreamer | None = None
  _cam_strip_open: bool = True
  _cam_snap_bottom_once: bool = False
  _cam_live: bool = True
  _cam_fps: float = 5.0
  _cam_show_head: bool = False
  _cam_source_mode: str = "sim"  # "sim" | "real"
  _cam_tex_ids: dict[str, int] = {}
  _cam_tex_seqs: dict[str, int] = {}
  _cam_pinned_bytes: dict[str, list[bytes]] = {}
  ui_real_arm_max_vel: float = 0.40

  @messages.handler
  def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
    if self in event.plugins and self._cam_streamer is not None:
      self._cam_streamer.stop()
      self._cam_streamer = None
      self._cam_tex_ids.clear()
      self._cam_tex_seqs.clear()

  @messages.handler
  def on_snapshot(self, snapshot: user_messages.TwinSnapshot) -> None:
    self.snap = snapshot
    if not self._initialized_from_sim:
      self.ui_q_deg = [math.degrees(v) for v in snapshot.target_arm_q]
      self.ui_ee_pos = list(snapshot.ee_pos_base)
      self.ui_ee_rpy = list(snapshot.ee_rpy_deg)
      self.ui_hand = list(snapshot.hand_sliders)
      self.ui_q3_arm_scale = float(snapshot.q3_arm_scale)
      self._initialized_from_sim = True
    elif snapshot.hand_preset in ("quest3", "pinch_2dof", "ego_replay"):
      self.ui_hand = list(snapshot.hand_sliders)
    if snapshot.bridge_armed:
      self.ui_q3_arm_scale = float(snapshot.q3_arm_scale)
      self.ui_real_arm_max_vel = float(snapshot.real_arm_max_vel)
    if snapshot.send_base_real:
      self.ui_sm_deadman = bool(snapshot.sm_require_deadman)
      self.ui_sm_max_xy = float(snapshot.sm_max_xy)
      self.ui_sm_max_wz = float(snapshot.sm_max_wz)
    if snapshot.q3_active and snapshot.q3_drive_arm:
      self.ui_ee_pos = list(snapshot.ee_pos_base)
      self.ui_ee_rpy = list(snapshot.ee_rpy_deg)
      self.ui_q_deg = [math.degrees(v) for v in snapshot.target_arm_q]

  def _sync_local_sliders(self) -> None:
    self.ui_q_deg = [math.degrees(v) for v in self.snap.target_arm_q]
    self.ui_ee_pos = list(self.snap.ee_pos_base)
    self.ui_ee_rpy = list(self.snap.ee_rpy_deg)
    self.ui_hand = list(self.snap.hand_sliders)

  @messages.handler
  def on_update(self, event: messages.UpdateEvent) -> None:
    """Renders live 3D Left Quest 3 Controller (with glowing buttons!) OR Left Hand skeleton in MuJoCo."""
    del event
    if self._cam_strip_open and self._cam_live:
      if self._cam_streamer is None:
        cams = ("wrist_cam", "base_cam", "head_cam") if self._cam_show_head else ("wrist_cam", "base_cam")
        self._cam_streamer = CalibratedCameraStreamer(width=240, height=180, target_hz=self._cam_fps, cameras=cams)
        self._cam_streamer.set_source_mode(self._cam_source_mode)
        self._cam_streamer.start()
      if self.viewer is not None and self.viewer.data is not None:
        self._cam_streamer.update_qpos(self.viewer.data.qpos)
    s = self.snap
    geoms: list[mujoco.MjvGeom] = []

    # 1. Physical Left Quest 3 Touch Plus Controller 3D Model (with live glowing buttons!)
    if s.xr_left_ctrl_active and len(s.xr_lc_vis_pos) == 3 and len(s.xr_lc_vis_rot) == 9:
      p0 = np.asarray(s.xr_lc_vis_pos, dtype=np.float64)
      R = np.asarray(s.xr_lc_vis_rot, dtype=np.float64).reshape(3, 3)

      def _w(local_xyz: tuple[float, float, float]) -> np.ndarray:
        return p0 + R @ np.asarray(local_xyz, dtype=np.float64)

      # Controller handle (dark slate; subtle emerald rim tint when GRIP clutch held)
      body_rgba = (0.16, 0.34, 0.24, 0.95) if s.xr_lc_grip else (0.18, 0.20, 0.25, 0.95)
      geoms.append(_make_capsule_geom(_w((-0.02, 0.0, -0.075)), _w((0.015, 0.0, 0.025)), 0.020, body_rgba))
      # Top faceplate disc (Quest 3 Touch Plus flat top)
      geoms.append(_make_cylinder_geom(_w((0.020, 0.0, 0.032)), 0.032, 0.008, R, (0.24, 0.27, 0.32, 0.95)))

      # Live 3D Orientation Triad (Red=+X Fwd, Green=+Y Left, Blue=+Z Up)
      geoms.append(_make_capsule_geom(p0, _w((0.095, 0.0, 0.0)), 0.003, (0.95, 0.25, 0.25, 0.85)))
      geoms.append(_make_capsule_geom(p0, _w((0.0, 0.075, 0.0)), 0.003, (0.25, 0.95, 0.35, 0.85)))
      geoms.append(_make_capsule_geom(p0, _w((0.0, 0.0, 0.075)), 0.003, (0.25, 0.55, 1.00, 0.85)))

      # [GRIP] Side squeeze button -> GREEN (lights bright neon green & expands when held!)
      grip_rgba = (0.20, 1.00, 0.45, 1.0) if s.xr_lc_grip else (0.16, 0.58, 0.30, 0.85)
      grip_r = 0.014 if s.xr_lc_grip else 0.009
      geoms.append(_make_capsule_geom(_w((0.0, -0.022, -0.045)), _w((0.012, -0.022, -0.005)), grip_r, grip_rgba))

      # [TRIGGER] Front index trigger -> AMBER/ORANGE
      trig_rgba = (1.00, 0.68, 0.15, 1.0) if s.xr_lc_trigger else (0.72, 0.48, 0.18, 0.85)
      trig_r = 0.014 if s.xr_lc_trigger else 0.009
      geoms.append(_make_capsule_geom(_w((0.038, 0.0, -0.015)), _w((0.046, 0.0, 0.012)), trig_r, trig_rgba))

      # [X Button] Lower face button -> CYAN (Arm / Standby Right Hand)
      x_rgba = (0.15, 0.95, 1.00, 1.0) if s.xr_lc_btn_x else (0.16, 0.58, 0.72, 0.90)
      geoms.append(_make_sphere_geom(_w((0.010, -0.015, 0.044)), 0.012 if s.xr_lc_btn_x else 0.0075, x_rgba))

      # [Y Button] Upper face button -> RED (Start / Stop Ego Record)
      y_rgba = (1.00, 0.25, 0.35, 1.0) if s.xr_lc_btn_y else (0.72, 0.24, 0.30, 0.90)
      geoms.append(_make_sphere_geom(_w((0.028, -0.014, 0.044)), 0.012 if s.xr_lc_btn_y else 0.0075, y_rgba))

      # [Thumbstick] Physically tilts in 3D with stick_x / stick_y, glows GOLD when clicked!
      sx = float(s.xr_lc_stick_xy[0]) if len(s.xr_lc_stick_xy) >= 2 else 0.0
      sy = float(s.xr_lc_stick_xy[1]) if len(s.xr_lc_stick_xy) >= 2 else 0.0
      st_base = _w((0.024, 0.012, 0.040))
      st_top = _w((0.024 - sy * 0.014, 0.012 - sx * 0.014, 0.058))
      st_rgba = (1.00, 0.88, 0.20, 1.0) if s.xr_lc_btn_stick else (0.85, 0.88, 0.92, 0.95)
      geoms.append(_make_capsule_geom(st_base, st_top, 0.0045, st_rgba))
      geoms.append(_make_sphere_geom(st_top, 0.011 if s.xr_lc_btn_stick else 0.0085, st_rgba))

    # 2. Fallback: Bare Left Hand 21-joint skeleton (when using hand-tracking-streamer dual hand)
    elif s.q3_left_active and len(s.q3_left_landmarks_3d) == 21:
      pts = np.asarray(s.q3_left_landmarks_3d, dtype=np.float64)
      # Skeleton bone color turns vivid green while Arm Clutch (BTN 1) is held!
      bone_rgba = (0.20, 0.95, 0.50, 0.92) if s.q3_left_index_pinched else (0.45, 0.72, 0.96, 0.78)
      for a, b in _HAND_BONE_EDGES:
        if float(np.linalg.norm(pts[b] - pts[a])) > 1e-4:
          geoms.append(_make_capsule_geom(pts[a], pts[b], 0.0045, bone_rgba))

      # Joint spheres with distinct color-coded button fingertips matching the ImGui panel
      tip_styles: dict[int, tuple[float, tuple[float, float, float, float]]] = {
          0:  (0.011, (0.90, 0.90, 0.95, 0.90)),  # Wrist
          4:  (0.012, (1.00, 0.88, 0.25, 1.00)),  # Thumb Tip (Gold — common button contact)
          8:  (0.016 if s.q3_left_index_pinched else 0.011, (0.20, 1.00, 0.45, 1.00) if s.q3_left_index_pinched else (0.18, 0.78, 0.38, 0.95)),   # Index Tip = BTN 1 (Green)
          12: (0.016 if s.q3_left_middle_pinched else 0.011, (0.15, 0.95, 1.00, 1.00) if s.q3_left_middle_pinched else (0.18, 0.72, 0.88, 0.95)), # Middle Tip = BTN 2 (Cyan)
          16: (0.016 if s.q3_left_ring_pinched else 0.011, (1.00, 0.25, 0.35, 1.00) if s.q3_left_ring_pinched else (0.85, 0.28, 0.34, 0.95)),     # Ring Tip = BTN 3 (Red)
          20: (0.007, (0.65, 0.68, 0.72, 0.75)),  # Pinky Tip
      }
      for idx in range(21):
        rad, rgba = tip_styles.get(idx, (0.006, (0.75, 0.85, 0.95, 0.82)))
        geoms.append(_make_sphere_geom(pts[idx], rad, rgba))

      # Glowing 3D pinch-contact beams between Thumb Tip (#4) and each button fingertip!
      for tip_idx, dist_mm, pressed, col_rgb in (
          (8,  s.q3_left_pinch_mm,      s.q3_left_index_pinched,  (0.20, 1.00, 0.45)),
          (12, s.q3_left_mid_pinch_mm,  s.q3_left_middle_pinched, (0.15, 0.95, 1.00)),
          (16, s.q3_left_ring_pinch_mm, s.q3_left_ring_pinched,   (1.00, 0.25, 0.35)),
      ):
        if pressed or dist_mm < 65.0:
          beam_rad = 0.0065 if pressed else 0.0028
          beam_alpha = 1.0 if pressed else 0.48
          if float(np.linalg.norm(pts[tip_idx] - pts[4])) > 1e-4:
            geoms.append(_make_capsule_geom(pts[4], pts[tip_idx], beam_rad, (*col_rgb, beam_alpha)))
          if pressed:
            # Bright glowing contact bead right at the pinch midpoint!
            mid = 0.5 * (pts[4] + pts[tip_idx])
            geoms.append(_make_sphere_geom(mid, 0.013, (*col_rgb, 1.0)))

    self.viewer.extra_geoms[:] = geoms

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    del event
    if self._cam_strip_open:
      self._build_camera_strip_gui()
    if not self.window_open:
      return
    expanded, self.window_open = imgui.Begin(
        "DragonBot V0.3 Digital Twin & Quest 3 Teleop###DragonbotDigitalTwin", self.window_open
    )
    try:
      if not expanded:
        return

      s = self.snap

      # ── 1. Safety & Robot-PC Bridge Header ────────────────────────────────
      if s.bridge_estop:
        mode_str, mode_col = "E-STOP ACTIVE (HOLDING)", (1.0, 0.30, 0.30, 1.0)
      elif not s.collision_safe:
        mode_str, mode_col = "COLLISION GUARD BLOCKED", (1.0, 0.35, 0.30, 1.0)
      elif s.bridge_armed:
        mode_str, mode_col = f"ARMED LIVE SYNC ({s.bridge_latency_ms:.0f} ms)", (1.0, 0.68, 0.18, 1.0)
      elif s.bridge_connected:
        mode_str, mode_col = f"CONNECTED — PREVIEW ONLY ({s.bridge_latency_ms:.0f} ms)", (0.35, 0.90, 0.50, 1.0)
      else:
        mode_str, mode_col = "OFFLINE — SIM PREVIEW ONLY", (0.72, 0.75, 0.80, 1.0)

      _colored_text(f"State: {mode_str}", mode_col)
      if s.bridge_fault:
        _colored_text(f"Alert: {s.bridge_fault}", (1.0, 0.45, 0.35, 1.0))
      if s.hand_latched:
        _colored_text(
            "LATCHED OPEN: Aero Hand overcurrent/thermal latch active on Robot PC!",
            (1.0, 0.25, 0.25, 1.0),
        )
      if s.safety_guard_alert:
        _colored_text(f"Guard: {s.safety_guard_alert}", (1.0, 0.80, 0.32, 1.0))

      if _action_button("Connect/Retry", "bridge_connect", self._click_ts, (0.24, 0.36, 0.48)):
        self.viewer.send_to_sim(user_messages.BridgeAction(action="connect"))
      imgui.SameLine()
      if _action_button("Sync Twin <- Real", "bridge_sync", self._click_ts, (0.20, 0.45, 0.58)):
        self.viewer.send_to_sim(user_messages.BridgeAction(action="sync_from_real"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _action_button("SAFE PARK [0..0]", "bridge_park", self._click_ts, (0.20, 0.48, 0.38)):
        self.ui_base = [0.0, 0.0, 0.0]
        self.viewer.send_to_sim(user_messages.BridgeAction(action="park"))
        self._initialized_from_sim = False

      if not s.bridge_armed:
        if _action_button("ARM REAL ROBOT", "bridge_arm_toggle", self._click_ts, (0.16, 0.58, 0.28), alpha=1.0):
          self.viewer.send_to_sim(user_messages.BridgeAction(action="arm"))
      else:
        if _action_button("* ARMED -> Click to DISARM", "bridge_arm_toggle", self._click_ts, (0.85, 0.46, 0.10), alpha=1.0):
          self.ui_base = [0.0, 0.0, 0.0]
          self.viewer.send_to_sim(user_messages.BridgeAction(action="disarm"))
      imgui.SameLine()
      estop_lbl = "* E-STOP ACTIVE" if s.bridge_estop else "E-STOP / HOLD"
      if _action_button(
          estop_lbl,
          "bridge_estop",
          self._click_ts,
          (0.82, 0.16, 0.16),
          alpha=1.0 if (s.bridge_armed or s.bridge_estop) else 0.65,
      ):
        self.ui_base = [0.0, 0.0, 0.0]
        self.viewer.send_to_sim(user_messages.BridgeAction(action="estop"))

      # Per-Subsystem Real Output Gates (Stage 2 Hand-Only vs Stage 3 Arm+Hand; Base OFF!)
      def _send_gates(
          *,
          arm: bool | None = None,
          hand: bool | None = None,
          base: bool | None = None,
          vel: float | None = None,
      ) -> None:
        self.viewer.send_to_sim(
            user_messages.SetRealSafetyGates(
                send_arm_real=s.send_arm_real if arm is None else arm,
                send_hand_real=s.send_hand_real if hand is None else hand,
                send_base_real=s.send_base_real if base is None else base,
                real_arm_max_vel=self.ui_real_arm_max_vel if vel is None else vel,
            )
        )

      imgui.TextUnformatted("Real Output Gates (Hardware Damage Guard):")
      if _toggle_button(
          "Send Hand Cmd (Real)", "gate_hand_real", s.send_hand_real, (0.16, 0.64, 0.42)
      ):
        _send_gates(hand=not s.send_hand_real)
      imgui.SameLine()
      if _toggle_button(
          "Send Arm Cmd (Real)", "gate_arm_real", s.send_arm_real, (0.86, 0.46, 0.14)
      ):
        _send_gates(arm=not s.send_arm_real)
      imgui.SameLine()
      if _toggle_button(
          "Send Base Cmd (Real)", "gate_base_real", s.send_base_real, (0.82, 0.22, 0.22)
      ):
        _send_gates(base=not s.send_base_real)
      rv_ch, self.ui_real_arm_max_vel = imgui.SliderFloat(
          "Real Arm Vel Cap (rad/s)##real_arm_vel", self.ui_real_arm_max_vel, 0.15, 0.55
      )
      if rv_ch:
        _send_gates(vel=self.ui_real_arm_max_vel)

      # Top-Bar 1-Click Parallel-Gripper Stick-Axis Switcher (+X / +-Y / +Z + Quick Hand Reset!)
      in_claw_top = s.q3_rot_mode in ("claw_soft3d", "floor_claw_4dof")
      imgui.TextUnformatted("Parallel-Gripper Axis (or 1x Tap Left [Y] to cycle):")
      if _toggle_button("+X Forward (Shoe)", "top_ax_x", in_claw_top and s.claw_stick_axis == "forward_x", (0.16, 0.68, 0.42)):
        self.viewer.send_to_sim(user_messages.Quest3Action(action="pick_stick_forward"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _toggle_button("+-Y Lateral (Base)", "top_ax_y", in_claw_top and s.claw_stick_axis == "lateral_y", (0.20, 0.60, 0.58)):
        self.viewer.send_to_sim(user_messages.Quest3Action(action="pick_stick_lateral"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _toggle_button("+Z Vertical (Bottle)", "top_ax_z", in_claw_top and s.claw_stick_axis == "bottle_z", (0.20, 0.54, 0.76)):
        self.viewer.send_to_sim(user_messages.Quest3Action(action="pick_stick_bottle"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _action_button("Reset Hand", "top_reset_h", self._click_ts, (0.18, 0.50, 0.64), alpha=0.95):
        self.viewer.send_to_sim(user_messages.BridgeAction(action="reset_hand"))
        self._initialized_from_sim = False

      # Live 2-DOF Pinch Parallel-Gripper Closure Gauge + Dry-Run Bend [0..1] tester right in top bar!
      if s.hand_control_mode == "pinch_2dof":
        p_col = (0.20, 0.90, 0.48, 1.0) if (s.q3_drive_hand or s.dry_run_active) else (0.55, 0.62, 0.70, 0.85)
        imgui.PushStyleColor(imgui.Col.PlotHistogram, imgui.Vec4(*p_col))
        try:
          if s.dry_run_active:
            st_lbl = s.dry_run_phase or "DRY-RUN"
          elif s.q3_drive_hand:
            st_lbl = "LIVE"
          else:
            st_lbl = "STANDBY (Tap [X])"
          cur_txt = (
              f" | Th:{s.hand_thumb_current_ma:.0f}mA 4F:{s.hand_f4_current_ma:.0f}mA"
              if s.has_real_hand
              else ""
          )
          imgui.ProgressBar(
              float(s.pinch_closure_01),
              imgui.Vec2(-1.0, 16.0),
              f"2-DOF Jaw u={s.pinch_closure_01:.2f} [{st_lbl}]{cur_txt}",
          )
        finally:
          imgui.PopStyleColor(1)
        if _toggle_button(
            "Stop Dry-Run" if s.dry_run_active else "Dry-Run 0->1->0",
            "top_dry_run",
            s.dry_run_active,
            (0.18, 0.70, 0.42),
        ):
          self.viewer.send_to_sim(user_messages.Quest3Action(action="toggle_dry_run"))
        imgui.SameLine()
        imgui.TextUnformatted("Hold:")
        for hold_s in (2.0, 5.0, 10.0, 20.0):
          imgui.SameLine()
          if _toggle_button(
              f"{int(hold_s)}s",
              f"top_hold_{int(hold_s)}",
              abs(float(s.dry_run_hold_s) - hold_s) < 0.5,
              (0.20, 0.58, 0.72),
          ):
            self.viewer.send_to_sim(
                user_messages.Quest3Action(action="set_dry_run_hold", dry_run_hold_s=hold_s)
            )
        for u_lbl, u_val, wid in (("u=0.0", 0.0, "u0"), ("u=0.5", 0.5, "u5"), ("u=1.0", 1.0, "u1")):
          if _action_button(u_lbl, f"top_{wid}", self._click_ts, (0.24, 0.46, 0.66), alpha=0.90):
            self.viewer.send_to_sim(user_messages.Quest3Action(action="set_pinch_u", pinch_u=u_val))
          imgui.SameLine()
        imgui.SetNextItemWidth(140.0)
        u_ch, u_new = imgui.SliderFloat("##top_pinch_u", float(s.pinch_closure_01), 0.0, 1.0, "u=%.2f")
        if u_ch:
          self.viewer.send_to_sim(user_messages.Quest3Action(action="set_pinch_u", pinch_u=float(u_new)))

      # ── 2. Self-Collision Guard Status ────────────────────────────────────
      imgui.Separator()
      clear_str = f"{s.min_clearance_mm:.1f} mm" if s.min_clearance_mm < 500.0 else ">500 mm"
      _colored_text(
          f"Self-Collision Guard: {'CLEAR' if s.collision_safe else 'BLOCKED'} "
          f"(min clearance: {clear_str})",
          (0.40, 0.90, 0.50, 1.0) if s.collision_safe else (1.0, 0.35, 0.30, 1.0),
      )
      if not s.collision_safe:
        _colored_text(f"  {s.collision_msg}", (1.0, 0.45, 0.35, 1.0))

      flr_is_25 = s.finger_floor_clearance_mm >= 18.0
      flr_is_5 = 0.0 < s.finger_floor_clearance_mm < 18.0
      flr_is_scoop = s.finger_floor_clearance_mm <= 0.0
      if _toggle_button("25mm Calib", "flr_25", flr_is_25, (0.16, 0.52, 0.80)):
        self.viewer.send_to_sim(user_messages.SetFloorClearance(clearance_mm=25.0, finger_clearance_mm=25.0))
      imgui.SameLine()
      if _toggle_button("5mm Hover", "flr_5", flr_is_5, (0.16, 0.56, 0.72)):
        self.viewer.send_to_sim(user_messages.SetFloorClearance(clearance_mm=20.0, finger_clearance_mm=5.0))
      imgui.SameLine()
      if _toggle_button("Floor Scoop (-5mm tip)", "flr_scoop", flr_is_scoop, (0.18, 0.64, 0.44)):
        self.viewer.send_to_sim(user_messages.SetFloorClearance(clearance_mm=20.0, finger_clearance_mm=-5.0))
      imgui.SameLine()
      imgui.TextUnformatted(f"[wrist {s.floor_clearance_mm:.0f} | tip {s.finger_floor_clearance_mm:+.0f} mm]")

      # ── 2b. Calibrated V0.3 Cameras (3x) & 2-DOF Pan-Tilt Head ──────────
      imgui.Separator()
      imgui.TextUnformatted("DragonBot V0.3 Cameras (3x)  |  Switch POV: Camera menu or [ / ]")
      if _toggle_button(
          "3D Camera FOV Frustums",
          "cam_fov_toggle",
          s.show_camera_frustums,
          (0.14, 0.56, 0.72),
      ):
        self.viewer.send_to_sim(
            user_messages.SetShowCameraFrustums(show=not s.show_camera_frustums)
        )
      imgui.SameLine()
      if _toggle_button(
          "Bottom Cam Strip",
          "cam_strip_toggle",
          self._cam_strip_open,
          (0.18, 0.58, 0.46),
      ):
        self._cam_strip_open = not self._cam_strip_open
        if self._cam_streamer is not None:
          self._cam_streamer.set_enabled(self._cam_strip_open and self._cam_live)
      imgui.SameLine()
      if _action_button("Head [0, 0]", "head_zero", self._click_ts, (0.24, 0.40, 0.52)):
        self.ui_head_pt_deg = [0.0, 0.0]
        self.viewer.send_to_sim(user_messages.SetHeadPanTilt(pan_deg=0.0, tilt_deg=0.0))
      hp_ch, self.ui_head_pt_deg[0] = imgui.SliderFloat("Head Pan (deg)##hpan", self.ui_head_pt_deg[0], -90.0, 90.0)
      ht_ch, self.ui_head_pt_deg[1] = imgui.SliderFloat("Head Tilt (deg)##htilt", self.ui_head_pt_deg[1], -54.0, 68.0)
      if hp_ch or ht_ch:
        self.viewer.send_to_sim(
            user_messages.SetHeadPanTilt(pan_deg=self.ui_head_pt_deg[0], tilt_deg=self.ui_head_pt_deg[1])
        )
      _colored_text("  head_cam  (Cyan)  : V0.3 DragonCrane D455 | 0.26 px BA", (0.35, 0.90, 1.00, 1.0))
      _colored_text("  wrist_cam (Amber) : V0.3 +26 deg Split-Clamp D435", (1.00, 0.74, 0.30, 1.0))
      _colored_text("  base_cam  (Green) : Logitech C930e | 0.52 px BA", (0.40, 0.95, 0.55, 1.0))

      # ── 3. YAM Arm Control (Joint Jog OR Cartesian IK) ───────────────────
      imgui.Separator()
      imgui.TextUnformatted(
          f"YAM 6-DOF Arm  |  Real sync delta: "
          f"{f'{math.degrees(s.max_arm_err_rad):.1f} deg' if s.has_real_arm else 'no real feedback'}"
      )

      if _toggle_button("Mode: Joint Jog (Calib)", "armmode_joint", s.arm_mode == "joint", (0.16, 0.52, 0.86)):
        self.viewer.send_to_sim(user_messages.SetArmMode(mode="joint"))
        self._sync_local_sliders()
      imgui.SameLine()
      if _toggle_button("Mode: Cartesian IK", "armmode_cart", s.arm_mode == "cartesian", (0.16, 0.52, 0.86)):
        self.viewer.send_to_sim(user_messages.SetArmMode(mode="cartesian"))
        self._sync_local_sliders()

      # Quick safe presets (active preset bright, others dimmed)
      active_arm_preset = _match_arm_preset(s.target_arm_q)
      for lbl, key in [("Home", "home"), ("Ready", "ready"), ("Forward", "forward"), ("Floor", "floor")]:
        if _toggle_button(lbl, f"preset_{key}", active_arm_preset == key, (0.20, 0.56, 0.78)):
          self.viewer.send_to_sim(user_messages.ApplyArmPreset(preset=key))
          self._initialized_from_sim = False
        if key != "floor":
          imgui.SameLine()

      if s.arm_mode == "joint":
        changed_any = False
        q_rad = [math.radians(v) for v in self.ui_q_deg]
        for i in range(6):
          lo_d = math.degrees(float(YAM_JOINT_LOW[i]))
          hi_d = math.degrees(float(YAM_JOINT_HIGH[i]))
          if _action_button("-5 deg", f"stepm_{i}", self._click_ts, (0.30, 0.34, 0.42), alpha=0.82, flash_s=0.25):
            self.viewer.send_to_sim(user_messages.StepArmJoint(joint_idx=i, delta_deg=-5.0))
            self._initialized_from_sim = False
          imgui.SameLine()
          if _action_button("+5 deg", f"stepp_{i}", self._click_ts, (0.30, 0.34, 0.42), alpha=0.82, flash_s=0.25):
            self.viewer.send_to_sim(user_messages.StepArmJoint(joint_idx=i, delta_deg=5.0))
            self._initialized_from_sim = False
          imgui.SameLine()
          ch, val = imgui.SliderFloat(f"{_JOINT_LABELS[i]} (deg)##j{i}", self.ui_q_deg[i], lo_d, hi_d)
          if ch:
            self.ui_q_deg[i] = val
            q_rad[i] = math.radians(val)
            changed_any = True
        if changed_any:
          self.viewer.send_to_sim(user_messages.SetArmJoints(q=q_rad))
      else:
        c0, self.ui_ee_pos[0] = imgui.SliderFloat("EE X base (m)##eex", self.ui_ee_pos[0], 0.12, 0.65)
        c1, self.ui_ee_pos[1] = imgui.SliderFloat("EE Y base (m)##eey", self.ui_ee_pos[1], -0.45, 0.45)
        c2, self.ui_ee_pos[2] = imgui.SliderFloat("EE Z base (m)##eez", self.ui_ee_pos[2], 0.08, 0.90)
        c3, self.ui_ee_rpy[0] = imgui.SliderFloat("EE Roll (deg)##eer", self.ui_ee_rpy[0], -120.0, 120.0)
        c4, self.ui_ee_rpy[1] = imgui.SliderFloat("EE Pitch (deg)##eep", self.ui_ee_rpy[1], -60.0, 60.0)
        c5, self.ui_ee_rpy[2] = imgui.SliderFloat("EE Yaw (deg)##eeyaw", self.ui_ee_rpy[2], -90.0, 90.0)
        if c0 or c1 or c2 or c3 or c4 or c5:
          self.viewer.send_to_sim(
              user_messages.SetCartesianTarget(
                  pos_base=list(self.ui_ee_pos),
                  rpy_deg=list(self.ui_ee_rpy),
              )
          )
        imgui.TextUnformatted(
            f"IK err: {s.ik_pos_err_mm:.1f} mm, {s.ik_rot_err_deg:.1f} deg"
        )

      # ── 4. Aero Hand Controls ─────────────────────────────────────────────
      imgui.Separator()
      if s.has_real_hand:
        hand_status = (
            f"max {s.hand_max_current_ma:.0f}/{s.max_hand_current_ma:.0f} mA | "
            f"{s.hand_max_temp_c:.1f} C{' [LATCHED]' if s.hand_latched else ''}"
        )
        h_col = (
            (1.0, 0.30, 0.30, 1.0)
            if (s.hand_latched or s.hand_max_temp_c >= 45.0 or s.hand_max_current_ma >= s.max_hand_current_ma * 0.90)
            else ((1.0, 0.78, 0.28, 1.0) if (s.hand_max_temp_c >= 42.0 or s.hand_max_current_ma >= 1100.0) else (0.40, 0.92, 0.55, 1.0))
        )
        _colored_text(f"Aero Hand (16-DOF -> /right/joint_control) | {hand_status}", h_col)
      else:
        imgui.TextUnformatted("Aero Hand (16-DOF -> /right/joint_control) | sim only")
      for lbl, key in [
          ("Open", "open"),
          ("Claw Open", "claw_open"),
          ("Claw Clamp", "claw_clamp"),
          ("Pinch", "pinch"),
          ("Grasp", "grasp"),
      ]:
        if _toggle_button(lbl, f"hp_{key}", s.hand_preset == key, (0.16, 0.62, 0.42)):
          self.viewer.send_to_sim(user_messages.SetHandPreset(preset=key))
          self._initialized_from_sim = False
        imgui.SameLine()
      if _action_button("Reset Hand -> Open", "hp_reset_safe", self._click_ts, (0.18, 0.54, 0.68), alpha=1.0):
        self.viewer.send_to_sim(user_messages.BridgeAction(action="reset_hand"))
        self._initialized_from_sim = False

      h_changed = False
      for i, lbl in enumerate(_HAND_SLIDER_LABELS):
        ch, val = imgui.SliderFloat(f"{lbl}##hs_{i}", self.ui_hand[i], 0.0, 1.0)
        if ch:
          self.ui_hand[i] = val
          h_changed = True
      if h_changed:
        self.viewer.send_to_sim(user_messages.SetHandSliders(sliders=list(self.ui_hand)))

      # ── 5. Holonomic Mobile Base & MacBook SpaceMouse Controls ────────────
      imgui.Separator()
      imgui.TextUnformatted(
          f"TidyBot2 Base | pose=({s.base_pose[0]:+.2f}, {s.base_pose[1]:+.2f}, "
          f"{math.degrees(s.base_pose[2]):+.0f} deg)"
      )
      if s.sm_connected:
        btns = []
        if s.sm_btn_left:
          btns.append("L-DEADMAN")
        if s.sm_btn_right:
          btns.append("R-ESTOP")
        btn_txt = " ".join(btns) if btns else "idle"
        sm_col = (1.0, 0.35, 0.30, 1.0) if s.sm_btn_right else (
            (0.35, 0.92, 0.50, 1.0) if s.sm_btn_left else (0.80, 0.85, 0.90, 1.0)
        )
        _colored_text(
            f"Mac SpaceMouse: {s.sm_name} [{btn_txt}] | "
            f"vx={s.sm_vel[0]:+.2f} vy={s.sm_vel[1]:+.2f} wz={s.sm_vel[2]:+.2f}",
            sm_col,
        )
      else:
        _colored_text("Mac SpaceMouse: not detected (connect BT/USB)", (0.75, 0.70, 0.55, 1.0))

      sm_c1, self.ui_sm_enabled = imgui.Checkbox("Enable SpaceMouse##sm_en", self.ui_sm_enabled)
      imgui.SameLine()
      sm_c2, self.ui_sm_deadman = imgui.Checkbox("L-Btn Deadman (Real)##sm_dm", self.ui_sm_deadman)
      sm_c3, self.ui_sm_max_xy = imgui.SliderFloat("SM Max XY (m/s)##sm_xy", self.ui_sm_max_xy, 0.05, 0.50)
      sm_c4, self.ui_sm_max_wz = imgui.SliderFloat("SM Max Yaw (rad/s)##sm_wz", self.ui_sm_max_wz, 0.15, 1.50)
      if sm_c1 or sm_c2 or sm_c3 or sm_c4:
        self.viewer.send_to_sim(
            user_messages.SetSpaceMouseConfig(
                enabled=self.ui_sm_enabled,
                require_deadman=self.ui_sm_deadman,
                max_xy=self.ui_sm_max_xy,
                max_wz=self.ui_sm_max_wz,
            )
        )

      b0, self.ui_base[0] = imgui.SliderFloat("Jog vx (m/s)##bvx", self.ui_base[0], -0.25, 0.25)
      b1, self.ui_base[1] = imgui.SliderFloat("Jog vy (m/s)##bvy", self.ui_base[1], -0.25, 0.25)
      b2, self.ui_base[2] = imgui.SliderFloat("Jog wz (rad/s)##bwz", self.ui_base[2], -0.75, 0.75)
      if b0 or b1 or b2:
        self.viewer.send_to_sim(
            user_messages.SetBaseJog(vx=self.ui_base[0], vy=self.ui_base[1], wz=self.ui_base[2])
        )
      if _action_button("Stop Base Jog (0,0,0)", "bstop", self._click_ts, (0.55, 0.24, 0.24), alpha=0.88):
        self.ui_base = [0.0, 0.0, 0.0]
        self.viewer.send_to_sim(user_messages.SetBaseJog(vx=0.0, vy=0.0, wz=0.0))

      # ── 6. Solo-Operator Quest 3 Multimodal Cockpit, Shoe Grasp & Haptics ─
      imgui.Separator()
      lc_tag = f"L-Ctrl:{s.xr_left_ctrl_hz:.0f}Hz" if s.xr_left_ctrl_active else (
          f"L-Hand:{s.q3_left_hz:.0f}Hz" if s.q3_left_active else "L:off"
      )
      rh_tag = (
          f"R-Hand(XR):{s.xr_right_hand_hz:.0f}Hz"
          if s.xr_right_hand_active
          else (f"R-Hand(UDP):{s.q3_right_hz:.0f}Hz" if s.q3_right_active else "R:off")
      )
      any_live = s.xr_left_ctrl_active or s.xr_right_hand_active or s.q3_active
      if any_live:
        q3_hdr = (
            f"Quest 3 Multimodal: LIVE ({lc_tag} | {rh_tag} | "
            f"glitches: {s.q3_glitches_rejected})"
        )
        q3_col = (0.35, 0.92, 0.50, 1.0)
      else:
        q3_hdr = (
            f"Quest 3 Multimodal: WAITING (WebXR :8766 {'OK' if s.xr_server_running else 'off'} | "
            f"UDP {s.q3_host_ip}:{s.q3_port})"
        )
        q3_col = (0.95, 0.78, 0.30, 1.0)
      _colored_text(q3_hdr, q3_col)

      # Live Hand Gate, Arm Clutch & Tactile Shoe Contact Banners
      if s.q3_drive_hand:
        if s.hand_control_mode == "pinch_2dof":
          _colored_text(
              f"  HAND: 2-DOF PARALLEL PINCH LIVE ({s.pinch_closure_01*100:.0f}% | d={s.pinch_curr_mm:.0f}/{s.pinch_open_ref_mm:.0f} mm)",
              (0.30, 0.95, 0.55, 1.0),
          )
        else:
          _colored_text("  HAND: LIVE (Full 5-Finger Right Hand driving Aero Hand)", (0.30, 0.95, 0.55, 1.0))
      else:
        _colored_text("  HAND: STANDBY (Hold Thumb+Index open & tap Left [X] to calibrate & go LIVE!)", (0.98, 0.76, 0.26, 1.0))

      if s.q3_clutch_engaged:
        eff_lbl = "Fine 0.40x (Trigger)" if s.xr_lc_trigger else f"{s.q3_arm_scale:.2f}x"
        rot_lbl = (
            f"Claw Soft-3D R={s.claw_roll_deg:+.0f} P={s.claw_pitch_deg:+.0f} Y={s.claw_yaw_deg:+.0f}"
            if s.q3_rot_mode == "claw_soft3d"
            else (
                f"4-DOF Lock R={s.claw_roll_deg:+.0f} P={s.claw_pitch_deg:+.0f} Y={s.claw_yaw_deg:+.0f}"
                if s.q3_rot_mode == "floor_claw_4dof"
                else ("360 deg SO(3)" if s.q3_rot_mode == "free_6dof" else "3-DOF Pos")
            )
        )
        _colored_text(f"  ARM : CLUTCH HELD -> MOVING EE ({eff_lbl}, {rot_lbl})", (0.30, 0.95, 0.55, 1.0))
      else:
        _colored_text("  ARM : HOLDING (Squeeze Left [GRIP] to move EE relative, release to rest)", (0.85, 0.82, 0.55, 1.0))

      if s.shoe_grasp_locked:
        _colored_text(
            f"  SHOE: GRASP LOCKED! ({s.shoe_contact_fingers} digits | z={s.shoe_height_cm:.1f} cm)",
            (0.25, 0.95, 1.00, 1.0),
        )
      elif s.shoe_contact_fingers > 0:
        _colored_text(
            f"  SHOE: TOUCHING ({s.shoe_contact_fingers} finger(s) | z={s.shoe_height_cm:.1f} cm)",
            (0.95, 0.82, 0.30, 1.0),
        )
      else:
        imgui.TextUnformatted(f"  SHOE: Floor sweet spot (z={s.shoe_height_cm:.1f} cm | 0 contacts)")

      if s.q3_status_msg:
        imgui.TextUnformatted(f"  {s.q3_status_msg}")

      # Annotated Physical Left Quest 3 Controller Dashboard (matched 1-to-1 with 3D controller!)
      imgui.Separator()
      if s.xr_left_ctrl_active:
        _colored_text(
            "Left Quest 3 Controller (3D model beside robot — Haptics + Buttons LIVE):",
            (0.95, 0.90, 0.60, 1.0),
        )
      elif s.xr_connected:
        _colored_text(
            "WebXR Browser Connected — Pick up / move Left Quest Controller to wake!",
            (1.00, 0.72, 0.30, 1.0),
        )
      else:
        _colored_text(
            "Left Quest 3 Controller (Run quest3_webxr_adb.sh -> tap START in Quest Browser):",
            (1.00, 0.58, 0.35, 1.0),
        )

      _render_ctrl_button_row(
          "GRIP [Green]",
          "Side Squeeze -> HOLD to move Arm EE (release = stop & rest)",
          s.xr_lc_grip,
          s.xr_lc_grip_val,
          s.xr_left_ctrl_active,
          (0.18, 0.78, 0.38),
      )
      _render_ctrl_button_row(
          "TRIGGER [Amber]",
          "Index Trigger -> HOLD for Fine 0.40x precision near shoe/shelf",
          s.xr_lc_trigger,
          s.xr_lc_trigger_val,
          s.xr_left_ctrl_active,
          (0.90, 0.58, 0.14),
      )
      _render_ctrl_button_row(
          "X [Cyan]",
          f"Lower Face -> 1x TAP: Hand LIVE/STANDBY ({'LIVE' if s.q3_drive_hand else 'STANDBY'}) | 2x TAP: Reset Hand -> Open",
          s.xr_lc_btn_x,
          None,
          s.xr_left_ctrl_active,
          (0.16, 0.72, 0.88),
      )
      _render_ctrl_button_row(
          "Y [Red]",
          f"Upper Face -> 1x TAP: Cycle +X -> +-Y -> +Z (now: {s.claw_stick_axis}) | 2x TAP: High Ready",
          s.xr_lc_btn_y,
          None,
          s.xr_left_ctrl_active,
          (0.86, 0.24, 0.32),
      )
      sx = s.xr_lc_stick_xy[0] if len(s.xr_lc_stick_xy) >= 2 else 0.0
      sy = s.xr_lc_stick_xy[1] if len(s.xr_lc_stick_xy) >= 2 else 0.0
      _render_ctrl_button_row(
          "JOYSTICK [Gold]",
          f"Click -> {'STOP' if s.q3_recording else 'START'} MCAP | L/R=Claw Yaw, U/D=Pitch ({s.claw_pitch_deg:.0f} deg)",
          s.xr_lc_btn_stick,
          None,
          s.xr_left_ctrl_active,
          (0.85, 0.74, 0.20),
      )
      imgui.Separator()

      # 3 Canonical Stick-Axis Parallel-Gripper Oracle Modes (+ Quick Resets)
      imgui.TextUnformatted("3-Axis Parallel-Gripper Ready Poses (4-DOF Lock + Claw Open):")
      if _action_button("1. Bottle (+Z Up)", "wf_stick_z", self._click_ts, (0.20, 0.56, 0.72), alpha=1.0):
        self.viewer.send_to_sim(user_messages.Quest3Action(action="pick_stick_bottle"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _action_button("2. Lateral (Y Base)", "wf_stick_y", self._click_ts, (0.20, 0.60, 0.54), alpha=1.0):
        self.viewer.send_to_sim(user_messages.Quest3Action(action="pick_stick_lateral"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _action_button("3. Forward (+X Shoe!)", "wf_stick_x", self._click_ts, (0.16, 0.68, 0.42), alpha=1.0):
        self.viewer.send_to_sim(user_messages.Quest3Action(action="pick_stick_forward"))
        self._initialized_from_sim = False
      if _action_button("Reset Arm -> Ready", "wf_ready", self._click_ts, (0.20, 0.50, 0.72)):
        self.viewer.send_to_sim(user_messages.ApplyArmPreset(preset="ready"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _action_button("Reset Hand -> Open", "wf_reset_hand", self._click_ts, (0.16, 0.54, 0.66)):
        self.viewer.send_to_sim(user_messages.Quest3Action(action="reset_hand"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _action_button("1. Approach Shoe", "wf_shoe", self._click_ts, (0.18, 0.56, 0.44)):
        self.viewer.send_to_sim(user_messages.ApplyArmPreset(preset="shoe_approach"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _action_button("2. Lift & Carry", "wf_lift", self._click_ts, (0.20, 0.50, 0.68)):
        self.viewer.send_to_sim(user_messages.ApplyArmPreset(preset="lift"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _action_button("3. Approach Shelf", "wf_shelf", self._click_ts, (0.24, 0.48, 0.74)):
        self.viewer.send_to_sim(user_messages.ApplyArmPreset(preset="shelf_approach"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if _action_button("Reset Shoe", "wf_reset_shoe", self._click_ts, (0.48, 0.36, 0.24)):
        self.viewer.send_to_sim(user_messages.Quest3Action(action="reset_shoe"))

      def _send_q3(
          *,
          enabled: bool | None = None,
          transport: str | None = None,
          port: int | None = None,
          side: str | None = None,
          control_mode: str | None = None,
          clutch_mode: str | None = None,
          drive_hand: bool | None = None,
          drive_arm: bool | None = None,
          drive_rot: bool | None = None,
          rot_mode: str | None = None,
          claw_roll_deg: float | None = None,
          claw_pitch_deg: float | None = None,
          claw_thumb_lock: bool | None = None,
          hand_control_mode: str | None = None,
          precision_mode: bool | None = None,
          arm_scale: float | None = None,
          filter_preset: str | None = None,
          audio_enabled: bool | None = None,
      ) -> None:
        self.viewer.send_to_sim(
            user_messages.SetQuest3Config(
                enabled=s.q3_listening if enabled is None else enabled,
                transport=s.q3_transport if transport is None else transport,
                port=s.q3_port if port is None else port,
                side=s.q3_side if side is None else side,
                control_mode=s.q3_control_mode if control_mode is None else control_mode,
                clutch_mode=s.q3_clutch_mode if clutch_mode is None else clutch_mode,
                drive_hand=s.q3_drive_hand if drive_hand is None else drive_hand,
                drive_arm=s.q3_drive_arm if drive_arm is None else drive_arm,
                drive_rot=s.q3_drive_rot if drive_rot is None else drive_rot,
                rot_mode="" if rot_mode is None else rot_mode,
                claw_roll_deg=-999.0 if claw_roll_deg is None else claw_roll_deg,
                claw_pitch_deg=-999.0 if claw_pitch_deg is None else claw_pitch_deg,
                claw_thumb_lock=claw_thumb_lock,
                hand_control_mode="" if hand_control_mode is None else hand_control_mode,
                precision_mode=s.q3_precision_mode if precision_mode is None else precision_mode,
                arm_scale=self.ui_q3_arm_scale if arm_scale is None else arm_scale,
                filter_preset=s.q3_filter_preset if filter_preset is None else filter_preset,
                audio_enabled=s.audio_enabled if audio_enabled is None else audio_enabled,
            )
        )

      # Prominent Safe Hand Gate + Gripper Mode (2-DOF Pinch Default) + Audio Row
      hand_lbl = "Hand: LIVE (Tap [X] -> Exit)" if s.q3_drive_hand else "Hand: STANDBY (Tap [X] -> Enter)"
      if _toggle_button(hand_lbl, "q3_dhand", s.q3_drive_hand, (0.16, 0.64, 0.42)):
        _send_q3(drive_hand=not s.q3_drive_hand)
      imgui.SameLine()
      if _toggle_button("Pinch Parallel (2-DOF)", "q3_h_2dof", s.hand_control_mode == "pinch_2dof", (0.16, 0.68, 0.44)):
        _send_q3(hand_control_mode="pinch_2dof")
      imgui.SameLine()
      if _toggle_button("Full 5-Finger", "q3_h_5f", s.hand_control_mode == "full_5f", (0.48, 0.48, 0.56)):
        _send_q3(hand_control_mode="full_5f")
      imgui.SameLine()
      if _toggle_button("Audio SFX", "q3_audio", s.audio_enabled, (0.22, 0.58, 0.48)):
        _send_q3(audio_enabled=not s.audio_enabled)

      imgui.TextUnformatted("Arm Gain:")
      imgui.SameLine()
      for lbl, sc_val in [("Fine 0.5x", 0.50), ("1:1 (1.0x)", 1.00), ("Reactive 1.25x", 1.25), ("Agile 1.5x", 1.50)]:
        if _toggle_button(lbl, f"q3_sc_{int(sc_val*100)}", abs(s.q3_arm_scale - sc_val) < 0.11, (0.20, 0.56, 0.78)):
          self.ui_q3_arm_scale = sc_val
          _send_q3(precision_mode=sc_val <= 0.60, arm_scale=sc_val)
        if sc_val < 1.50:
          imgui.SameLine()

      # Wrist Orientation Mode (Claw Soft-3D vs 4-DOF Lock vs 6-DOF Free vs 3-DOF Pos) + Parallel Thumb Lock
      imgui.TextUnformatted("Wrist Mode:")
      imgui.SameLine()
      if _toggle_button("Claw Soft-3D", "q3_rm_soft3d", s.q3_rot_mode == "claw_soft3d", (0.16, 0.68, 0.44)):
        _send_q3(rot_mode="claw_soft3d", claw_thumb_lock=True)
      imgui.SameLine()
      if _toggle_button("4-DOF Lock", "q3_rm_claw", s.q3_rot_mode == "floor_claw_4dof", (0.18, 0.58, 0.62)):
        _send_q3(rot_mode="floor_claw_4dof", claw_thumb_lock=True)
      imgui.SameLine()
      if _toggle_button("6-DOF Free", "q3_rm_6dof", s.q3_rot_mode == "free_6dof", (0.72, 0.42, 0.22)):
        _send_q3(rot_mode="free_6dof")
      imgui.SameLine()
      if _toggle_button("3-DOF Pos", "q3_rm_3dof", s.q3_rot_mode == "pos_3dof", (0.42, 0.48, 0.56)):
        _send_q3(rot_mode="pos_3dof")
      imgui.SameLine()
      if _toggle_button("Thumb Lock (72 deg)", "q3_tlock", s.claw_thumb_lock, (0.18, 0.60, 0.66)):
        _send_q3(claw_thumb_lock=not s.claw_thumb_lock)

      if s.q3_rot_mode in ("claw_soft3d", "floor_claw_4dof"):
        imgui.TextUnformatted("Stick Axis:")
        imgui.SameLine()
        for v_lbl, act_key, vr, vp in [
            ("1. +Z Bottle", "pick_stick_bottle", -75.0, 45.0),
            ("2. +-Y Lateral", "pick_stick_lateral", -5.0, 36.0),
            ("3. +X Forward", "pick_stick_forward", 10.0, 28.0),
        ]:
          is_v = abs(s.claw_roll_deg - vr) < 8.0 and abs(s.claw_pitch_deg - vp) < 8.0
          if _toggle_button(v_lbl, f"sa_{act_key}", is_v, (0.18, 0.64, 0.48)):
            self.viewer.send_to_sim(user_messages.Quest3Action(action=act_key))
          if act_key != "pick_stick_forward":
            imgui.SameLine()
        cr_ch, cr_val = imgui.SliderFloat("Claw Roll (deg)##claw_roll", float(s.claw_roll_deg), -90.0, 45.0)
        cp_ch, cp_val = imgui.SliderFloat(
            f"Claw Pitch (deg | Yaw={s.claw_yaw_deg:+.0f})##claw_pitch",
            float(s.claw_pitch_deg),
            10.0,
            65.0,
        )
        if cr_ch or cp_ch:
          _send_q3(claw_roll_deg=cr_val, claw_pitch_deg=cp_val)

      # Control Split & Clutch Selectors
      if _toggle_button("Split: L-Arm / R-Hand", "q3_m_split", s.q3_control_mode == "split_lr", (0.18, 0.58, 0.78)):
        _send_q3(control_mode="split_lr")
      imgui.SameLine()
      if _toggle_button("Right-Only (Arm+Hand)", "q3_m_right", s.q3_control_mode == "right_only", (0.18, 0.58, 0.78)):
        _send_q3(control_mode="right_only")
      imgui.SameLine()
      if _toggle_button("Arm IK", "q3_darm", s.q3_drive_arm, (0.82, 0.48, 0.14)):
        _send_q3(drive_arm=not s.q3_drive_arm)

      imgui.TextUnformatted("Arm Clutch:")
      imgui.SameLine()
      for lbl, key in [("L-Pinch Hold", "left_pinch"), ("SpaceMouse L-Btn", "sm_lbtn"), ("Always On", "always")]:
        if _toggle_button(lbl, f"q3_cl_{key}", s.q3_clutch_mode == key, (0.76, 0.46, 0.16)):
          _send_q3(clutch_mode=key)
        if key != "always":
          imgui.SameLine()

      imgui.TextUnformatted("Anti-Jitter:")
      imgui.SameLine()
      for lbl, key in [("Light", "light"), ("Balanced", "balanced"), ("Heavy", "heavy")]:
        if _toggle_button(lbl, f"q3_flt_{key}", s.q3_filter_preset == key, (0.20, 0.58, 0.74)):
          _send_q3(filter_preset=key)
        if key != "heavy":
          imgui.SameLine()
      imgui.SameLine()
      if _toggle_button("UDP:9000", "q3_udp", s.q3_listening and s.q3_transport == "udp", (0.16, 0.56, 0.78)):
        _send_q3(enabled=True, transport="udp", port=9000)
      imgui.SameLine()
      if _toggle_button("TCP:5555", "q3_tcp", s.q3_listening and s.q3_transport == "tcp_server", (0.16, 0.56, 0.78)):
        _send_q3(enabled=True, transport="tcp_server", port=5555)

      _colored_text(
          "  Hands-Free: L-Index Pinch=Hold EE | L-Mid Pinch=Arm/Standby Hand | L-Ring Pinch=Rec Ego",
          (0.68, 0.78, 0.88, 1.0),
      )

      sc_ch, self.ui_q3_arm_scale = imgui.SliderFloat(
          "Arm Scale (EE/Hand)##q3_scale", self.ui_q3_arm_scale, 0.25, 2.50
      )
      if sc_ch:
        _send_q3(precision_mode=self.ui_q3_arm_scale <= 0.60, arm_scale=self.ui_q3_arm_scale)

      if not s.q3_recording:
        if _action_button("Record MCAP Demo", "q3_rec_btn", self._click_ts, (0.72, 0.22, 0.26), alpha=0.95):
          self.viewer.send_to_sim(user_messages.Quest3Action(action="start_record"))
      else:
        if _action_button(
            f"* STOP MCAP ({s.q3_rec_frames} f)",
            "q3_rec_btn",
            self._click_ts,
            (0.90, 0.18, 0.18),
            alpha=1.0,
        ):
          self.viewer.send_to_sim(user_messages.Quest3Action(action="stop_record"))
      imgui.SameLine()
      if not s.q3_replaying:
        if _action_button("Replay Latest Ego", "q3_rep_btn", self._click_ts, (0.20, 0.50, 0.66), alpha=0.95):
          self.viewer.send_to_sim(user_messages.Quest3Action(action="replay_latest"))
      else:
        if _action_button(
            f"* STOP REPLAY ({s.q3_replay_progress * 100.0:.0f}%)",
            "q3_rep_btn",
            self._click_ts,
            (0.84, 0.50, 0.12),
            alpha=1.0,
        ):
          self.viewer.send_to_sim(user_messages.Quest3Action(action="stop_replay"))
      if s.q3_rec_path:
        imgui.TextUnformatted(f"  Latest MCAP: logs/teleop_demos/{s.q3_rec_path}")

    finally:
      imgui.End()

  def _build_camera_strip_gui(self) -> None:
    """Builds a floating, draggable, resizable calibrated Wrist + Base (+ optional Head) camera window."""
    io = imgui.GetIO()
    disp_w = float(io.DisplaySize.x)
    disp_h = float(io.DisplaySize.y)
    if disp_w > 100.0 and disp_h > 100.0:
      pos_cond = imgui.Cond.Always if self._cam_snap_bottom_once else imgui.Cond.FirstUseEver
      imgui.SetNextWindowPos(
          imgui.Vec2(disp_w * 0.5, disp_h - 14.0),
          pos_cond,
          imgui.Vec2(0.5, 1.0),
      )
      imgui.SetNextWindowSize(
          imgui.Vec2(560.0 if not self._cam_show_head else 820.0, 268.0),
          imgui.Cond.Always if self._cam_snap_bottom_once else imgui.Cond.FirstUseEver,
      )
      self._cam_snap_bottom_once = False
    imgui.SetNextWindowBgAlpha(0.86)

    flags = int(imgui.WindowFlags.NoFocusOnAppearing)
    expanded, self._cam_strip_open = imgui.Begin(
        "Calibrated Robot Cameras (V0.3)###DragonbotCamStrip",
        self._cam_strip_open,
        flags,
    )
    try:
      if not expanded:
        return

      if self._cam_streamer is None:
        cams = ("wrist_cam", "base_cam", "head_cam") if self._cam_show_head else ("wrist_cam", "base_cam")
        self._cam_streamer = CalibratedCameraStreamer(width=240, height=180, target_hz=self._cam_fps, cameras=cams)
        self._cam_streamer.set_source_mode(self._cam_source_mode)
        self._cam_streamer.start()
      self._cam_streamer.set_enabled(self._cam_strip_open and self._cam_live)

      # Compact toolbar (drag title bar to move, drag edges/corners to resize!)
      fps = self._cam_streamer.render_fps
      if _toggle_button(f"LIVE {fps:.0f}fps" if self._cam_live else "PAUSED", "cam_live_btn", self._cam_live, (0.16, 0.62, 0.42)):
        self._cam_live = not self._cam_live
        self._cam_streamer.set_enabled(self._cam_live)
      imgui.SameLine()
      for fps_opt in (3.0, 5.0, 8.0):
        if _toggle_button(f"{int(fps_opt)}fps", f"cam_fps_{int(fps_opt)}", abs(self._cam_fps - fps_opt) < 0.5, (0.20, 0.48, 0.66)):
          self._cam_fps = fps_opt
          self._cam_streamer.set_target_hz(fps_opt)
        imgui.SameLine()
      if _toggle_button("Sim", "cam_src_sim", self._cam_source_mode == "sim", (0.16, 0.54, 0.78)):
        self._cam_source_mode = "sim"
        self._cam_streamer.set_source_mode("sim")
      imgui.SameLine()
      if _toggle_button("Real (:18775)", "cam_src_real", self._cam_source_mode == "real", (0.86, 0.48, 0.14)):
        self._cam_source_mode = "real"
        self._cam_streamer.set_source_mode("real")
      imgui.SameLine()
      if _toggle_button("+ Head Cam", "cam_head_btn", self._cam_show_head, (0.16, 0.54, 0.78)):
        self._cam_show_head = not self._cam_show_head
        cams = ("wrist_cam", "base_cam", "head_cam") if self._cam_show_head else ("wrist_cam", "base_cam")
        self._cam_streamer.set_cameras(cams)
      imgui.SameLine()
      if _action_button("Snap Bottom", "cam_snap_btn", self._click_ts, (0.28, 0.42, 0.56)):
        self._cam_snap_bottom_once = True

      err = self._cam_streamer.last_error
      if err:
        _colored_text(f"Cam err: {err}", (1.0, 0.40, 0.35, 1.0))

      cam_specs: list[tuple[str, str, tuple[float, float, float, float]]] = [
          ("wrist_cam", "WRIST CAM (+26 deg D435 | 43.0 deg)", (1.00, 0.78, 0.32, 1.0)),
          ("base_cam", "BASE CAM (C930e | 50.6 deg | 0.52px)", (0.40, 0.95, 0.55, 1.0)),
      ]
      if self._cam_show_head:
        cam_specs.append(("head_cam", "HEAD CAM (V0.3 D455 | 64.0 deg)", (0.35, 0.90, 1.00, 1.0)))

      # Dynamically fit calibrated 4:3 (640x480) camera images to the resized window!
      n_cams = len(cam_specs)
      avail = imgui.GetContentRegionAvail()
      cell_w = max(120.0, (float(avail.x) - 10.0 * max(n_cams - 1, 0)) / n_cams)
      cell_h = max(90.0, float(avail.y) - 24.0)
      # Preserve exact calibrated 4:3 aspect ratio
      if cell_w / cell_h > (4.0 / 3.0):
        img_h = cell_h
        img_w = cell_h * (4.0 / 3.0)
      else:
        img_w = cell_w
        img_h = cell_w * (3.0 / 4.0)

      if imgui.BeginTable("CamStripTbl###cam_strip_tbl", n_cams):
        imgui.TableNextRow()
        for cname, title, col in cam_specs:
          imgui.TableNextColumn()
          frame = self._cam_streamer.get_frame(cname)
          if frame is not None:
            expected_len = int(frame.width) * int(frame.height) * 4
            prev_seq = self._cam_tex_seqs.get(cname, -1)
            tex_id = self._cam_tex_ids.get(cname, 0)
            if (frame.seq != prev_seq or tex_id == 0) and len(frame.rgba_bytes) == expected_len:
              # Pin last 4 uploaded RGBA buffers so Python GC never frees memory mid-upload
              pinned = self._cam_pinned_bytes.setdefault(cname, [])
              pinned.append(frame.rgba_bytes)
              if len(pinned) > 4:
                del pinned[:-4]
              tex_id = int(
                  self.viewer.upload_image(
                      tex_id, frame.rgba_bytes, frame.width, frame.height, 4
                  )
              )
              self._cam_tex_ids[cname] = tex_id
              self._cam_tex_seqs[cname] = frame.seq
            _colored_text(title, col)
            if tex_id > 0:
              imgui.Image(tex_id, imgui.Vec2(img_w, img_h))
          else:
            _colored_text(f"{title} (warming up...)", col)
        imgui.EndTable()
    finally:
      imgui.End()

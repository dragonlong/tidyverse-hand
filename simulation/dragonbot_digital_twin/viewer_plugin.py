"""Viewer-side Dear ImGui panel for the Dragonbot Digital Twin & Calibration Studio."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import time

from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

_DIR = Path(__file__).resolve().parent
if str(_DIR) not in sys.path:
  sys.path.insert(0, str(_DIR))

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
    "ready":   [0.0, 0.80, 1.20, -0.40, 0.0, 0.0],
    "forward": [0.0, 1.45, 1.25,  0.20, 0.0, 0.0],
    "floor":   [0.0, 2.35, 1.15,  0.45, 0.0, 0.0],
}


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
  ui_hand: list[float] = [0.12, 0.0, 0.0, 0.0, 0.0, 0.0]
  ui_base: list[float] = [0.0, 0.0, 0.0]
  ui_sm_enabled: bool = True
  ui_sm_deadman: bool = True
  ui_sm_max_xy: float = 0.20
  ui_sm_max_wz: float = 0.60
  _initialized_from_sim: bool = False
  _click_ts: dict[str, float] = {}

  @messages.handler
  def on_snapshot(self, snapshot: user_messages.TwinSnapshot) -> None:
    self.snap = snapshot
    if not self._initialized_from_sim:
      self.ui_q_deg = [math.degrees(v) for v in snapshot.target_arm_q]
      self.ui_ee_pos = list(snapshot.ee_pos_base)
      self.ui_ee_rpy = list(snapshot.ee_rpy_deg)
      self.ui_hand = list(snapshot.hand_sliders)
      self._initialized_from_sim = True

  def _sync_local_sliders(self) -> None:
    self.ui_q_deg = [math.degrees(v) for v in self.snap.target_arm_q]
    self.ui_ee_pos = list(self.snap.ee_pos_base)
    self.ui_ee_rpy = list(self.snap.ee_rpy_deg)
    self.ui_hand = list(self.snap.hand_sliders)

  @messages.handler
  def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
    del event
    if not self.window_open:
      return
    expanded, self.window_open = imgui.Begin(
        "Dragonbot Digital Twin & Calibration###DragonbotDigitalTwin", self.window_open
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

      flr_is_25 = abs(s.floor_clearance_mm - 25.0) < 2.0
      flr_is_5 = abs(s.floor_clearance_mm - 5.0) < 2.0
      if _toggle_button("Floor Margin 25mm (Calib)", "flr_25", flr_is_25, (0.16, 0.52, 0.80)):
        self.viewer.send_to_sim(user_messages.SetFloorClearance(clearance_mm=25.0))
      imgui.SameLine()
      if _toggle_button("Floor Margin 5mm (Pickup)", "flr_5", flr_is_5, (0.16, 0.52, 0.80)):
        self.viewer.send_to_sim(user_messages.SetFloorClearance(clearance_mm=5.0))
      imgui.SameLine()
      imgui.TextUnformatted(f"[{s.floor_clearance_mm:.0f} mm]")

      # ── 2b. Calibrated Cameras (3x) & 3D FOV Frustums ─────────────────────
      imgui.Separator()
      imgui.TextUnformatted("Calibrated Cameras (3x)  |  Switch POV: Studio Camera menu or [ / ]")
      if _toggle_button(
          "3D Camera FOV Frustums",
          "cam_fov_toggle",
          s.show_camera_frustums,
          (0.14, 0.56, 0.72),
      ):
        self.viewer.send_to_sim(
            user_messages.SetShowCameraFrustums(show=not s.show_camera_frustums)
        )
      _colored_text("  head_cam  (Cyan)  : RealSense D455 | 64.0 deg vFOV | 0.26 px BA", (0.35, 0.90, 1.00, 1.0))
      _colored_text("  wrist_cam (Amber) : RealSense D435 | 43.0 deg vFOV | 1.41 px BA", (1.00, 0.74, 0.30, 1.0))
      _colored_text("  base_cam  (Green) : Logitech C930e | 50.6 deg vFOV | 0.52 px BA", (0.40, 0.95, 0.55, 1.0))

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
      hand_status = (
          f"max {s.hand_max_current_ma:.0f} mA | {s.hand_max_temp_c:.1f} C"
          if s.has_real_hand
          else "sim only"
      )
      imgui.TextUnformatted(f"Aero Hand (16-DOF -> /right/joint_control) | {hand_status}")
      for lbl, key in [("Open", "open"), ("Pre-Grasp", "pregrasp"), ("Pinch", "pinch"), ("Grasp", "grasp")]:
        if _toggle_button(lbl, f"hp_{key}", s.hand_preset == key, (0.16, 0.62, 0.42)):
          self.viewer.send_to_sim(user_messages.SetHandPreset(preset=key))
          self._initialized_from_sim = False
        if key != "grasp":
          imgui.SameLine()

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

    finally:
      imgui.End()

"""Viewer-side Dear ImGui panel for the Dragonbot Digital Twin & Calibration Studio."""

from __future__ import annotations

import math
from pathlib import Path
import sys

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


class ViewerPlugin(plugin.ViewerPlugin):
  """Interactive calibration, arm/hand control, self-collision HUD, and Robot-PC sync panel."""

  snap: user_messages.TwinSnapshot = user_messages.TwinSnapshot()
  window_open: bool = True

  # Local UI slider mirrors (synced from sim when idle)
  ui_q_deg: list[float] = [0.0] * 6
  ui_ee_pos: list[float] = [0.20, 0.0, 0.55]
  ui_ee_rpy: list[float] = [0.0, 0.0, 0.0]
  ui_hand: list[float] = [0.0] * 6
  ui_base: list[float] = [0.0, 0.0, 0.0]
  ui_sm_enabled: bool = True
  ui_sm_deadman: bool = True
  ui_sm_max_xy: float = 0.20
  ui_sm_max_wz: float = 0.60
  _initialized_from_sim: bool = False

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
        mode_str = "E-STOP ACTIVE (HOLDING)"
      elif not s.collision_safe:
        mode_str = "COLLISION GUARD BLOCKED"
      elif s.bridge_armed:
        mode_str = f"ARMED LIVE SYNC ({s.bridge_latency_ms:.0f} ms)"
      elif s.bridge_connected:
        mode_str = f"CONNECTED — PREVIEW ONLY ({s.bridge_latency_ms:.0f} ms)"
      else:
        mode_str = "OFFLINE — SIM PREVIEW ONLY"

      imgui.TextUnformatted(f"State: {mode_str}")
      if s.bridge_fault:
        imgui.TextUnformatted(f"Alert: {s.bridge_fault}")

      if imgui.Button("Connect/Retry##bridge"):
        self.viewer.send_to_sim(user_messages.BridgeAction(action="connect"))
      imgui.SameLine()
      if imgui.Button("Sync Twin <- Real##bridge"):
        self.viewer.send_to_sim(user_messages.BridgeAction(action="sync_from_real"))
        self._initialized_from_sim = False
      imgui.SameLine()
      if imgui.Button("SAFE PARK [0..0]##bridge"):
        self.ui_base = [0.0, 0.0, 0.0]
        self.viewer.send_to_sim(user_messages.BridgeAction(action="park"))
        self._initialized_from_sim = False

      if not s.bridge_armed:
        if imgui.Button("ARM REAL ROBOT##bridge"):
          self.viewer.send_to_sim(user_messages.BridgeAction(action="arm"))
      else:
        if imgui.Button("DISARM (Preview)##bridge"):
          self.ui_base = [0.0, 0.0, 0.0]
          self.viewer.send_to_sim(user_messages.BridgeAction(action="disarm"))
      imgui.SameLine()
      if imgui.Button("E-STOP / HOLD##bridge"):
        self.ui_base = [0.0, 0.0, 0.0]
        self.viewer.send_to_sim(user_messages.BridgeAction(action="estop"))

      # ── 2. Self-Collision Guard Status ────────────────────────────────────
      imgui.Separator()
      clear_str = f"{s.min_clearance_mm:.1f} mm" if s.min_clearance_mm < 500.0 else ">500 mm"
      imgui.TextUnformatted(
          f"Self-Collision Guard: {'CLEAR' if s.collision_safe else 'BLOCKED'} "
          f"(min clearance: {clear_str})"
      )
      if not s.collision_safe:
        imgui.TextUnformatted(f"  {s.collision_msg}")
      if imgui.Button("Floor Margin 25mm (Calib)##flr"):
        self.viewer.send_to_sim(user_messages.SetFloorClearance(clearance_mm=25.0))
      imgui.SameLine()
      if imgui.Button("Floor Margin 5mm (Pickup)##flr"):
        self.viewer.send_to_sim(user_messages.SetFloorClearance(clearance_mm=5.0))
      imgui.SameLine()
      imgui.TextUnformatted(f"[now: {s.floor_clearance_mm:.0f} mm]")

      # ── 3. YAM Arm Control (Joint Jog OR Cartesian IK) ───────────────────
      imgui.Separator()
      imgui.TextUnformatted(
          f"YAM 6-DOF Arm  |  Real sync delta: "
          f"{f'{math.degrees(s.max_arm_err_rad):.1f} deg' if s.has_real_arm else 'no real feedback'}"
      )

      if imgui.Button("Mode: Joint Jog (Calib)##armmode"):
        self.viewer.send_to_sim(user_messages.SetArmMode(mode="joint"))
        self._sync_local_sliders()
      imgui.SameLine()
      if imgui.Button("Mode: Cartesian IK##armmode"):
        self.viewer.send_to_sim(user_messages.SetArmMode(mode="cartesian"))
        self._sync_local_sliders()

      # Quick safe presets
      for lbl, key in [("Home", "home"), ("Ready", "ready"), ("Forward", "forward"), ("Floor", "floor")]:
        if imgui.Button(f"{lbl}##preset_{key}"):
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
          if imgui.Button(f"-5°##stepm_{i}"):
            self.viewer.send_to_sim(user_messages.StepArmJoint(joint_idx=i, delta_deg=-5.0))
            self._initialized_from_sim = False
          imgui.SameLine()
          if imgui.Button(f"+5°##stepp_{i}"):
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
        if imgui.Button(f"{lbl}##hp_{key}"):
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
        imgui.TextUnformatted(
            f"Mac SpaceMouse: {s.sm_name} [{btn_txt}] | "
            f"vx={s.sm_vel[0]:+.2f} vy={s.sm_vel[1]:+.2f} wz={s.sm_vel[2]:+.2f}"
        )
      else:
        imgui.TextUnformatted("Mac SpaceMouse: not detected (connect BT/USB)")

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
      if imgui.Button("Stop Base Jog (0,0,0)##bstop"):
        self.ui_base = [0.0, 0.0, 0.0]
        self.viewer.send_to_sim(user_messages.SetBaseJog(vx=0.0, vy=0.0, wz=0.0))

    finally:
      imgui.End()

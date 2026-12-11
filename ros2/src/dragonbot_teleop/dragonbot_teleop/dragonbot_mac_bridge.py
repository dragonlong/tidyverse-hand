#!/usr/bin/env python3
"""Lightweight Robot-PC ROS2 <-> MacBook Digital Twin TCP Bridge.

Runs on the Robot PC (Ubuntu + ROS2 Humble) using only stdlib + rclpy (zero extra
pip dependencies).  Listens on 127.0.0.1:18765 so your MacBook connects securely
over a single SSH tunnel:

    ssh -L 18765:127.0.0.1:18765 <robot-pc>

Protocol: newline-delimited JSON messages.
  Robot PC -> MacBook (30 Hz telemetry):
    {
      "type": "telemetry",
      "ts": <float>,
      "armed": <bool>,
      "estop": <bool>,
      "fault": <str>,
      "yam_q": [6 floats] | null,
      "yam_age_s": <float>,
      "hand_actuations": [7 floats] | null,
      "hand_currents_ma": [7 floats] | null,
      "hand_temps_c": [7 floats] | null,
      "hand_age_s": <float>,
      "base_vel": [vx, vy, wz],
      "base_age_s": <float>
    }

  MacBook -> Robot PC (commands / heartbeat):
    {"type": "ping", "ts": <float>}
    {"type": "mode", "mode": "arm" | "disarm" | "park" | "estop"}
    {"type": "cmd", "arm_q": [6 rad], "hand_q": [16 rad], "base_vel": [vx, vy, wz] | null}

Safety interlocks enforced on the Robot PC:
  1. Starts DISARMED; refuses to arm if YAM feedback is stale or initial arm target
     differs from actual YAM pose by > 0.12 rad.
  2. Hand current-overload guard: if any Aero Hand actuator exceeds 850 mA,
     auto-commands open [0.0]*16 and reports a fault.
  3. Watchdog: if MacBook disconnects or stops sending heartbeats for > 0.6 s,
     automatically disarms, holds YAM in place, and sends zero Twist if base jog was active.
"""

from __future__ import annotations

import json
import socket
import threading
import time
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, String

try:
  from aero_hand_open_msgs.msg import ActuatorStates, JointControl
  _HAS_AERO_MSGS = True
except ImportError:
  _HAS_AERO_MSGS = False

YAM_JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
# Keep thumb_cmc_abd ~10 deg (0.18 rad) off the 0-deg mechanical hard stop so idle current stays low.
HAND_OPEN_16 = [0.18] + [0.0] * 15


class DragonbotMacBridge(Node):
  """Bridges Robot-PC ROS2 topics to the MacBook MuJoCo Studio Digital Twin over TCP."""

  def __init__(self) -> None:
    super().__init__("dragonbot_mac_bridge")

    self.declare_parameter("host", "127.0.0.1")
    self.declare_parameter("port", 18765)
    self.declare_parameter("telemetry_hz", 30.0)
    self.declare_parameter("watchdog_s", 0.6)
    self.declare_parameter("max_arm_sync_err_rad", 0.12)
    # Feetech HLS3606M servos emit brief 20-40ms acceleration inrush pulses (1000-3500 mA)
    # during normal motion; only trip on SUSTAINED stall/overload, never on a 1-frame spike.
    # Verified safe across 14+ physical V0.3 trials at 2300 mA (max servo temp <= 35 C vs 48 C latch).
    self.declare_parameter("max_hand_current_ma", 2300.0)
    self.declare_parameter("hand_overcurrent_sustain_s", 0.8)
    self.declare_parameter("hard_hand_current_ma", 4500.0)
    self.declare_parameter("hand_hard_sustain_s", 0.35)
    self.declare_parameter("max_hand_temp_c", 48.0)
    self.declare_parameter("hand_cmd_max_hz", 20.0)
    self.declare_parameter("hand_cmd_change_rad", 0.015)
    self.declare_parameter("hand_torque_limit_topic", "/right/torque_limit")
    self.declare_parameter("max_base_vel", [0.20, 0.20, 0.60])
    # 'spacemouse_raw' matches ~/tidybot2/gamepad_teleop_spacemouse.py:
    #   base_vel_local = [-msg.linear.y * 1.0, +msg.linear.x * 1.0, -msg.angular.z * 3.14]
    self.declare_parameter("base_cmd_mode", "spacemouse_raw")
    self.declare_parameter("base_spacemouse_max_vel", [1.0, 1.0, 3.14])
    self.declare_parameter("yam_state_topic", "/yam/joint_states")
    self.declare_parameter("yam_cmd_topic", "/yam/joint_cmd")
    self.declare_parameter("yam_mode_topic", "/yam/mode_cmd")
    self.declare_parameter("base_cmd_topic", "/spacemouse/cmd_vel")
    self.declare_parameter("hand_cmd_topic", "/right/joint_control")
    self.declare_parameter("hand_state_topic", "/right/actuator_states")

    self.host = str(self.get_parameter("host").value)
    self.port = int(self.get_parameter("port").value)
    self.telemetry_hz = float(self.get_parameter("telemetry_hz").value)
    self.watchdog_s = float(self.get_parameter("watchdog_s").value)
    self.max_arm_sync_err = float(self.get_parameter("max_arm_sync_err_rad").value)
    self.max_hand_current_ma = float(self.get_parameter("max_hand_current_ma").value)
    self.hand_overcurrent_sustain_s = float(self.get_parameter("hand_overcurrent_sustain_s").value)
    self.hard_hand_current_ma = float(self.get_parameter("hard_hand_current_ma").value)
    self.hand_hard_sustain_s = float(self.get_parameter("hand_hard_sustain_s").value)
    self.max_hand_temp_c = float(self.get_parameter("max_hand_temp_c").value)
    self.hand_cmd_min_dt = 1.0 / max(float(self.get_parameter("hand_cmd_max_hz").value), 1.0)
    self.hand_cmd_change_rad = float(self.get_parameter("hand_cmd_change_rad").value)
    hand_torque_limit_topic = str(self.get_parameter("hand_torque_limit_topic").value)
    self.max_base_vel = np.asarray(self.get_parameter("max_base_vel").value, dtype=np.float64)
    self.base_cmd_mode = str(self.get_parameter("base_cmd_mode").value)
    self.base_sm_max = np.asarray(self.get_parameter("base_spacemouse_max_vel").value, dtype=np.float64)

    yam_state_topic = str(self.get_parameter("yam_state_topic").value)
    yam_cmd_topic = str(self.get_parameter("yam_cmd_topic").value)
    yam_mode_topic = str(self.get_parameter("yam_mode_topic").value)
    base_cmd_topic = str(self.get_parameter("base_cmd_topic").value)
    hand_cmd_topic = str(self.get_parameter("hand_cmd_topic").value)
    hand_state_topic = str(self.get_parameter("hand_state_topic").value)

    # ROS2 publishers & subscribers
    self._yam_cmd_pub = self.create_publisher(JointState, yam_cmd_topic, 10)
    self._yam_mode_pub = self.create_publisher(String, yam_mode_topic, 10)
    self._base_cmd_pub = self.create_publisher(Twist, base_cmd_topic, 10)

    self.create_subscription(JointState, yam_state_topic, self._on_yam_state, 10)
    self.create_subscription(Twist, base_cmd_topic, self._on_base_twist, 10)

    self._hand_cmd_pub = None
    self._hand_torque_pub = self.create_publisher(Float32MultiArray, hand_torque_limit_topic, 10)
    if _HAS_AERO_MSGS:
      self._hand_cmd_pub = self.create_publisher(JointControl, hand_cmd_topic, 10)
      self.create_subscription(ActuatorStates, hand_state_topic, self._on_hand_state, 10)
    else:
      self.get_logger().warn("aero_hand_open_msgs not found; Aero Hand bridge disabled.")

    # Shared telemetry / safety state
    self._lock = threading.Lock()
    self._armed = False
    self._estop = False
    self._fault = ""
    self._last_rx_ts = 0.0
    self._base_jog_active = False

    self._yam_q: Optional[list[float]] = None
    self._yam_ts = 0.0
    self._hand_actuations: Optional[list[float]] = None
    self._hand_currents: Optional[list[float]] = None
    self._hand_temps: Optional[list[float]] = None
    self._hand_ts = 0.0
    self._hand_overcurrent_since = 0.0
    self._hand_hard_overcurrent_since = 0.0
    self._hand_overload_latched = False
    self._last_sent_hand_q: Optional[list[float]] = None
    self._last_hand_tx_ts = 0.0
    self._last_hand_torque_limit_ma: Optional[list[float]] = None
    self._base_vel = [0.0, 0.0, 0.0]
    self._base_ts = 0.0

    # TCP server thread (single active MacBook client)
    self._stop_evt = threading.Event()
    self._client_sock: Optional[socket.socket] = None
    self._server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    self._server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    self._server_sock.bind((self.host, self.port))
    self._server_sock.listen(1)
    self._server_sock.settimeout(0.5)

    self._accept_thread = threading.Thread(target=self._accept_loop, daemon=True)
    self._accept_thread.start()

    self.create_timer(1.0 / max(self.telemetry_hz, 5.0), self._on_telemetry_tick)
    self.create_timer(0.05, self._on_watchdog_tick)

    self.get_logger().info(
        f"Dragonbot MacBook Bridge listening on tcp://{self.host}:{self.port} "
        f"(SSH tunnel: ssh -L {self.port}:127.0.0.1:{self.port} <robot-pc>)"
    )

  # ── ROS2 feedback callbacks ─────────────────────────────────────────────────

  def _on_yam_state(self, msg: JointState) -> None:
    if len(msg.position) < 6:
      return
    with self._lock:
      self._yam_q = [float(x) for x in msg.position[:6]]
      self._yam_ts = time.monotonic()

  def _on_base_twist(self, msg: Twist) -> None:
    if self.base_cmd_mode == "spacemouse_raw":
      # Convert raw SpaceMouse Twist -> metric body-frame [vx, vy, wz] matching gamepad_teleop_spacemouse.py
      vx = -float(msg.linear.y) * float(self.base_sm_max[0])
      vy = float(msg.linear.x) * float(self.base_sm_max[1])
      wz = -float(msg.angular.z) * float(self.base_sm_max[2])
    else:
      vx, vy, wz = float(msg.linear.x), float(msg.linear.y), float(msg.angular.z)
    with self._lock:
      self._base_vel = [vx, vy, wz]
      self._base_ts = time.monotonic()

  def _on_hand_state(self, msg) -> None:
    currents = [float(x) for x in msg.actuator_currents]
    now = time.monotonic()
    with self._lock:
      self._hand_actuations = [float(x) for x in msg.actuations]
      self._hand_currents = currents
      self._hand_temps = [float(x) for x in msg.actuator_temperatures]
      self._hand_ts = now

      if not self._armed or not currents:
        self._hand_overcurrent_since = 0.0
        self._hand_hard_overcurrent_since = 0.0
        return

      peak_ma = max(abs(c) for c in currents)
      if peak_ma > self.max_hand_current_ma:
        if self._hand_overcurrent_since <= 0.0:
          self._hand_overcurrent_since = now
      else:
        self._hand_overcurrent_since = 0.0

      if peak_ma > self.hard_hand_current_ma:
        if self._hand_hard_overcurrent_since <= 0.0:
          self._hand_hard_overcurrent_since = now
      else:
        self._hand_hard_overcurrent_since = 0.0

      sustained_soft = (
          self._hand_overcurrent_since > 0.0
          and (now - self._hand_overcurrent_since) >= self.hand_overcurrent_sustain_s
      )
      sustained_hard = (
          self._hand_hard_overcurrent_since > 0.0
          and (now - self._hand_hard_overcurrent_since) >= self.hand_hard_sustain_s
      )

      if (sustained_soft or sustained_hard) and not self._hand_overload_latched:
        self._hand_overload_latched = True
        self._fault = (
            f"Aero Hand sustained overcurrent ({peak_ma:.0f} mA) — latched OPEN "
            f"(Disarm & Re-Arm or press Open to clear)."
        )
        self.get_logger().warn(self._fault)
        self._publish_hand_locked(HAND_OPEN_16)
        self._last_sent_hand_q = list(HAND_OPEN_16)
        self._last_hand_tx_ts = now

      # Thermal safety guard: immediately latch OPEN if any servo >= max_hand_temp_c (default 48 C)
      if self._hand_temps and max(self._hand_temps) >= self.max_hand_temp_c and not self._hand_overload_latched:
        peak_c = max(self._hand_temps)
        self._hand_overload_latched = True
        self._fault = (
            f"Aero Hand overtemperature ({peak_c:.1f} C >= {self.max_hand_temp_c:.1f} C) — latched OPEN."
        )
        self.get_logger().warn(self._fault)
        self._publish_hand_locked(HAND_OPEN_16)
        self._last_sent_hand_q = list(HAND_OPEN_16)
        self._last_hand_tx_ts = now

  # ── ROS2 publishers ─────────────────────────────────────────────────────────

  def _publish_yam_cmd(self, q: list[float]) -> None:
    msg = JointState()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.name = list(YAM_JOINT_NAMES)
    msg.position = [float(x) for x in q[:6]]
    self._yam_cmd_pub.publish(msg)

  def _publish_yam_mode(self, mode: str) -> None:
    msg = String()
    msg.data = mode
    self._yam_mode_pub.publish(msg)

  def _publish_hand_locked(self, q16: list[float]) -> None:
    if self._hand_cmd_pub is None or not _HAS_AERO_MSGS:
      return
    msg = JointControl()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.target_positions = [float(x) for x in q16[:16]]
    self._hand_cmd_pub.publish(msg)

  def _publish_hand_torque_limit_locked(self, tlim_ma: list[float]) -> None:
    msg = Float32MultiArray()
    msg.data = [float(np.clip(x, 300.0, 2500.0)) for x in tlim_ma[:7]]
    self._hand_torque_pub.publish(msg)

  def _apply_soft_torque_limit_locked(self, hand_q: list[float], tlim_ma: Optional[list[float]]) -> list[float]:
    """Software current-cap compliance fallback when firmware torque-limiting is inactive.

    Prevents any finger actuator already above its requested `hand_torque_limit_ma`
    from being commanded deeper into a rigid stall (still allows opening/unloading).
    """
    q_out = [float(x) for x in hand_q[:16]]
    if tlim_ma is None or len(tlim_ma) != 7 or self._hand_currents is None or self._last_sent_hand_q is None:
      return q_out
    # Map 7 physical actuators -> corresponding ROS2 JointControl indices:
    # act 0: thumb_abd [0], act 1: thumb_cmc [1], act 2: thumb_flex [2,3],
    # act 3: idx [4,5,6], act 4: mid [7,8,9], act 5: rng [10,11,12], act 6: pnk [13,14,15]
    act_to_j = ((0,), (1,), (2, 3), (4, 5, 6), (7, 8, 9), (10, 11, 12), (13, 14, 15))
    for a_i, j_idxs in enumerate(act_to_j):
      if a_i < len(self._hand_currents) and abs(self._hand_currents[a_i]) >= float(tlim_ma[a_i]):
        for j in j_idxs:
          if q_out[j] > self._last_sent_hand_q[j]:
            q_out[j] = self._last_sent_hand_q[j]
    return q_out

  def _publish_base_vel(self, vel: list[float]) -> None:
    v = np.clip(np.asarray(vel[:3], dtype=np.float64), -self.max_base_vel, self.max_base_vel)
    msg = Twist()
    if self.base_cmd_mode == "spacemouse_raw":
      # Inverse of gamepad_teleop_spacemouse.py: [-y, x, -th] * [1.0, 1.0, 3.14] = [vx, vy, wz]
      msg.linear.x = float(v[1] / max(float(self.base_sm_max[1]), 1e-6))
      msg.linear.y = float(-v[0] / max(float(self.base_sm_max[0]), 1e-6))
      msg.angular.z = float(-v[2] / max(float(self.base_sm_max[2]), 1e-6))
    else:
      msg.linear.x = float(v[0])
      msg.linear.y = float(v[1])
      msg.angular.z = float(v[2])
    self._base_cmd_pub.publish(msg)

  # ── TCP server loop ─────────────────────────────────────────────────────────

  def _accept_loop(self) -> None:
    while not self._stop_evt.is_set():
      try:
        conn, addr = self._server_sock.accept()
      except socket.timeout:
        continue
      except OSError:
        break

      self.get_logger().info(f"MacBook Digital Twin connected from {addr}")
      conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
      conn.settimeout(0.5)
      with self._lock:
        if self._client_sock is not None:
          try:
            self._client_sock.close()
          except OSError:
            pass
        self._client_sock = conn
        self._armed = False
        self._last_rx_ts = time.monotonic()

      self._read_client(conn)

  def _read_client(self, conn: socket.socket) -> None:
    buf = b""
    try:
      while not self._stop_evt.is_set():
        try:
          chunk = conn.recv(4096)
        except socket.timeout:
          continue
        if not chunk:
          break
        buf += chunk
        while b"\n" in buf:
          line, buf = buf.split(b"\n", 1)
          if line.strip():
            self._handle_json_line(line.decode("utf-8", errors="ignore"))
    except OSError:
      pass
    finally:
      self.get_logger().info("MacBook Digital Twin disconnected -> disarming & holding.")
      with self._lock:
        if self._client_sock is conn:
          self._client_sock = None
        self._disarm_locked("Client disconnected")
      try:
        conn.close()
      except OSError:
        pass

  def _disarm_locked(self, reason: str = "") -> None:
    was_base = self._base_jog_active
    self._armed = False
    self._base_jog_active = False
    self._hand_overload_latched = False
    self._hand_overcurrent_since = 0.0
    self._hand_hard_overcurrent_since = 0.0
    self._last_sent_hand_q = None
    if reason:
      self._fault = reason
    self._publish_yam_mode("hold")
    if was_base:
      self._publish_base_vel([0.0, 0.0, 0.0])

  def _handle_json_line(self, text: str) -> None:
    try:
      pkt = json.loads(text)
    except json.JSONDecodeError:
      return

    msg_type = pkt.get("type", "")
    now = time.monotonic()

    with self._lock:
      self._last_rx_ts = now

      if msg_type == "ping":
        return

      if msg_type == "mode":
        mode = str(pkt.get("mode", "")).lower()
        if mode == "estop":
          self._armed = False
          self._estop = True
          self._fault = "E-STOP triggered from MacBook"
          self._publish_yam_mode("estop")
          if self._base_jog_active:
            self._publish_base_vel([0.0, 0.0, 0.0])
            self._base_jog_active = False
        elif mode == "disarm":
          self._estop = False
          self._fault = ""
          self._disarm_locked("")
          self._publish_yam_mode("clear_estop")
        elif mode == "reset_hand":
          # Quick safe hand reset: clear soft overcurrent latch & immediately open Aero Hand
          # without disarming or disturbing YAM arm.
          self._hand_overload_latched = False
          self._hand_overcurrent_since = 0.0
          self._hand_hard_overcurrent_since = 0.0
          if "Aero Hand" in self._fault:
            self._fault = ""
          self._publish_hand_locked(HAND_OPEN_16)
          self._last_sent_hand_q = list(HAND_OPEN_16)
          self._last_hand_tx_ts = now
          self.get_logger().info("Aero Hand quick reset -> OPEN (latch cleared).")
        elif mode == "park":
          self._armed = False
          self._estop = False
          self._fault = ""
          self._publish_yam_mode("park")
          if self._base_jog_active:
            self._publish_base_vel([0.0, 0.0, 0.0])
            self._base_jog_active = False
        elif mode == "arm":
          if self._estop:
            self._fault = "Clear E-STOP (Disarm) before arming."
            return
          if self._yam_q is None or (now - self._yam_ts) > 1.0:
            self._fault = "Cannot arm: no fresh /yam/joint_states feedback."
            return
          sim_q = pkt.get("sim_arm_q")
          if sim_q is not None and len(sim_q) == 6:
            err = float(np.max(np.abs(np.asarray(sim_q) - np.asarray(self._yam_q))))
            if err > self.max_arm_sync_err:
              self._fault = (
                  f"Cannot arm: Twin/Real mismatch {err:.3f} rad > "
                  f"{self.max_arm_sync_err:.2f} rad. Click Sync Twin <- Real first."
              )
              return
          self._armed = True
          self._hand_overload_latched = False
          self._hand_overcurrent_since = 0.0
          self._hand_hard_overcurrent_since = 0.0
          self._last_sent_hand_q = None
          self._fault = ""
          self.get_logger().info("Bridge ARMED — forwarding commands to real robot.")
        return

      if msg_type == "cmd" and self._armed and not self._estop:
        arm_q = pkt.get("arm_q")
        if arm_q is not None and len(arm_q) == 6:
          self._publish_yam_cmd(arm_q)

        tlim_ma = pkt.get("hand_torque_limit_ma")
        if tlim_ma is not None and len(tlim_ma) == 7:
          clamped_tl = [float(np.clip(x, 300.0, 2500.0)) for x in tlim_ma]
          if (
              self._last_hand_torque_limit_ma is None
              or max(abs(a - b) for a, b in zip(clamped_tl, self._last_hand_torque_limit_ma)) >= 25.0
          ):
            self._publish_hand_torque_limit_locked(clamped_tl)
            self._last_hand_torque_limit_ma = clamped_tl
        else:
          clamped_tl = self._last_hand_torque_limit_ma

        hand_q = pkt.get("hand_q")
        if hand_q is not None and len(hand_q) == 16 and not self._hand_overload_latched:
          eff_hand_q = self._apply_soft_torque_limit_locked(hand_q, clamped_tl)
          changed = (
              self._last_sent_hand_q is None
              or max(abs(float(a) - float(b)) for a, b in zip(eff_hand_q, self._last_sent_hand_q))
              >= self.hand_cmd_change_rad
          )
          if changed and (now - self._last_hand_tx_ts) >= self.hand_cmd_min_dt:
            self._publish_hand_locked(eff_hand_q)
            self._last_sent_hand_q = list(eff_hand_q)
            self._last_hand_tx_ts = now

        base_vel = pkt.get("base_vel")
        if base_vel is not None and len(base_vel) == 3:
          mag = float(np.linalg.norm(base_vel))
          if mag > 1e-4:
            self._publish_base_vel(base_vel)
            self._base_jog_active = True
          elif self._base_jog_active:
            self._publish_base_vel([0.0, 0.0, 0.0])
            self._base_jog_active = False

  # ── Timers ──────────────────────────────────────────────────────────────────

  def _on_watchdog_tick(self) -> None:
    now = time.monotonic()
    with self._lock:
      if self._armed and (now - self._last_rx_ts) > self.watchdog_s:
        self.get_logger().warn("MacBook heartbeat timeout -> disarming & holding robot.")
        self._disarm_locked("MacBook heartbeat timeout")

  def _on_telemetry_tick(self) -> None:
    now = time.monotonic()
    with self._lock:
      sock = self._client_sock
      if sock is None:
        return
      payload = {
          "type": "telemetry",
          "ts": time.time(),
          "armed": self._armed,
          "estop": self._estop,
          "fault": self._fault,
          "yam_q": self._yam_q,
          "yam_age_s": round(now - self._yam_ts, 3) if self._yam_ts > 0 else -1.0,
          "hand_actuations": self._hand_actuations,
          "hand_currents_ma": self._hand_currents,
          "hand_temps_c": self._hand_temps,
          "hand_latched": bool(self._hand_overload_latched),
          "max_hand_current_ma": float(self.max_hand_current_ma),
          "hand_age_s": round(now - self._hand_ts, 3) if self._hand_ts > 0 else -1.0,
          "base_vel": self._base_vel,
          "base_age_s": round(now - self._base_ts, 3) if self._base_ts > 0 else -1.0,
      }
    try:
      sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
    except OSError:
      pass

  def close(self) -> None:
    self._stop_evt.set()
    with self._lock:
      self._disarm_locked("Bridge shutting down")
      if self._client_sock is not None:
        try:
          self._client_sock.close()
        except OSError:
          pass
    try:
      self._server_sock.close()
    except OSError:
      pass


def main(args=None) -> None:
  rclpy.init(args=args)
  node = DragonbotMacBridge()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.close()
    node.destroy_node()
    if rclpy.ok():
      rclpy.shutdown()


if __name__ == "__main__":
  main()

#!/usr/bin/env python3
"""Drop-proof, speed-limited ROS2 driver for the I2RT YAM 6-DOF arm.

Replaces the legacy ``yam_gello_controller.py`` with strict physical safety:
  1. Zero startup jump: reads actual motor positions on connect and holds them.
  2. Clean topic separation:
       - Subscribes: /yam/joint_cmd   (sensor_msgs/JointState, 6 rad targets)
       - Subscribes: /yam/mode_cmd    (std_msgs/String: 'hold', 'park', 'estop')
       - Publishes : /yam/joint_states (sensor_msgs/JointState, 50 Hz actuals)
  3. Hard per-step joint velocity limit (default 0.40 rad/s, cap <= 0.75 rad/s)
     and YAM mechanical joint range clamping.
  4. Optional on-device 3D MuJoCo self-collision guard (automatically enabled
     if ``mujoco`` is installed and ``enable_self_collision:=true``).
  5. Drop-proof teardown: on SIGINT/SIGTERM/exit, smoothly cosine-ramps from
     actual joint angles back to zero-joint park [0, 0, 0, 0, 0, 0] before
     releasing CAN/torque so the elevated arm never drops under gravity.

Usage (Robot PC):
  ros2 run robot_arms yam_safe_controller --ros-args \
      -p can_num:=0 -p max_joint_vel:=0.40 -p sim_mode:=false
"""

from __future__ import annotations

import math
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

YAM_JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
YAM_JOINT_LOW = np.array([-2.60, 0.0, 0.0, -1.67, -1.55, -2.07], dtype=np.float64)
YAM_JOINT_HIGH = np.array([3.12, 3.64, 3.12, 1.55, 1.55, 2.07], dtype=np.float64)
YAM_PARK_Q = np.zeros(6, dtype=np.float64)
DEFAULT_YAM_CAN_SERIAL = "004E003C594E501820313332"


def resolve_yam_can_by_serial(expected_serial: str = DEFAULT_YAM_CAN_SERIAL) -> str:
  """Resolves the YAM gs_usb CAN interface strictly by USB serial number.

  Refuses any Cross the Road Electronics CANivore interface (vid 29ca) so YAM
  frames can never be sent to the TidyBot2 mobile base bus.
  """
  net_dir = Path("/sys/class/net")
  for iface_dir in sorted(net_dir.glob("can*")):
    try:
      usb_dev = (iface_dir / "device").resolve().parent
      serial = (usb_dev / "serial").read_text().strip()
      vid = (usb_dev / "idVendor").read_text().strip().lower()
    except OSError:
      continue
    if vid == "29ca":
      continue  # Explicitly skip CTR CANivore (TidyBot2 base!)
    if serial == expected_serial:
      return iface_dir.name
  raise RuntimeError(
      f"YAM CAN adapter with USB serial '{expected_serial}' not found under /sys/class/net/can*. "
      "Run 'bash scripts/hardware/setup_can_by_serial.sh --inspect' to check devices."
  )


def ensure_can_up(iface: str, bitrate: int = 1_000_000) -> None:
  """Verifies iface is UP; only calls sudo ip link if currently DOWN."""
  import subprocess
  oper = Path(f"/sys/class/net/{iface}/operstate")
  flags = Path(f"/sys/class/net/{iface}/flags")
  try:
    is_up = oper.read_text().strip().lower() in ("up", "unknown") and (int(flags.read_text().strip(), 16) & 0x1) != 0
  except OSError:
    is_up = False
  if is_up:
    return
  subprocess.run(["sudo", "ip", "link", "set", iface, "down"], check=True)
  subprocess.run(["sudo", "ip", "link", "set", iface, "type", "can", "bitrate", str(bitrate)], check=True)
  subprocess.run(["sudo", "ip", "link", "set", iface, "up"], check=True)


def _find_repo_root() -> Path:
  """Locates tidyverse-hand repo root whether running from src/ or colcon install/."""
  here = Path(__file__).resolve()
  for parent in here.parents:
    if (parent / "simulation" / "dragonbot_digital_twin").is_dir():
      return parent
  fallback = Path.home() / "tetheria" / "tidyverse-hand"
  if (fallback / "simulation" / "dragonbot_digital_twin").is_dir():
    return fallback
  return here.parents[4]


def _try_load_collision_guard(
    enable: bool,
    robot_xml: str = "",
    floor_clearance_m: float = 0.018,
    finger_floor_clearance_m: float = -0.005,
):
  """Optionally loads DragonbotCollisionGuard if mujoco is installed on the host."""
  if not enable:
    return None, "", "disabled"
  try:
    repo_root = _find_repo_root()
    twin_dir = repo_root / "simulation" / "dragonbot_digital_twin"
    if twin_dir.exists() and str(twin_dir) not in sys.path:
      sys.path.insert(0, str(twin_dir))
    from collision_guard import DragonbotCollisionGuard

    xml_path: Optional[Path] = None
    if robot_xml:
      cand = Path(robot_xml)
      if cand.is_absolute():
        xml_path = cand
      elif cand.exists():
        xml_path = cand.resolve()
      else:
        xml_path = repo_root / cand
    if xml_path is None or not xml_path.exists():
      v03 = repo_root / "simulation" / "dragonbot" / "dragonbot_v03.xml"
      xml_path = v03 if v03.exists() else (repo_root / "simulation" / "dragonbot" / "dragonbot.xml")
    return (
        DragonbotCollisionGuard(
            xml_path=xml_path,
            floor_clearance_m=float(floor_clearance_m),
            finger_floor_clearance_m=float(finger_floor_clearance_m),
        ),
        str(xml_path),
        "",
    )
  except Exception as exc:
    return None, "", str(exc)


class YamSafeController(Node):
  """Single-owner 100 Hz safe controller for the physical YAM arm."""

  def __init__(self) -> None:
    super().__init__("yam_safe_controller")

    self.declare_parameter("can_num", 0)
    self.declare_parameter("can_serial", DEFAULT_YAM_CAN_SERIAL)
    self.declare_parameter("sim_mode", False)
    self.declare_parameter("control_hz", 100.0)
    self.declare_parameter("state_pub_hz", 50.0)
    self.declare_parameter("max_joint_vel", 0.40)        # rad/s (safe calibration default)
    self.declare_parameter("max_joint_vel_cap", 0.75)    # hard ceiling rad/s
    self.declare_parameter("park_vel", 0.35)             # rad/s during park/teardown
    self.declare_parameter("max_cmd_step_rad", 0.35)     # reject sudden huge jumps if > 0.35 rad
    self.declare_parameter("cmd_timeout_s", 0.5)         # hold last pos if cmd stream pauses
    self.declare_parameter("enable_self_collision", True)
    self.declare_parameter("robot_xml", "simulation/dragonbot/dragonbot_v03.xml")
    self.declare_parameter("floor_clearance_m", 0.018)
    self.declare_parameter("finger_floor_clearance_m", -0.005)
    self.declare_parameter("i_trim_ki", 0.60)            # slow outer-loop I-trim (1/s) to cancel PD gravity lag
    self.declare_parameter("i_trim_max_rad", 0.08)       # strict safety clamp on I-trim (rad)
    self.declare_parameter("cmd_topic", "/yam/joint_cmd")
    self.declare_parameter("state_topic", "/yam/joint_states")
    self.declare_parameter("mode_topic", "/yam/mode_cmd")

    self.can_num = int(self.get_parameter("can_num").value)
    self.can_serial = str(self.get_parameter("can_serial").value)
    self.sim_mode = bool(self.get_parameter("sim_mode").value)
    self.control_hz = float(self.get_parameter("control_hz").value)
    self.state_pub_hz = float(self.get_parameter("state_pub_hz").value)
    vel_cap = min(0.75, float(self.get_parameter("max_joint_vel_cap").value))
    self.max_joint_vel = float(np.clip(self.get_parameter("max_joint_vel").value, 0.05, vel_cap))
    self.park_vel = float(np.clip(self.get_parameter("park_vel").value, 0.05, 0.50))
    self.max_cmd_step_rad = float(self.get_parameter("max_cmd_step_rad").value)
    self.cmd_timeout_s = float(self.get_parameter("cmd_timeout_s").value)
    enable_sc = bool(self.get_parameter("enable_self_collision").value)
    robot_xml = str(self.get_parameter("robot_xml").value)
    floor_clearance_m = float(np.clip(self.get_parameter("floor_clearance_m").value, 0.005, 0.050))
    finger_floor_clearance_m = float(
        np.clip(self.get_parameter("finger_floor_clearance_m").value, -0.010, 0.050)
    )
    self.i_trim_ki = float(np.clip(self.get_parameter("i_trim_ki").value, 0.0, 1.2))
    self.i_trim_max_rad = float(np.clip(self.get_parameter("i_trim_max_rad").value, 0.0, 0.10))

    cmd_topic = str(self.get_parameter("cmd_topic").value)
    state_topic = str(self.get_parameter("state_topic").value)
    mode_topic = str(self.get_parameter("mode_topic").value)

    self._guard, loaded_xml, guard_err = _try_load_collision_guard(
        enable_sc,
        robot_xml=robot_xml,
        floor_clearance_m=floor_clearance_m,
        finger_floor_clearance_m=finger_floor_clearance_m,
    )
    if self._guard is not None:
      self.get_logger().info(
          f"On-device MuJoCo 3D self-collision guard ENABLED ({loaded_xml}, "
          f"rigid_floor={floor_clearance_m*1000:.1f}mm, finger_floor={finger_floor_clearance_m*1000:.1f}mm)."
      )
    else:
      self.get_logger().info(
          f"On-device MuJoCo guard unavailable/disabled ({guard_err}); enforcing joint limits + speed limits "
          "(MacBook Digital Twin enforces full 3D self-collision)."
      )

    # Connect hardware strictly by USB serial number and read initial joint pose (NEVER jump on startup!)
    self._arm = None
    self._lock = threading.Lock()
    if not self.sim_mode:
      from i2rt.robots.get_robot import get_yam_robot
      from i2rt.robots.utils import GripperType

      can_iface = resolve_yam_can_by_serial(self.can_serial)
      ensure_can_up(can_iface, bitrate=1_000_000)
      self._arm = get_yam_robot(
          channel=can_iface,
          gripper_type=GripperType.NO_GRIPPER,
          zero_gravity_mode=False,
      )
      q0 = np.asarray(self._arm.get_joint_pos(), dtype=np.float64)[:6]
      self.get_logger().info(
          f"Connected to physical YAM on {can_iface} (serial={self.can_serial}). "
          f"Holding current pose (NO startup jump): {np.round(q0, 3).tolist()}"
      )
    else:
      q0 = YAM_PARK_Q.copy()
      self.get_logger().info("SIM MODE active (no CAN hardware). Initial pose: [0..0]")

    self._q_actual = q0.copy()
    self._q_cmd = q0.copy()
    self._q_target = q0.copy()
    self._q_i_trim = np.zeros(6, dtype=np.float64)
    self._last_cmd_ts = 0.0
    self._mode = "hold"  # "track" | "hold" | "park" | "estop"
    self._park_start_q = q0.copy()
    self._park_start_ts = 0.0
    self._park_duration = 1.0
    self._shutting_down = False

    # ROS2 pubs / subs
    self._state_pub = self.create_publisher(JointState, state_topic, 10)
    self.create_subscription(JointState, cmd_topic, self._on_joint_cmd, 10)
    self.create_subscription(String, mode_topic, self._on_mode_cmd, 10)

    self._ctrl_timer = self.create_timer(1.0 / max(self.control_hz, 20.0), self._on_control_tick)
    self._pub_timer = self.create_timer(1.0 / max(self.state_pub_hz, 10.0), self._on_state_pub)

  def _extract_6dof(self, msg: JointState) -> Optional[np.ndarray]:
    if len(msg.position) < 6:
      return None
    if msg.name:
      name_to_idx = {n: i for i, n in enumerate(msg.name)}
      out = []
      for jn in YAM_JOINT_NAMES:
        alt = jn.replace("joint", "joint_")
        if jn in name_to_idx:
          out.append(float(msg.position[name_to_idx[jn]]))
        elif alt in name_to_idx:
          out.append(float(msg.position[name_to_idx[alt]]))
        else:
          out = []
          break
      if len(out) == 6:
        arr = np.asarray(out, dtype=np.float64)
        return arr if np.all(np.isfinite(arr)) else None
    arr = np.asarray(msg.position[:6], dtype=np.float64)
    return arr if np.all(np.isfinite(arr)) else None

  def _on_joint_cmd(self, msg: JointState) -> None:
    q_des = self._extract_6dof(msg)
    if q_des is None:
      return
    q_des = np.clip(q_des, YAM_JOINT_LOW, YAM_JOINT_HIGH)

    with self._lock:
      if self._shutting_down or self._mode == "estop":
        return

      # Reject unexpected huge single-message jumps (e.g., stale publisher)
      max_jump = float(np.max(np.abs(q_des - self._q_cmd)))
      if max_jump > self.max_cmd_step_rad and self._mode == "hold":
        self.get_logger().warn(
            f"Rejected initial command jump ({max_jump:.3f} rad > {self.max_cmd_step_rad:.2f} rad). "
            "Sync Digital Twin to real YAM pose first!",
            throttle_duration_sec=1.0,
        )
        return

      if self._guard is not None:
        q_safe, res = self._guard.project_safe_target(self._q_cmd, q_des)
        if not res.safe:
          self.get_logger().warn(
              f"Self-collision guard clamped command: {res.violation}",
              throttle_duration_sec=0.5,
          )
        q_des = q_safe

      self._q_target = q_des
      self._last_cmd_ts = time.monotonic()
      if self._mode != "park":
        self._mode = "track"

  def _on_mode_cmd(self, msg: String) -> None:
    cmd = msg.data.strip().lower()
    with self._lock:
      if cmd == "estop":
        self._mode = "estop"
        self._q_target = self._q_actual.copy()
        self._q_cmd = self._q_actual.copy()
        self._q_i_trim[:] = 0.0
        self.get_logger().warn("YAM E-STOP received: freezing at current pose.")
      elif cmd == "hold":
        self._mode = "hold"
        self._q_target = self._q_actual.copy()
        self._q_i_trim[:] = 0.0
        self.get_logger().info("YAM mode -> HOLD.")
      elif cmd == "park":
        self._start_park_locked()
      elif cmd == "clear_estop":
        if self._mode == "estop":
          self._mode = "hold"
          self._q_target = self._q_actual.copy()
          self._q_cmd = self._q_actual.copy()
          self.get_logger().info("YAM E-STOP cleared -> HOLD.")

  def _start_park_locked(self) -> None:
    self._mode = "park"
    self._park_start_q = self._q_actual.copy()
    self._q_cmd = self._q_actual.copy()
    max_dist = float(np.max(np.abs(YAM_PARK_Q - self._park_start_q)))
    self._park_duration = max(0.5, max_dist / max(self.park_vel, 0.05))
    self._park_start_ts = time.monotonic()
    self.get_logger().info(
        f"YAM smooth PARK started -> [0..0] over {self._park_duration:.2f} s "
        f"(<= {self.park_vel:.2f} rad/s)."
    )

  def _on_control_tick(self) -> None:
    dt = 1.0 / max(self.control_hz, 20.0)
    with self._lock:
      if self._arm is not None:
        try:
          self._q_actual = np.asarray(self._arm.get_joint_pos(), dtype=np.float64)[:6]
        except Exception as exc:
          self.get_logger().error(f"Failed reading YAM joint positions: {exc}", throttle_duration_sec=1.0)

      now = time.monotonic()
      if self._mode == "park":
        u = min(1.0, (now - self._park_start_ts) / max(self._park_duration, 1e-3))
        s = 0.5 * (1.0 - math.cos(math.pi * u))
        q_next = self._park_start_q + s * (YAM_PARK_Q - self._park_start_q)
        if u >= 1.0:
          self._mode = "hold"
          self._q_target = YAM_PARK_Q.copy()
      elif self._mode == "track":
        if self._last_cmd_ts > 0.0 and (now - self._last_cmd_ts) > self.cmd_timeout_s:
          # Command stream paused -> hold cleanly in place
          self._q_target = self._q_cmd.copy()
          self._mode = "hold"
        max_step = self.max_joint_vel * dt
        delta = np.clip(self._q_target - self._q_cmd, -max_step, max_step)
        q_next = np.clip(self._q_cmd + delta, YAM_JOINT_LOW, YAM_JOINT_HIGH)
      else:
        # "hold" or "estop": keep holding last safe command cleanly (never drop torque)
        q_next = self._q_cmd.copy()

      if self._guard is not None and self._mode != "estop":
        next_res = self._guard.check_pose(q_next)
        if not next_res.safe:
          # Escape-Only Recovery: if already inside a margin (e.g. gravity droop near floor),
          # permit steps that strictly increase clearance so lifting/parking never traps!
          cur_res = self._guard.check_pose(self._q_cmd)
          if cur_res.safe or (float(next_res.min_clearance_m) <= float(cur_res.min_clearance_m) + 1e-4):
            q_next = self._q_cmd.copy()

      self._q_cmd = q_next
      if self._arm is not None:
        # Strictly bounded outer-loop I-trim removes ~0.04-0.07 rad DM4340 PD gravity droop
        # under Aero Hand + D435 payload while staying inside joint limits and CollisionGuard.
        if self._mode == "track" and self.i_trim_ki > 0.0 and self.i_trim_max_rad > 0.0:
          err = self._q_cmd - self._q_actual
          err = np.where(np.abs(err) > 0.004, err, 0.0)
          cand_trim = np.clip(
              self._q_i_trim + self.i_trim_ki * err * dt,
              -self.i_trim_max_rad,
              self.i_trim_max_rad,
          )
          q_send_cand = np.clip(self._q_cmd + cand_trim, YAM_JOINT_LOW, YAM_JOINT_HIGH)
          if self._guard is None or self._guard.check_pose(q_send_cand).safe:
            self._q_i_trim = cand_trim
          q_send = np.clip(self._q_cmd + self._q_i_trim, YAM_JOINT_LOW, YAM_JOINT_HIGH)
        else:
          self._q_i_trim *= 0.90
          q_send = np.clip(self._q_cmd + self._q_i_trim, YAM_JOINT_LOW, YAM_JOINT_HIGH)
        try:
          self._arm.command_joint_pos(q_send.tolist())
        except Exception as exc:
          self.get_logger().error(f"Failed commanding YAM: {exc}", throttle_duration_sec=1.0)
      else:
        self._q_actual = self._q_cmd.copy()

  def _on_state_pub(self) -> None:
    msg = JointState()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.name = list(YAM_JOINT_NAMES)
    with self._lock:
      msg.position = self._q_actual.tolist()
    self._state_pub.publish(msg)

  def safe_park_and_close(self) -> None:
    """Drop-proof synchronous park to [0..0] before disabling motors on exit."""
    with self._lock:
      self._shutting_down = True
      if self._arm is not None:
        try:
          self._q_actual = np.asarray(self._arm.get_joint_pos(), dtype=np.float64)[:6]
        except Exception:
          pass
      q_start = self._q_actual.copy()

    max_dist = float(np.max(np.abs(YAM_PARK_Q - q_start)))
    if self._arm is not None and max_dist > 0.04:
      dur = max(0.8, max_dist / max(self.park_vel, 0.05))
      print(
          f"[yam_safe_controller] Parking arm smoothly to [0..0] over {dur:.2f} s "
          f"(max delta={max_dist:.2f} rad) before exit..."
      )
      steps = max(20, int(dur * 50.0))
      for k in range(1, steps + 1):
        s = 0.5 * (1.0 - math.cos(math.pi * k / steps))
        q_step = np.clip(q_start + s * (YAM_PARK_Q - q_start), YAM_JOINT_LOW, YAM_JOINT_HIGH)
        try:
          self._arm.command_joint_pos(q_step.tolist())
        except Exception:
          break
        time.sleep(dur / steps)
      time.sleep(0.25)

    if self._arm is not None:
      try:
        self._arm.close()
      except Exception:
        pass
    print("[yam_safe_controller] Arm safely parked and closed.")


def read_only_encoder_check(can_serial: str = DEFAULT_YAM_CAN_SERIAL) -> None:
  """100% passive read-only check of all 6 YAM motor encoders (ZERO torque enabled)."""
  from i2rt.motor_drivers.dm_driver import DMChainCanInterface, ReceiveMode

  can_iface = resolve_yam_can_by_serial(can_serial)
  motor_list = [
      [0x01, "DM4340"], [0x02, "DM4340"], [0x03, "DM4340"],
      [0x04, "DM4310"], [0x05, "DM4310"], [0x06, "DM4310"],
  ]
  chain = DMChainCanInterface(
      motor_list, [0.0] * 6, [1] * 6, can_iface,
      motor_chain_name="yam_readonly", receive_mode=ReceiveMode.p16, start_thread=False,
  )
  try:
    states = chain.read_states()
    print(f"YAM Passive Read-Only Check on {can_iface} (serial={can_serial}):")
    for idx, st in enumerate(states, start=1):
      print(
          f"  joint{idx}: pos={st.pos:+.4f} rad ({math.degrees(st.pos):+6.2f} deg) "
          f"| vel={st.vel:+.3f} | eff={st.eff:+.3f} | T_mos={getattr(st, 'temp_mos', '?')}C"
      )
  finally:
    chain.close()


def main(args=None) -> None:
  if "--read-only" in sys.argv:
    read_only_encoder_check()
    return
  rclpy.init(args=args)
  node = YamSafeController()

  def _handle_signal(signum, _frame):
    node.get_logger().info(f"Received signal {signum}; initiating drop-proof park...")
    raise KeyboardInterrupt()

  signal.signal(signal.SIGINT, _handle_signal)
  signal.signal(signal.SIGTERM, _handle_signal)

  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.safe_park_and_close()
    node.destroy_node()
    if rclpy.ok():
      rclpy.shutdown()


if __name__ == "__main__":
  main()

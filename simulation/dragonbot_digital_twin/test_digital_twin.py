"""End-to-end verification suite for the Dragonbot Digital Twin & Self-Collision Guard."""

from __future__ import annotations

import json
import py_compile
import socket
import sys
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _DIR.parents[1]
if str(_DIR) not in sys.path:
  sys.path.insert(0, str(_DIR))

from collision_guard import DragonbotCollisionGuard
from scene_builder import build_digital_twin_spec
from twin_client import TwinBridgeClient


def test_ros2_node_syntax() -> None:
  for rel in [
      "ros2/src/robot_arms/robot_arms/yam_safe_controller.py",
      "ros2/src/dragonbot_teleop/dragonbot_teleop/dragonbot_mac_bridge.py",
  ]:
    p = _REPO_ROOT / rel
    py_compile.compile(str(p), doraise=True)
  print("[PASS] Robot-PC ROS2 nodes syntax check")


def test_collision_guard() -> None:
  g = DragonbotCollisionGuard(self_margin_m=0.015, floor_clearance_m=0.025)

  # 1. Safe working poses must pass
  for name, q in [
      ("home", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
      ("ready", [0.0, 0.8, 1.2, -0.4, 0.0, 0.0]),
      ("forward", [0.0, 1.45, 1.25, 0.2, 0.0, 0.0]),
      ("floor_ready", [0.0, 2.35, 1.15, 0.45, 0.0, 0.0]),
  ]:
    res = g.check_pose(np.array(q))
    assert res.safe, f"Expected safe for {name}, got: {res.violation}"

  # 2. Unsafe poses must be blocked
  for name, q in [
      ("arm_into_base", [0.0, 3.0, 0.3, 0.0, 0.0, 0.0]),
      ("hand_into_link2", [0.0, 1.0, 0.1, -1.5, 0.0, 0.0]),
      ("below_floor", [0.0, 3.55, 2.5, 0.2, 0.0, 0.0]),
      ("joint_limit", [0.0, -0.4, 0.0, 0.0, 0.0, 0.0]),
  ]:
    res = g.check_pose(np.array(q))
    assert not res.safe, f"Expected BLOCKED for {name}, but passed!"

  # 3. Safe projection along unsafe segment must yield a collision-free pose
  q_safe, res = g.project_safe_target(
      np.array([0.0, 0.8, 1.2, -0.4, 0.0, 0.0]),
      np.array([0.0, 3.0, 0.3, 0.0, 0.0, 0.0]),
  )
  assert not res.safe
  assert g.check_pose(q_safe).safe, "Projected target must be collision-free!"
  print("[PASS] 3D self-collision, floor-clearance, joint-limit, and path projection guard")


def test_scene_compile() -> None:
  spec = build_digital_twin_spec()
  model = spec.compile()
  data = mujoco.MjData(model)
  mujoco.mj_forward(model, data)
  assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site") >= 0
  assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "ee_target_marker") >= 0
  assert model.nq == 25 and model.nu == 16
  print(f"[PASS] Digital Twin scene compile (nq={model.nq}, nu={model.nu})")


def test_bridge_loopback() -> None:
  """Verifies MacBook TwinBridgeClient against a local mock Robot-PC TCP server."""
  srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
  srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
  srv.bind(("127.0.0.1", 0))
  port = srv.getsockname()[1]
  srv.listen(1)

  rx_cmds: list[dict] = []
  stop = threading.Event()

  def _mock_server():
    conn, _ = srv.accept()
    conn.settimeout(0.2)
    telem = {
        "type": "telemetry",
        "ts": time.time(),
        "armed": False,
        "estop": False,
        "fault": "",
        "yam_q": [0.0, 0.5, 0.8, -0.2, 0.0, 0.0],
        "yam_age_s": 0.01,
        "hand_actuations": [0.0] * 7,
        "hand_currents_ma": [120.0] * 7,
        "hand_temps_c": [31.5] * 7,
        "hand_age_s": 0.01,
        "base_vel": [0.05, 0.0, 0.0],
        "base_age_s": 0.01,
    }
    buf = b""
    while not stop.is_set():
      telem["ts"] = time.time()
      try:
        conn.sendall((json.dumps(telem) + "\n").encode("utf-8"))
        chunk = conn.recv(4096)
        if not chunk:
          break
        buf += chunk
        while b"\n" in buf:
          line, buf = buf.split(b"\n", 1)
          pkt = json.loads(line.decode("utf-8"))
          if pkt.get("type") == "mode" and pkt.get("mode") == "arm":
            telem["armed"] = True
          elif pkt.get("type") == "cmd":
            rx_cmds.append(pkt)
      except socket.timeout:
        continue
      except OSError:
        break
    conn.close()
    srv.close()

  th = threading.Thread(target=_mock_server, daemon=True)
  th.start()

  client = TwinBridgeClient(host="127.0.0.1", port=port)
  client.request_connect()
  t0 = time.monotonic()
  while time.monotonic() - t0 < 2.0:
    if client.get_telemetry().yam_q is not None:
      break
    time.sleep(0.05)

  telem = client.get_telemetry()
  assert telem.connected and telem.yam_q == [0.0, 0.5, 0.8, -0.2, 0.0, 0.0]
  assert not telem.armed

  client.send_mode("arm", sim_arm_q=[0.0, 0.5, 0.8, -0.2, 0.0, 0.0])
  time.sleep(0.25)
  assert client.get_telemetry().armed

  client.send_cmd([0.0, 0.5, 0.8, -0.2, 0.0, 0.0], [0.0] * 16, [0.0, 0.0, 0.0])
  time.sleep(0.2)
  assert len(rx_cmds) >= 1 and len(rx_cmds[0]["hand_q"]) == 16

  stop.set()
  client.close()
  th.join(timeout=1.0)
  print("[PASS] MacBook <-> Robot-PC TCP bridge loopback & ARM handshake")


if __name__ == "__main__":
  test_ros2_node_syntax()
  test_collision_guard()
  test_scene_compile()
  test_bridge_loopback()
  print("\nALL DIGITAL TWIN & SAFETY CHECKS PASSED!")

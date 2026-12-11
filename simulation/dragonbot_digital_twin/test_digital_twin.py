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
for _p in (str(_DIR), str(_REPO_ROOT)):
  if _p not in sys.path:
    sys.path.insert(0, _p)

from collision_guard import DragonbotCollisionGuard
from manipulation.api import DRAGONBOT_V03_XML, HAND_OPEN_SLIDERS, find_hand_actuator_ids
from quest3_hand import (
    EgoTrajectoryRecorder,
    EgoTrajectoryReplayer,
    Quest3HandReceiver,
    Quest3PoseFilter,
    THUMB_ABD_SLIDER_MAX,
    THUMB_ABD_SLIDER_MIN,
    build_synthetic_quest3_lines,
)
from scene_builder import build_digital_twin_spec
from simulation.dragonbot_grasp_bench.hand_physics import (
    HARDWARE_REGIMES,
    configure_hand_contacts,
    sliders_to_mj_hand_ctrl,
)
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
  g = DragonbotCollisionGuard(xml_path=DRAGONBOT_V03_XML, self_margin_m=0.015, floor_clearance_m=0.025)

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
  configure_hand_contacts(model, HARDWARE_REGIMES["bare_2300"])
  data = mujoco.MjData(model)
  mujoco.mj_forward(model, data)
  assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site") >= 0
  assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "ee_target_marker") >= 0
  assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "target_shoe") >= 0
  assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "drop_shelf") >= 0
  assert model.nq == 34 and model.nu == 18, f"Expected V0.3 + target_shoe nq=34, nu=18, got {model.nq}, {model.nu}"
  hand_act_ids = find_hand_actuator_ids(model)
  assert len(hand_act_ids) == 7

  # Verify all solo-operator workflow presets pass V0.3 CollisionGuard (pickup 5mm margin)
  g_pick = DragonbotCollisionGuard(xml_path=DRAGONBOT_V03_XML, floor_clearance_m=0.020, finger_floor_clearance_m=-0.005)
  for pname, pq in [
      ("pick_bottle", [0.3885, 2.5451, 1.1743, 0.4460, 0.5915, -0.5693]),
      ("pick_lateral", [0.1653, 2.3940, 0.7619, 1.0983, 0.0611, -0.0410]),
      ("pick_forward", [0.4187, 2.5463, 1.3398, -0.0403, 1.0665, 1.4868]),
      ("shoe_approach", [0.08, 2.45, 1.15, 0.20, 0.0, 0.0]),
      ("lift", [0.08, 1.45, 1.25, -0.25, 0.0, 0.0]),
      ("shelf_approach", [0.92, 1.80, 1.28, 0.05, 0.0, 0.0]),
  ]:
    res = g_pick.check_pose(np.array(pq), head_pan_tilt=np.zeros(2))
    assert res.safe, f"Workflow preset {pname} failed CollisionGuard: {res.violation}"

  # Verify V0.3 calibrated Aero Hand closes and reopens cleanly (MCP < 0.15 rad)
  data.ctrl[3:9] = [0.0, 0.80, 1.20, -0.40, 0.0, 0.0]
  data.ctrl[9:11] = [0.0, 0.0]
  data.ctrl[hand_act_ids] = sliders_to_mj_hand_ctrl([0.74, 0.85, 0.90, 0.90, 0.90, 0.90])
  for _ in range(400):
    mujoco.mj_step(model, data)
  mcp_ids = [
      int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)])
      for n in (
          "hand_right_index_mcp_flex",
          "hand_right_middle_mcp_flex",
          "hand_right_ring_mcp_flex",
          "hand_right_pinky_mcp_flex",
      )
  ]
  closed_mcp = [float(data.qpos[i]) for i in mcp_ids]
  assert min(closed_mcp) > 0.9, f"Expected fingers to close, got MCP={closed_mcp}"

  data.ctrl[hand_act_ids] = sliders_to_mj_hand_ctrl(HAND_OPEN_SLIDERS)
  for _ in range(500):
    mujoco.mj_step(model, data)
  open_mcp = [float(data.qpos[i]) for i in mcp_ids]
  assert max(open_mcp) < 0.15, f"Expected MCP joints to reopen <0.15 rad, got {open_mcp}"
  print(
      f"[PASS] DragonBot V0.3 scene compile + Aero Hand close/reopen "
      f"(nq={model.nq}, nu={model.nu}, closed_mcp={[round(v, 2) for v in closed_mcp]}, open_mcp={[round(v, 3) for v in open_mcp]})"
  )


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

  # Stage 2 Hand-Only mode: omitting arm_q must NOT send arm_q over TCP
  rx_cmds.clear()
  client.send_cmd(arm_q=None, hand_q=[0.20] + [0.0] * 15, base_vel=None)
  time.sleep(0.2)
  assert len(rx_cmds) >= 1 and "arm_q" not in rx_cmds[0] and "base_vel" not in rx_cmds[0] and len(rx_cmds[0]["hand_q"]) == 16

  stop.set()
  client.close()
  th.join(timeout=1.0)
  print("[PASS] MacBook <-> Robot-PC TCP bridge loopback, ARM handshake & Hand-Only packet isolation")


def test_quest3_udp_retargeting_and_ego_recording() -> None:
  """Verifies Quest 3 UDP ingest -> Aero Hand retargeting -> Ego JSONL record/replay."""
  import tempfile

  # Reserve an ephemeral UDP port
  probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  probe.bind(("127.0.0.1", 0))
  udp_port = probe.getsockname()[1]
  probe.close()

  rx = Quest3HandReceiver(
      transport_mode="udp",
      host="127.0.0.1",
      port=udp_port,
      target_side="right",
      filter_preset="light",
  )
  rx.start()
  tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

  def _send_pose(**kwargs) -> None:
    lines = build_synthetic_quest3_lines(**kwargs)
    for _ in range(18):
      for ln in lines:
        tx.sendto((ln + "\n").encode("utf-8"), ("127.0.0.1", udp_port))
      time.sleep(0.015)

  try:
    time.sleep(0.15)
    # 1. Open hand
    _send_pose(curl_4=(0.0, 0.0, 0.0, 0.0), thumb_curl=0.0, thumb_opp=0.0)
    st_open = rx.get_state()
    assert st_open.active and st_open.frame_count >= 1, "Expected active Quest 3 stream"
    assert st_open.has_head_pose, "Expected HeadFrame to be parsed"
    assert THUMB_ABD_SLIDER_MIN <= st_open.retargeted_sliders[0] <= THUMB_ABD_SLIDER_MAX
    assert max(st_open.retargeted_sliders[2:]) < 0.15, f"Open fingers too curled: {st_open.retargeted_sliders}"

    # 2. Pinch (index curled, pinky open)
    _send_pose(curl_4=(0.85, 0.10, 0.05, 0.0), thumb_curl=0.75, thumb_opp=0.95)
    st_pinch = rx.get_state()
    assert THUMB_ABD_SLIDER_MIN <= st_pinch.retargeted_sliders[0] <= THUMB_ABD_SLIDER_MAX
    assert st_pinch.retargeted_sliders[2] > 0.55, f"Pinch index not curled: {st_pinch.retargeted_sliders}"
    assert st_pinch.retargeted_sliders[5] < 0.15, f"Pinch pinky should stay open: {st_pinch.retargeted_sliders}"

    # 3. Full grasp
    _send_pose(curl_4=(1.0, 1.0, 1.0, 1.0), thumb_curl=1.0, thumb_opp=1.0)
    st_grasp = rx.get_state()
    assert THUMB_ABD_SLIDER_MIN <= st_grasp.retargeted_sliders[0] <= THUMB_ABD_SLIDER_MAX
    assert min(st_grasp.retargeted_sliders[2:]) > 0.75, f"Grasp fingers not curled: {st_grasp.retargeted_sliders}"
    assert st_grasp.retargeted_sliders[1] > 0.50, f"Grasp thumb not flexed: {st_grasp.retargeted_sliders}"

    # 4. Dual-hand simultaneous stream + Left-hand pinch clutch hysteresis
    for ln in build_synthetic_quest3_lines(side="Left", pinch_finger="index"):
      tx.sendto((ln + "\n").encode("utf-8"), ("127.0.0.1", udp_port))
    time.sleep(0.05)
    for ln in build_synthetic_quest3_lines(side="Left", pinch_finger="index"):
      tx.sendto((ln + "\n").encode("utf-8"), ("127.0.0.1", udp_port))
    time.sleep(0.05)
    st_dual = rx.get_state()
    assert st_dual.left.active and st_dual.right.active, "Both Left & Right hands must stream simultaneously"
    assert st_dual.left.index_pinched, f"Left index pinch clutch not engaged: {st_dual.left.pinch_dist_m}"

    for _ in range(4):
      for ln in build_synthetic_quest3_lines(side="Left", pinch_finger=None):
        tx.sendto((ln + "\n").encode("utf-8"), ("127.0.0.1", udp_port))
      time.sleep(0.02)
    st_rel = rx.get_state()
    assert not st_rel.left.index_pinched, "Left index pinch clutch should release cleanly"

    # 5. Ego JSONL record & replay
    with tempfile.TemporaryDirectory() as tmpdir:
      rec = EgoTrajectoryRecorder(out_dir=tmpdir)
      saved_path = rec.start(tag="test_ego")
      for st in (st_open, st_pinch, st_grasp):
        rec.record_frame(
            q3=st,
            sim_arm_q=[0.0, 0.8, 1.2, -0.4, 0.0, 0.0],
            sim_hand_q16=[0.0] * 16,
            hand_sliders=st.retargeted_sliders,
            ee_pos_base=[0.35, 0.0, 0.45],
            ee_rpy_deg=[0.0, 0.0, 0.0],
            collision_safe=True,
        )
        time.sleep(0.02)
      out = rec.stop()
      assert out == saved_path and rec.frame_count == 3

      rep = EgoTrajectoryReplayer(demos_dir=tmpdir)
      ok, msg = rep.start()
      assert ok, msg
      sample = rep.sample()
      assert sample is not None
      assert sample["schema"] == "dragonbot_ego_v1"
      assert len(sample["fingertips_wrist_local"]) == 5
      assert len(sample["wrist_pose_in_head"]) == 7
      assert len(sample["retargeted_hand_sliders"]) == 6
      rep.stop()
  finally:
    tx.close()
    rx.stop()
  print("[PASS] Quest 3 UDP ingest -> safe V0.3 Aero Hand retargeting -> Ego JSONL record/replay")


def test_quest3_anti_jitter_and_occlusion_guard() -> None:
  """Verifies 1-Euro jitter attenuation, occlusion teleport rejection, and smooth re-acquire."""
  flt = Quest3PoseFilter(preset_name="balanced")
  rng = np.random.default_rng(42)

  # Build a valid anatomically plausible local hand skeleton (palm_len=0.09 m, idx_span=0.17 m)
  good_lm = np.zeros((21, 3), dtype=np.float64)
  good_lm[9] = [0.09, 0.0, 0.0]
  good_lm[8] = [0.17, 0.02, 0.0]
  collapsed_lm = good_lm * 0.05  # 4.5 mm palm -> occluded collapse

  base_pos = np.array([0.40, -0.10, 1.10], dtype=np.float64)
  base_rot = np.eye(3, dtype=np.float64)
  sl_open = [0.105, 0.0, 0.0, 0.0, 0.0, 0.0]

  # 1. Stationary high-frequency jitter (+-6 mm noise at 60 Hz) must be strongly attenuated
  t = 10.0
  raw_errs: list[float] = []
  flt_errs: list[float] = []
  for i in range(60):
    t += 1.0 / 60.0
    noise = rng.normal(0.0, 0.006, size=3)
    raw_p = base_pos + noise
    ok, fp, _, _ = flt.update(
        now=t, raw_pos_flu=raw_p, raw_rot_flu=base_rot, raw_landmarks_local=good_lm, raw_sliders=sl_open
    )
    assert ok
    if i >= 10:
      raw_errs.append(float(np.linalg.norm(raw_p - base_pos)))
      flt_errs.append(float(np.linalg.norm(fp - base_pos)))
  raw_rms = float(np.sqrt(np.mean(np.square(raw_errs))))
  flt_rms = float(np.sqrt(np.mean(np.square(flt_errs))))
  assert flt_rms < raw_rms * 0.45, f"Expected >55% jitter attenuation: raw={raw_rms*1000:.2f}mm, flt={flt_rms*1000:.2f}mm"

  # 2. Single-frame 25 cm occlusion teleport spike -> REJECTED & held cleanly
  t += 1.0 / 60.0
  ok_spike, fp_spike, _, _ = flt.update(
      now=t,
      raw_pos_flu=base_pos + np.array([0.25, 0.0, 0.0]),
      raw_rot_flu=base_rot,
      raw_landmarks_local=good_lm,
      raw_sliders=sl_open,
  )
  assert not ok_spike, "25 cm teleport spike must be rejected!"
  assert flt.track_state == "GLITCH HOLD"
  assert float(np.linalg.norm(fp_spike - base_pos)) < 0.015

  # 3. Collapsed occluded skeleton -> REJECTED
  t += 1.0 / 60.0
  ok_col, _, _, _ = flt.update(
      now=t, raw_pos_flu=base_pos, raw_rot_flu=base_rot, raw_landmarks_local=collapsed_lm, raw_sliders=sl_open
  )
  assert not ok_col, "Collapsed occluded skeleton must be rejected!"
  assert flt.glitches_rejected >= 2

  # 4. Genuine post-occlusion relocation (4 consistent frames 18 cm away) -> smooth REACQUIRING ramp
  new_pos = base_pos + np.array([0.18, 0.0, 0.0])
  accepted_on = -1
  prev_p = fp_spike.copy()
  for k in range(6):
    t += 1.0 / 60.0
    ok_r, fp_r, _, _ = flt.update(
        now=t, raw_pos_flu=new_pos, raw_rot_flu=base_rot, raw_landmarks_local=good_lm, raw_sliders=sl_open
    )
    if ok_r and accepted_on < 0:
      accepted_on = k
      # Must ramp smoothly (never snap 18 cm in one step!)
      step_m = float(np.linalg.norm(fp_r - prev_p))
      assert step_m < 0.03, f"Re-acquire snapped too fast ({step_m*1000:.1f} mm in one frame)"
      assert flt.track_state == "REACQUIRING"
    prev_p = fp_r
  assert accepted_on == 3, f"Expected re-acquire after 4 consistent frames (idx 3), got {accepted_on}"
  print(
      f"[PASS] Anti-jitter 1-Euro (RMS {raw_rms*1000:.2f}->{flt_rms*1000:.2f} mm) "
      f"+ occlusion spike rejection + smooth re-acquire"
  )


def test_real_hand_safety_sanitizer() -> None:
  """Verifies coupled act[1] <= 34 deg, thumb_abd [10.5, 92 deg] & 2-DOF parallel pinch map."""
  import math
  from sim_plugin import pinch_dist_to_parallel_sliders, sanitize_real_hand_q16

  # Extreme/out-of-bounds/NaN inputs must be strictly bounded
  bad = [0.0, 0.85, float("nan"), 3.2] + [-0.5] * 6 + [2.5] * 6
  out = sanitize_real_hand_q16(bad)
  assert len(out) == 16
  assert abs(math.degrees(out[0]) - 10.5) < 1e-3, f"thumb_abd below 10.5 deg: {math.degrees(out[0])}"
  assert abs(math.degrees(out[1]) - 15.0) < 1e-3, f"thumb_cmc_flex above 15 deg: {math.degrees(out[1])}"
  assert out[2] == 0.0 and out[3] <= 1.65 and min(out[4:]) >= 0.0 and max(out[4:]) <= 1.65

  # Upper abduction cap (92 deg) + strict coupled act[1] <= 34 deg invariant (6+ deg clear of ~40 deg stop)
  over_abd = [math.radians(98.0), math.radians(15.0)] + [0.0] * 14
  out2 = sanitize_real_hand_q16(over_abd)
  abd_deg = math.degrees(out2[0])
  cmc_deg = math.degrees(out2[1])
  act1_deg = (2.5 * abd_deg + 12.4931 * cmc_deg) / 9.0
  assert abs(abd_deg - 92.0) < 1e-3, f"thumb_abd above 92 deg: {abd_deg}"
  assert act1_deg <= 34.05, f"coupled act[1] exceeded 34 deg safety cap: {act1_deg:.2f}"

  # Reduced 2-DOF Parallel-Gripper Pinch mapping (92 deg true opposing thumb)
  u0, sl0 = pinch_dist_to_parallel_sliders(0.100, open_ref_m=0.100)
  assert u0 == 0.0 and abs(sl0[0] - 0.92) < 1e-6 and sl0[1] == 0.0 and len(set(sl0[2:])) == 1
  u5, sl5 = pinch_dist_to_parallel_sliders(0.064, open_ref_m=0.100)
  assert 0.40 < u5 < 0.56 and sl5[1] > 0.30 and sl5[2] > 0.40 and len(set(sl5[2:])) == 1
  u1, sl1 = pinch_dist_to_parallel_sliders(0.022, open_ref_m=0.100)
  assert u1 == 1.0 and abs(sl1[0] - 0.92) < 1e-6 and sl1[1] >= 0.95 and min(sl1[2:]) >= 0.88
  print("[PASS] Real Aero Hand safety sanitizer + Reduced 2-DOF Parallel-Gripper Pinch controller")


def test_two_tier_floor_guard_and_mcap() -> None:
  """Verifies Two-Tier Floor Guard (rigid >=20mm vs finger -5mm scoop) and MCAP round-trip."""
  import tempfile
  from mcap.reader import make_reader
  from mcap_recorder import TeleopMcapRecorder

  g_scoop = DragonbotCollisionGuard(
      xml_path=DRAGONBOT_V03_XML,
      self_margin_m=0.015,
      floor_clearance_m=0.020,
      finger_floor_clearance_m=-0.005,
  )
  assert len(g_scoop._finger_geom_ids) > 0
  # Rigid palm must NOT be in finger_geom_ids!
  for gid in g_scoop._finger_geom_ids:
    assert "palm" not in g_scoop._geom_body_names[gid]
  # Deep crash below floor must STILL be blocked
  assert not g_scoop.check_pose(np.array([0.0, 3.55, 2.5, 0.2, 0.0, 0.0])).safe

  # Escape-Only Recovery: starting inside a tight 150mm floor margin must BLOCK descending deeper,
  # yet ALLOW lifting straight UP away from the floor (never trap the operator at the boundary!)
  g_tight = DragonbotCollisionGuard(
      xml_path=DRAGONBOT_V03_XML,
      self_margin_m=0.015,
      floor_clearance_m=0.150,
      finger_floor_clearance_m=0.150,
  )
  q_low = np.array([0.45, 3.05, 1.70, -0.06, 1.06, 1.49])
  assert not g_tight.check_pose(q_low).safe, "Test setup: q_low should violate 150mm floor margin"
  q_up = np.array([0.45, 2.10, 1.25, -0.06, 0.50, 0.50])
  q_esc, res_esc = g_tight.project_safe_target(q_low, q_up)
  assert res_esc.safe and float(np.linalg.norm(q_esc - q_up)) < 1e-3, (
      f"Escape-Only Recovery failed to lift out of floor boundary: {res_esc}"
  )
  q_deeper = np.array([0.45, 3.30, 1.80, -0.06, 1.06, 1.49])
  q_blk, res_blk = g_tight.project_safe_target(q_low, q_deeper)
  assert not res_blk.safe and float(np.linalg.norm(q_blk - q_low)) < 1e-3, (
      f"Escape-Only Recovery must block descending deeper into floor: {res_blk}"
  )

  # MCAP write + read round-trip
  with tempfile.TemporaryDirectory() as tmpdir:
    rec = TeleopMcapRecorder(out_dir=tmpdir)
    out = rec.start(tag="test_teleop", metadata={"mode": "real"})
    for k in range(5):
      rec.record_step(
          armed=True,
          send_arm_real=True,
          send_hand_real=True,
          cmd_arm_q=[0.1, 1.65, 1.35, -0.35, 0.18, 0.0],
          target_arm_q=[0.1, 1.65, 1.35, -0.35, 0.18, 0.0],
          cmd_hand_q16=[0.2] + [0.0] * 15,
          hand_sliders=[0.105, 0.0, 0.0, 0.0, 0.0, 0.0],
          hand_preset="open",
          ee_pos_base=[0.50, 0.0, 0.18],
          ee_rpy_deg=[0.0, 0.0, 0.0],
          ee_quat_wxyz=[1.0, 0.0, 0.0, 0.0],
          real_arm_vel_cap=0.40,
          has_real_arm=True,
          real_arm_q=[0.1, 1.65, 1.35, -0.35, 0.18, 0.0],
          max_arm_err_rad=0.002,
          bridge_latency_ms=4.5,
          has_real_hand=True,
          real_hand_actuations=[10.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
          real_hand_currents_ma=[120.0] * 7,
          real_hand_temps_c=[32.0] * 7,
          hand_latched=False,
          head_pan_tilt_rad=[0.0, 0.0],
          collision_safe=True,
          min_clearance_mm=22.0,
          rigid_floor_mm=20.0,
          finger_floor_mm=-5.0,
          collision_msg="CLEAR",
          teleop_meta={"source": "webxr", "clutch_engaged": True},
      )
    saved = rec.stop()
    assert saved == out and saved.exists() and rec.frame_count == 5
    topics: set[str] = set()
    msg_count = 0
    with saved.open("rb") as fh:
      reader = make_reader(fh)
      for _schema, channel, _msg in reader.iter_messages():
        topics.add(channel.topic)
        msg_count += 1
    assert "/cmd/yam_joint_target" in topics
    assert "/cmd/hand_joint_control" in topics
    assert "/state/yam_joint_states" in topics
    assert "/state/hand_actuator_states" in topics
    assert "/teleop/quest3_multimodal" in topics
    assert "/safety/guard" in topics
    assert msg_count == 5 * 6, f"Expected 30 messages, got {msg_count}"
  print("[PASS] Two-Tier Floor Safety Guard + native MCAP action/proprioception recorder round-trip")


if __name__ == "__main__":
  test_ros2_node_syntax()
  test_collision_guard()
  test_scene_compile()
  test_bridge_loopback()
  test_real_hand_safety_sanitizer()
  test_two_tier_floor_guard_and_mcap()
  test_quest3_udp_retargeting_and_ego_recording()
  test_quest3_anti_jitter_and_occlusion_guard()
  print("\nALL DRAGONBOT V0.3 DIGITAL TWIN, ANTI-JITTER & SAFETY CHECKS PASSED!")

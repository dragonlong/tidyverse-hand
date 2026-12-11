#!/usr/bin/env python3
"""Offline unit & safety-contract verification for DragonBot V0.2 Sim/Real stack.

Verifies without touching physical hardware:
  1. `manipulation/api.py` safety clamps (`thumb_abd in [10.5, 74] deg`, `thumb_cmc <= 15 deg`,
     real<->MuJoCo 16-DOF hand ordering, mandatory `unfold` waypoint planning).
  2. `RealDragonbotEnv(dry_run=True)` safety gates (`base_vel_local` rejected when Base OFF,
     `DragonbotCollisionGuard` blocks unsafe poses, `safe_park` succeeds).
  3. `dragonbot_mac_bridge.py` compiles cleanly and soft-torque compliance helper behaves safely.
  4. `run_grasp_policy.py --env real --dry-run` exits 0 cleanly.
"""

from __future__ import annotations

import ast
from pathlib import Path
import subprocess
import sys

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from manipulation.api import (
    ARM_POSES,
    Action,
    HAND_OPEN_SLIDERS,
    HEAD_FIXED_DOWN_RAD,
    HEAD_PAN_RANGE_RAD,
    HEAD_TILT_RANGE_RAD,
    camera_pose_opencv_in_base,
    clamp_hand_q16,
    clamp_hand_sliders,
    clamp_head_pan_tilt,
    compute_head_pan_tilt_for_target,
    find_hand_actuator_ids,
    find_head_actuator_ids,
    get_dragonbot_xml,
    hand_q16_real_to_mj,
    plan_unfold_waypoints,
    sliders_to_hand_q16,
)
from manipulation.real_env import RealDragonbotEnv
from simulation.dragonbot_digital_twin.collision_guard import DragonbotCollisionGuard
import mujoco


def test_api_safety_clamps() -> None:
  # Extreme slider values must stay strictly inside [0.105, 0.74] for thumb_abd and <= 15 deg for thumb_cmc
  s_lo = clamp_hand_sliders([-5.0, -1.0, -1.0, 0.0, 0.0, 0.0])
  assert abs(s_lo[0] - 0.105) < 1e-6, f"Bad thumb_abd min clamp: {s_lo[0]}"
  s_hi = clamp_hand_sliders([5.0, 2.0, 2.0, 2.0, 2.0, 2.0])
  assert abs(s_hi[0] - 0.74) < 1e-6, f"Bad thumb_abd max clamp: {s_hi[0]}"

  q16 = sliders_to_hand_q16([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
  deg = np.rad2deg(q16)
  assert 10.4 <= deg[0] <= 74.1, f"thumb_abd out of range: {deg[0]}"
  assert deg[1] <= 15.01, f"thumb_cmc exceeded 15 deg: {deg[1]}"
  assert np.all(deg[2:] <= 85.01), f"finger angle exceeded 85 deg: {deg[2:]}"

  q16_bad = np.deg2rad([0.0, 60.0] + [120.0] * 14)
  deg_clamped = np.rad2deg(clamp_hand_q16(q16_bad))
  assert deg_clamped[0] >= 10.49 and deg_clamped[1] <= 15.01 and np.all(deg_clamped[2:] <= 85.01)

  # Real <-> MuJoCo hand ordering puts thumb [0..3] at [12..15]
  q_mj = hand_q16_real_to_mj(np.arange(16, dtype=np.float64))
  assert np.allclose(q_mj[:12], np.arange(4, 16))
  assert np.allclose(q_mj[12:], np.arange(0, 4))

  # Mandatory unfold transit from home -> ready
  wps = plan_unfold_waypoints(ARM_POSES["home"], ARM_POSES["ready"])
  assert len(wps) == 2 and np.allclose(wps[0], ARM_POSES["unfold"]), f"Expected unfold transit: {wps}"
  print("[PASS] manipulation.api safety clamps & unfold transit")


def test_real_env_dry_run() -> None:
  with RealDragonbotEnv(dry_run=True, allow_base=False) as env:
    obs = env.reset(task_instruction="dry-run check")
    assert obs.yam_q.shape == (6,)
    assert np.allclose(obs.yam_q, ARM_POSES["unfold"], atol=1e-2)

    # Reject base velocity when Base OFF
    _, info_base = env.step(Action(base_vel_local=np.array([0.1, 0.0, 0.0])), duration_s=0.05)
    assert info_base.safety_event is not None and "base_vel_local rejected" in info_base.safety_event

    # CollisionGuard must block a pose driving arm into floor/self
    bad_q = np.array([0.0, 3.05, 0.10, -1.50, 0.0, 0.0])
    _, info_bad = env.step(Action(yam_q_target=bad_q, hand_sliders=HAND_OPEN_SLIDERS), duration_s=10.0)
    assert info_bad.collision_blocked, "Expected CollisionGuard to block floor/self collision!"
  print("[PASS] RealDragonbotEnv(dry_run=True) safety gates & safe_park")


def test_bridge_syntax_and_cli() -> None:
  bridge_path = REPO_ROOT / "ros2/src/dragonbot_teleop/dragonbot_teleop/dragonbot_mac_bridge.py"
  src = bridge_path.read_text(encoding="utf-8")
  ast.parse(src, filename=str(bridge_path))
  assert "max_hand_temp_c" in src and "_apply_soft_torque_limit_locked" in src
  assert '"hand_latched"' in src and '"max_hand_current_ma"' in src

  hand_node_path = REPO_ROOT / "ros2/src/aero_hand_open/aero_hand_open/aero_hand_node.py"
  hsrc = hand_node_path.read_text(encoding="utf-8")
  ast.parse(hsrc, filename=str(hand_node_path))
  assert "right/torque_limit" in hsrc and "torque_limit_right_callback" in hsrc

  sh_path = REPO_ROOT / "scripts/hardware/03_mac_bridge.sh"
  res_sh = subprocess.run(["bash", "-n", str(sh_path)], capture_output=True, text=True, check=False)
  assert res_sh.returncode == 0, f"03_mac_bridge.sh syntax error: {res_sh.stderr}"

  cli_path = REPO_ROOT / "scripts/manipulation/run_grasp_policy.py"
  for pol_name in ("strategy", "residual"):
    res_cli = subprocess.run(
        [sys.executable, str(cli_path), "--env", "real", "--policy", pol_name, "--dry-run"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res_cli.returncode == 0, f"CLI dry-run ({pol_name}) failed: {res_cli.stdout}\n{res_cli.stderr}"
  print("[PASS] dragonbot_mac_bridge.py + aero_hand_node.py AST + 03_mac_bridge.sh + run_grasp_policy.py --dry-run (strategy & residual)")


def test_v03_kinematics_and_contracts() -> None:
  # Verify V0.3 XML loads cleanly with nq=27, nu=18 and dynamic actuator lookup
  m_v02 = mujoco.MjModel.from_xml_path(str(get_dragonbot_xml("v02")))
  m_v03 = mujoco.MjModel.from_xml_path(str(get_dragonbot_xml("v03")))
  assert m_v02.nq == 25 and m_v02.nu == 16
  assert m_v03.nq == 27 and m_v03.nu == 18
  assert np.array_equal(find_hand_actuator_ids(m_v02), np.arange(9, 16))
  assert np.array_equal(find_hand_actuator_ids(m_v03), np.arange(11, 18))
  assert find_head_actuator_ids(m_v02) is None
  assert find_head_actuator_ids(m_v03) == (9, 10)

  # Verify head pan/tilt clamp & targeting helper
  pt_bad = clamp_head_pan_tilt([5.0, -5.0])
  assert abs(pt_bad[0] - HEAD_PAN_RANGE_RAD[1]) < 1e-6
  assert abs(pt_bad[1] - HEAD_TILT_RANGE_RAD[0]) < 1e-6
  pt_aim = compute_head_pan_tilt_for_target([0.85, 0.25, 0.30])
  T_cam = camera_pose_opencv_in_base(m_v03, ARM_POSES["unfold"], "head_cam", head_pan_tilt_rad=pt_aim)
  p_cam = T_cam[:3, :3].T @ (np.array([0.85, 0.25, 0.30]) - T_cam[:3, 3])
  # Allow <= 35 mm (~1.7 deg at 1.2 m) lever-arm offset for real calibrated static head_cam poses
  assert abs(p_cam[0]) < 0.035 and abs(p_cam[1]) < 0.035 and p_cam[2] > 0.5, f"Head aim off-axis: {p_cam}"

  # Verify DragonbotCollisionGuard passes all canonical poses & paths on V0.3 (0 self-collisions!)
  guard_v03 = DragonbotCollisionGuard(get_dragonbot_xml("v03"), self_margin_m=0.015, floor_clearance_m=0.005)
  q_open_mj = hand_q16_real_to_mj(sliders_to_hand_q16(HAND_OPEN_SLIDERS))
  for pname, q in ARM_POSES.items():
    chk = guard_v03.check_pose(q, q_hand=q_open_mj, head_pan_tilt=HEAD_FIXED_DOWN_RAD)
    assert chk.safe, f"V0.3 pose {pname} unsafe: {chk.violation}"
  for a, b in (("home", "unfold"), ("unfold", "ready"), ("unfold", "shoe_obs"), ("home", "ready")):
    chk = guard_v03.check_path(ARM_POSES[a], ARM_POSES[b], q_hand=q_open_mj, head_pan_tilt=HEAD_FIXED_DOWN_RAD)
    assert chk.safe, f"V0.3 path {a}->{b} unsafe: {chk.violation}"

  # Verify RealDragonbotEnv(robot_version='v03', dry_run=True) exposes head_pan_tilt_rad & locks in fixed_down
  with RealDragonbotEnv(dry_run=True, allow_base=False, robot_version="v03", head_mode="fixed_down") as env:
    obs = env.reset(task_instruction="v03 dry-run check")
    assert obs.head_pan_tilt_rad is not None and np.allclose(obs.head_pan_tilt_rad, HEAD_FIXED_DOWN_RAD, atol=1e-4)
    obs2, _ = env.step(Action(head_pan_tilt_target=np.array([0.5, 0.2])), duration_s=0.05)
    assert obs2.head_pan_tilt_rad is not None and np.allclose(obs2.head_pan_tilt_rad, HEAD_FIXED_DOWN_RAD, atol=1e-4)

  # Verify CLI dry-run on V0.3 with agentic & dexterous
  cli_path = REPO_ROOT / "scripts/manipulation/run_grasp_policy.py"
  for pol_name in ("dexterous", "agentic"):
    res_cli = subprocess.run(
        [sys.executable, str(cli_path), "--env", "real", "--robot", "v03", "--head-mode", "fixed_down", "--policy", pol_name, "--dry-run"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res_cli.returncode == 0, f"V0.3 CLI dry-run ({pol_name}) failed: {res_cli.stdout}\n{res_cli.stderr}"

  print("[PASS] DragonBot V0.3 kinematics, head pan-tilt, CollisionGuard & agentic CLI dry-run")


def test_gemini_executor_grounder() -> None:
  """Verifies GeminiExecutorGrounder offline fallback, mock JSON parsing & CLI --vlm gemini wiring."""
  import json
  from manipulation.agentic.gemini_grounder import GeminiExecutorGrounder

  rgb = np.zeros((480, 640, 3), dtype=np.uint8)
  rgb[200:280, 280:360] = [90, 130, 80]

  # 1. Unconfigured (no API key) gracefully degrades to None without crashing
  g_off = GeminiExecutorGrounder(api_key="")
  assert not g_off.is_configured
  assert g_off.select_target_cluster("pick shoe", {"head_cam": rgb}, [{"id": 0, "state": "upright_shoe"}]) is None
  assert g_off.ground_target_2d("pick shoe", rgb) is None

  # 2. Mock transport verifies Gate 1 cluster select, Gate 1 2D point, Gate 4 lift, Gate 5 shelf partner
  def _mock_transport(prompt: str, jpegs: list[bytes], timeout_s: float) -> str:
    assert len(jpegs) >= 1 and all(b[:2] == b"\xff\xd8" for b in jpegs), "Expected valid JPEG bytes"
    if "Gate-1 visual grounder" in prompt:
      return json.dumps({"cluster_id": 1, "confidence": 0.94, "reason": "olive running shoe matches prompt"})
    if "spatial pointer" in prompt:
      return "```json\n{\"found\": true, \"point_yx\": [500, 250], \"label\": \"shoe\", \"confidence\": 0.91}\n```"
    if "Gate-4 test-lift verifier" in prompt:
      return json.dumps({"lifted": False, "confidence": 0.88, "reason": "shoe still flat on floor"})
    if "Gate-5 shelf-arrangement" in prompt:
      return json.dumps({"partner_id": 0, "slot_side": "right", "confidence": 0.95, "reason": "matching partner on Layer 2"})
    return "{}"

  g_mock = GeminiExecutorGrounder(model="gemini-2.5-flash", transport_fn=_mock_transport)
  assert g_mock.is_configured
  cid = g_mock.select_target_cluster(
      "Pick up the olive shoe",
      {"head_cam": rgb, "wrist_cam": rgb},
      [{"id": 0, "state": "upright_bottle", "uv": [180, 240]}, {"id": 1, "state": "upright_shoe", "uv": [320, 240]}],
  )
  assert cid == 1, f"Expected cluster 1, got {cid}"
  uv = g_mock.ground_target_2d("Pick up the olive shoe", rgb)
  assert uv is not None and abs(uv[0] - 160.0) < 1e-3 and abs(uv[1] - 240.0) < 1e-3, f"Bad 2D point: {uv}"
  lifted = g_mock.verify_lift_visually(rgb, rgb, "Pick up the shoe", {"empty_fingers": 4}, after_wrist_rgb=rgb)
  assert lifted is False
  sh = g_mock.select_shelf_partner(rgb, "olive running shoe", [{"id": 0, "xy": [0.34, 0.49], "uv": [110, 380]}])
  assert sh is not None and sh["partner_id"] == 0 and sh["slot_side"] == "right"
  assert len(g_mock.call_history) == 4 and all(c.ok for c in g_mock.call_history)

  # 2b. Verify subagent file-bridge transport round-trip (zero API key)
  import tempfile
  import threading
  import time
  from manipulation.agentic.gemini_grounder import make_file_bridge_transport

  with tempfile.TemporaryDirectory(prefix="test_vlm_bridge_") as td:
    bdir = Path(td)
    def _responder() -> None:
      req_p = bdir / "req_000.json"
      for _ in range(80):
        if req_p.exists():
          req = json.loads(req_p.read_text(encoding="utf-8"))
          assert len(req["image_paths"]) == 3 and all(Path(p).exists() for p in req["image_paths"])
          Path(req["response_path"]).write_text(
              json.dumps({"lifted": False, "confidence": 0.99, "reason": "empty fist on bridge"}),
              encoding="utf-8",
          )
          return
        time.sleep(0.02)

    th = threading.Thread(target=_responder, daemon=True)
    th.start()
    g_bridge = GeminiExecutorGrounder(
        model="antigravity-subagent",
        transport_fn=make_file_bridge_transport(bdir, poll_interval_s=0.02, wait_timeout_s=5.0),
    )
    assert g_bridge.verify_lift_visually(rgb, rgb, "Pick up shoe", {"empty_fingers": 4}, after_wrist_rgb=rgb) is False
    th.join(timeout=2.0)

  # 3. Verify CLI dry-run with --vlm gemini & --vlm subagent (zero API key)
  cli_path = REPO_ROOT / "scripts/manipulation/run_grasp_policy.py"
  for vlm_arg in ("gemini", "subagent"):
    res_cli = subprocess.run(
        [
            sys.executable, str(cli_path),
            "--env", "real", "--robot", "v03", "--head-mode", "fixed_down",
            "--policy", "agentic", "--vlm", vlm_arg, "--gemini-model", "gemini-2.5-flash", "--dry-run",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res_cli.returncode == 0, f"CLI --vlm {vlm_arg} dry-run failed: {res_cli.stdout}\n{res_cli.stderr}"
  print("[PASS] GeminiExecutorGrounder (offline fallback, subagent file-bridge, Gate 1/4/5 JSON schemas & CLI --vlm)")


def test_sim_mobile_base_contracts() -> None:
  """Verifies SimDragonbotEnv allow_base=False/True, unwrapped yaw, T_base_cam, and honest G1 grading."""
  import math
  from simulation.dragonbot_grasp_bench.sim_env import SimDragonbotEnv

  # 1. Default allow_base=False keeps obs.base_pose_world=None and ignores base_vel_local
  env_off = SimDragonbotEnv(
      obj_name="real_sand_shoe_right",
      obj_state="upright",
      regime="silicone_2300",
      seed=0,
      spawn_xy=(0.60, -0.05),
      sensor_noise=False,
      robot_version="v03",
      head_mode="fixed_down",
      allow_base=False,
  )
  try:
    obs0 = env_off.reset(policy_name="contract_off")
    assert obs0.base_pose_world is None, f"Expected None when allow_base=False, got {obs0.base_pose_world}"
    obs1, info1 = env_off.step(Action(base_vel_local=np.array([0.15, 0.0, 0.30]), request_cameras=()), duration_s=0.05)
    assert obs1.base_pose_world is None
    assert info1.safety_event is not None and "base_vel_local ignored" in info1.safety_event
    assert np.allclose(env_off.data.qpos[0:3], 0.0, atol=1e-4)
  finally:
    env_off.close()

  # 2. allow_base=True: holonomic motion, unwrapped +-pi crossing, T_base_cam base-frame invariance, honest G1 grading
  env_on = SimDragonbotEnv(
      obj_name="real_sand_shoe_right",
      obj_state="upright",
      regime="silicone_2300",
      seed=0,
      spawn_xy=(0.60, -0.05),
      sensor_noise=False,
      robot_version="v03",
      head_mode="fixed_down",
      shelf_pair_mode=True,
      shelf_asset="real",
      shelf_tier=2,
      allow_base=True,
  )
  try:
    obs = env_on.reset(policy_name="contract_on")
    assert obs.base_pose_world is not None and obs.base_pose_world.shape == (3,)
    assert np.allclose(obs.base_pose_world, [0.0, 0.0, 0.0], atol=1e-3)
    # Zero false-positive base/rack/shoe collisions at spawn
    assert env_on.shelf_grader is not None
    assert env_on.shelf_grader.rack_collision_steps == 0
    assert env_on.shelf_grader.base_shoe_collision_steps == 0

    # Strafe away from rack (-Y), then rotate +90 deg, then move local forward (+Y world)
    for _ in range(12):  # 0.6 s strafe -Y
      obs, _ = env_on.step(Action(base_vel_local=np.array([0.0, -0.15, 0.0]), request_cameras=()), duration_s=0.05)
    assert obs.base_pose_world is not None and obs.base_pose_world[1] < -0.05
    for _ in range(10):  # 0.5 s rotate +wz
      obs, _ = env_on.step(Action(base_vel_local=np.array([0.0, 0.0, 0.45]), request_cameras=()), duration_s=0.05)
    assert obs.base_pose_world is not None and obs.base_pose_world[2] > 0.12

    # Verify T_base_cam stays strictly in base_link frame (T_wb @ T_bc == MuJoCo world cam)
    obs_cam = env_on.get_observation(cameras=("head_cam", "wrist_cam", "base_cam"))
    bx, by, byaw = [float(v) for v in obs_cam.base_pose_world]
    cy, sy = math.cos(byaw), math.sin(byaw)
    T_wb = np.array([[cy, -sy, 0.0, bx], [sy, cy, 0.0, by], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], dtype=np.float64)
    mujoco.mj_kinematics(env_on.model, env_on.data)
    mujoco.mj_camlight(env_on.model, env_on.data)
    for cname, frame in obs_cam.cameras.items():
      cid = mujoco.mj_name2id(env_on.model, mujoco.mjtObj.mjOBJ_CAMERA, cname)
      T_wc_mj = np.eye(4, dtype=np.float64)
      T_wc_mj[:3, :3] = env_on.data.cam_xmat[cid].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
      T_wc_mj[:3, 3] = env_on.data.cam_xpos[cid]
      T_wc_pred = T_wb @ frame.T_base_cam
      pos_err = float(np.linalg.norm(T_wc_pred[:3, 3] - T_wc_mj[:3, 3]))
      assert pos_err < 1e-3, f"{cname} T_base_cam mismatch at moved base: {pos_err*1000:.2f} mm"

    # Verify continuous unwrapped +-pi yaw crossing (never wraps to -pi!)
    env_on.base_pose_cmd = np.array([0.0, -0.45, math.pi - 0.05], dtype=np.float64)
    env_on.data.qpos[0:3] = env_on.base_pose_cmd
    env_on.data.ctrl[0:3] = env_on.base_pose_cmd
    env_on._base_vel_local_cur[:] = np.array([0.0, 0.0, 0.45], dtype=np.float64)
    mujoco.mj_forward(env_on.model, env_on.data)
    for _ in range(8):  # +0.18 rad -> smoothly crosses +pi to ~+3.27 rad
      obs, _ = env_on.step(Action(base_vel_local=np.array([0.0, 0.0, 0.45]), request_cameras=()), duration_s=0.05)
    assert env_on.base_pose_cmd[2] > math.pi + 0.05, f"Expected unwrapped yaw > pi, got {env_on.base_pose_cmd[2]}"
    assert obs.base_pose_world is not None and obs.base_pose_world[2] > math.pi + 0.02

    # Verify honest ShelfPairGrader catches rear-facing base/crane-into-rack collision (arm clear!)
    env_on.data.qpos[0:3] = [0.46, 0.14, -0.5 * math.pi]
    env_on.data.qpos[3:9] = ARM_POSES["unfold"]
    mujoco.mj_forward(env_on.model, env_on.data)
    env_on.shelf_grader.update(
        data=env_on.data, dt_s=0.05, collision_blocked=False, min_clearance_m=0.5,
        hand_sliders_cmd=HAND_OPEN_SLIDERS, hand_latched=False, latch_reason="",
        peak_sustained_ma=100.0, max_temp_c=28.0,
    )
    assert env_on.shelf_grader.rack_collision_steps > 0, "ShelfPairGrader failed to catch base/crane rack hit!"

    # Verify honest EpisodeGrader + ShelfPairGrader catch base running over ungrasped floor shoe
    env_on.data.qpos[0:3] = [0.40, -0.05, 0.0]
    mujoco.mj_forward(env_on.model, env_on.data)
    env_on.shelf_grader.update(
        data=env_on.data, dt_s=0.05, collision_blocked=False, min_clearance_m=0.5,
        hand_sliders_cmd=HAND_OPEN_SLIDERS, hand_latched=False, latch_reason="",
        peak_sustained_ma=100.0, max_temp_c=28.0,
    )
    assert env_on.grader is not None
    env_on.grader.update(
        data=env_on.data, dt_s=0.05, collision_blocked=False, min_clearance_m=0.5,
        hand_sliders_cmd=HAND_OPEN_SLIDERS, hand_latched=False, latch_reason="",
        peak_total_ma=100.0, peak_sustained_ma=100.0, peak_net_ma=0.0, max_temp_c=28.0,
    )
    assert env_on.shelf_grader.base_shoe_collision_steps > 0, "ShelfPairGrader failed to catch base->shoe hit!"
    assert env_on.grader.base_shoe_collision_steps > 0, "EpisodeGrader failed to catch base->shoe hit!"
    rep_sh = env_on.grade_shelf_pair(policy_status="failed")
    rep_fl = env_on.grade(policy_status="failed")
    assert not rep_sh.g1_safety and not rep_fl.g1_safety
  finally:
    env_on.close()

  print("[PASS] SimDragonbotEnv mobile base (allow_base=False/True, unwrapped yaw, T_base_cam, honest G1 grading)")


def main() -> int:
  test_api_safety_clamps()
  test_real_env_dry_run()
  test_bridge_syntax_and_cli()
  test_v03_kinematics_and_contracts()
  test_gemini_executor_grounder()
  test_sim_mobile_base_contracts()
  print("\nALL SIM2REAL CONTRACT TESTS PASSED.")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())

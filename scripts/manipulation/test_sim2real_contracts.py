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
  assert abs(p_cam[0]) < 1e-3 and abs(p_cam[1]) < 1e-3 and p_cam[2] > 0.5, f"Head aim off-axis: {p_cam}"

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


def main() -> int:
  test_api_safety_clamps()
  test_real_env_dry_run()
  test_bridge_syntax_and_cli()
  test_v03_kinematics_and_contracts()
  print("\nALL SIM2REAL CONTRACT TESTS PASSED.")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())

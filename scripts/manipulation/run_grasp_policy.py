#!/usr/bin/env python3
"""Unified One-Line Runner for DragonBot V0.2 Grasp Policies (Sim & Real).

Runs any `GraspPolicy` (`strategy` or `residual`) identically in MuJoCo
(`SimDragonbotEnv`) or on physical DragonBot (`RealDragonbotEnv` over `:18765` + `:18775`)
with Base OFF, `DragonbotCollisionGuard`, mandatory `unfold` transit, rate-limiting,
`thumb_cmc_flex <= 15 deg`, and drop-proof `safe_park()` enforced in both.

Examples:
  # 1. Verify in close-to-real MuJoCo benchmark with multi-view MP4 video:
  python scripts/manipulation/run_grasp_policy.py \
      --env sim --policy strategy --regime silicone_2300 \
      --object bottle_520g --state upright --seed 0 --video logs/grasp_bench/demo.mp4

  # 2. Offline dry-run safety verification of RealDragonbotEnv (no hardware needed):
  python scripts/manipulation/run_grasp_policy.py --env real --policy strategy --dry-run

  # 3. Deploy winning policy onto physical DragonBot (Base OFF, SSH tunnels active):
  python scripts/manipulation/run_grasp_policy.py --env real --policy residual --max-vel 0.18
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from manipulation.api import GraspPolicy
from manipulation.policies.strategy_policy import StrategyGraspPolicy


def _build_policy(
    policy_name: str,
    weights_path: Path | None = None,
    robot_version: str = "v02",
    head_mode: str = "active",
    log_dir: Path | None = None,
    vlm_backend: str = "none",
    gemini_model: str = "gemini-2.5-flash",
    vlm_bridge_dir: Path | None = None,
) -> GraspPolicy:
  if policy_name == "strategy":
    return StrategyGraspPolicy(robot_version=robot_version)
  if policy_name == "residual":
    from manipulation.policies.residual_policy import ResidualGraspPolicy

    return ResidualGraspPolicy(weights_path=weights_path)
  if policy_name in ("dexterous", "dexterous_code"):
    from manipulation.policies.dexterous_shoe_policy import DexterousShoePolicy

    pol = DexterousShoePolicy(use_learned_scorer=False)
    if robot_version != pol._robot_version:
      pol._init_robot_kinematics(robot_version)
    return pol
  if policy_name == "dexterous_learned":
    from manipulation.policies.dexterous_shoe_policy import DexterousShoePolicy

    pol = DexterousShoePolicy(use_learned_scorer=True, scorer_path=weights_path)
    if robot_version != pol._robot_version:
      pol._init_robot_kinematics(robot_version)
    return pol
  if policy_name == "agentic":
    from manipulation.agentic.orchestrator import AgenticGraspPolicy

    vlm = None
    if vlm_backend == "gemini":
      from manipulation.agentic.gemini_grounder import GeminiExecutorGrounder

      vlm = GeminiExecutorGrounder(model=gemini_model)
      if not vlm.is_configured:
        print("[WARN] --vlm gemini requested but GEMINI_API_KEY/GOOGLE_API_KEY is unset; falling back to deterministic RGB-D.")
    elif vlm_backend == "antigravity":
      from manipulation.agentic.gemini_grounder import (
          GeminiExecutorGrounder,
          make_antigravity_sdk_transport,
      )

      vlm = GeminiExecutorGrounder(
          model="antigravity-sdk",
          transport_fn=make_antigravity_sdk_transport(),
      )
    elif vlm_backend == "subagent":
      from manipulation.agentic.gemini_grounder import (
          GeminiExecutorGrounder,
          make_file_bridge_transport,
      )

      bdir = vlm_bridge_dir or (log_dir / "vlm_bridge" if log_dir else Path("logs/agentic/vlm_bridge"))
      vlm = GeminiExecutorGrounder(
          model="antigravity-subagent",
          transport_fn=make_file_bridge_transport(bdir),
      )

    return AgenticGraspPolicy(
        robot_version=robot_version,
        head_mode=head_mode,
        log_dir=log_dir,
        save_snapshots=(log_dir is not None),
        vlm_grounder=vlm,
    )
  raise ValueError(
      f"Unknown policy: {policy_name!r} "
      "(expected 'strategy', 'residual', 'dexterous', 'dexterous_learned', or 'agentic')"
  )


def _run_sim(args: argparse.Namespace, policy: GraspPolicy) -> int:
  from simulation.dragonbot_grasp_bench.cad_shoes import build_all_cad_shoes
  from simulation.dragonbot_grasp_bench.runner import run_episode

  if str(args.object).startswith("cad_"):
    build_all_cad_shoes(force=False)

  vid_path = Path(args.video) if args.video else None
  if args.shelf_pair:
    from simulation.dragonbot_grasp_bench.sim_env import SimDragonbotEnv

    env = SimDragonbotEnv(
        obj_name=args.object,
        obj_state=args.state,
        regime=args.regime,
        seed=args.seed,
        max_yam_vel=args.max_vel,
        robot_version=args.robot,
        head_mode=args.head_mode,
        shelf_pair_mode=True,
        shelf_asset=args.shelf_asset,
        shelf_tier=args.shelf_tier,
        allow_base=args.allow_base,
        record_video_path=vid_path,
    )
    try:
      obs = env.reset(policy_name=policy.name)
      env_info = {
          "regime": args.regime,
          "i_latch_ma": env.regime.i_latch_ma,
          "allow_torque_limit": env.regime.allow_torque_limit,
          "max_yam_vel": env.max_yam_vel,
          "robot_version": args.robot,
          "head_mode": args.head_mode,
          "allow_base": env.allow_base,
          "max_base_lin_vel": env.max_base_lin_vel,
          "max_base_ang_vel": env.max_base_ang_vel,
          "task_mode": "shelf_pair",
          "shelf_asset": env.shelf_asset,
          "shelf_tier": env.shelf_tier,
      }
      policy.reset(obs.task_instruction, env_info)
      status = "running"
      default_shelf_t = 160.0 if args.allow_base else 80.0
      n_steps = int(round(max(args.max_time, default_shelf_t) / 0.05))
      for _ in range(n_steps):
        action, status = policy.act(obs)
        obs, _ = env.step(action, duration_s=0.05)
        if status in ("succeeded", "failed") or obs.hand_latched:
          break
      rep_sh = env.grade_shelf_pair(policy_status=status)
      if vid_path is not None:
        env.save_video(vid_path)
    finally:
      env.close()
    print(json.dumps(rep_sh.to_dict(), indent=2))
    status_str = "PASS" if rep_sh.overall_pass else "FAIL"
    print(
        f"\n[SIM SHELF-PAIR {status_str}] {args.robot}/{args.head_mode} | {args.regime} | {args.object}:{args.state} (seed={args.seed}) "
        f"| shelf={env.shelf_asset}:L{env.shelf_tier} | policy={policy.name} | G1={int(rep_sh.g1_safety)} G2={int(rep_sh.g2_clean_approach)} "
        f"G3={int(rep_sh.g3_grasp_lift)} G4_shelf={int(rep_sh.g4_shelf_pair_align)} G5={int(rep_sh.g5_electrical)} "
        f"| rack_hits={rep_sh.rack_collision_steps} | z={rep_sh.final_lowest_z_m*100:.1f}cm dx={rep_sh.pair_lateral_dx_cm:.1f}cm dy={rep_sh.pair_depth_dy_cm:.1f}cm "
        f"yaw={rep_sh.pair_yaw_err_deg:.1f}deg"
    )
    if vid_path is not None:
      print(f"Video saved: {vid_path}")
    return 0 if rep_sh.overall_pass else 1

  rep = run_episode(
      policy=policy,
      obj_name=args.object,
      obj_state=args.state,
      regime=args.regime,
      seed=args.seed,
      max_time_s=args.max_time,
      record_video_path=vid_path,
      max_yam_vel=args.max_vel,
      robot_version=args.robot,
      head_mode=args.head_mode,
      allow_base=args.allow_base,
  )
  print(json.dumps(rep.to_dict(), indent=2))
  status_str = "PASS" if rep.overall_pass else "FAIL"
  print(
      f"\n[SIM {status_str}] {args.robot}/{args.head_mode} | {args.regime} | {args.object}:{args.state} (seed={args.seed}) "
      f"| policy={policy.name} | G1={int(rep.g1_safety)} G2={int(rep.g2_clean_approach)} "
      f"G3={int(rep.g3_stable_lift)} G4={int(rep.g4_place_retreat)} G5={int(rep.g5_electrical)} "
      f"| maxZ={rep.max_lowest_z_m*100:.1f}cm | I_sust={rep.peak_sustained_ma:.0f}mA"
  )
  if hasattr(policy, "get_run_summary"):
    summ = policy.get_run_summary()
    print(
        f"[AGENTIC] events={summ['total_gate_events']} nudges={summ['g2_micro_nudges']} "
        f"g4_retries={summ['g4_lift_retries']} total_tokens={summ['total_tokens_est']} "
        f"max_gate_tokens={summ['max_gate_tokens']}"
    )
  if vid_path is not None:
    print(f"Video saved: {vid_path}")
  return 0 if rep.overall_pass else 1


def _run_real(args: argparse.Namespace, policy: GraspPolicy) -> int:
  from manipulation.real_env import RealDragonbotEnv

  print("=== DragonBot V0.2 Real-Hardware Policy Runner ===")
  print(f"  Policy      : {policy.name}")
  print(f"  Bridge TCP  : {args.bridge_host}:{args.bridge_port}")
  print(f"  Camera HTTP : {args.camera_host}:{args.camera_port}")
  print(f"  Max YAM vel : {min(args.max_vel, 0.22):.2f} rad/s | Base: OFF (stationary)")
  print(f"  Dry run     : {args.dry_run}")

  recorder = None
  status = "running"
  t0 = time.monotonic()

  with RealDragonbotEnv(
      bridge_host=args.bridge_host,
      bridge_port=args.bridge_port,
      camera_host=args.camera_host,
      camera_port=args.camera_port,
      max_yam_vel=args.max_vel,
      allow_base=False,
      dry_run=args.dry_run,
      robot_version=args.robot,
      head_mode=args.head_mode,
  ) as env:
    obs = env.reset(task_instruction=args.task)
    env_info = env.get_env_info()
    print(f"  Bridge mode : {env_info}")
    policy.reset(args.task, env_info)

    if args.record and args.log_dir is not None:
      from manipulation.agentic.autoresearch_recorder import RealTrialRecorder

      recorder = RealTrialRecorder(
          out_dir=args.log_dir,
          model=env.model,
          empty_model=env.empty_model,
          camera_host=args.camera_host,
          camera_port=args.camera_port,
          record_fps=args.record_fps,
          enable_cam_thread=(not args.dry_run),
          local_side_cam_device=args.local_side_cam or None,
      )
      recorder.start()
      print(f"  Auto-Rec    : ON ({recorder.cams} @ {recorder.record_fps:.1f} fps -> {args.log_dir})")

    if args.dry_run:
      # Execute one guarded step cycle to verify API contract & safety gates offline
      action, status = policy.act(obs)
      obs2, info2 = env.step(action, duration_s=0.05)
      if recorder is not None:
        st_name = str(getattr(policy, "_stage", policy.name))
        sk_obj = getattr(policy, "_skill", None)
        sk_name = str(getattr(sk_obj, "skill_name", "step")) if sk_obj is not None else "step"
        recorder.record_tick(obs2, action, info2, stage=st_name, skill=sk_name)
      print(
          f"[REAL DRY-RUN OK] status={status} collision_blocked={info2.collision_blocked} "
          f"min_clear={info2.min_clearance_m*1000:.1f}mm yam_q={obs2.yam_q.round(3).tolist()}"
      )
      return 0

    t0 = time.monotonic()
    dt = 0.05
    while (time.monotonic() - t0) < args.max_time:
      action, status = policy.act(obs)
      obs, info = env.step(action, duration_s=dt)
      if recorder is not None:
        st_name = str(getattr(policy, "_stage", policy.name))
        sk_obj = getattr(policy, "_skill", None)
        sk_name = str(getattr(sk_obj, "skill_name", "step")) if sk_obj is not None else "step"
        recorder.record_tick(obs, action, info, stage=st_name, skill=sk_name)
      if info.collision_blocked:
        print(f"[SAFETY] CollisionGuard blocked step: {info.safety_event}")
      if obs.hand_latched:
        print("[SAFETY] Aero Hand overcurrent/overtemp latch tripped -> aborting & parking.")
        status = "failed"
        break
      if status in ("succeeded", "failed"):
        break

    print(f"[REAL DONE] policy={policy.name} status={status} elapsed={time.monotonic()-t0:.1f}s")

  # Strictly AFTER env.safe_park() & env.close(): render MP4, keyframes contact sheet, and telemetry plot!
  if recorder is not None:
    arts = recorder.finalize(status=status)
    print(f"[AUTO-REC SAVED] {json.dumps(arts)}")

  return 0 if status == "succeeded" else 1


def main() -> int:
  p = argparse.ArgumentParser(description="Run a DragonBot V0.2 / V0.3 GraspPolicy in Sim or Real.")
  p.add_argument("--env", choices=["sim", "real"], default="sim")
  p.add_argument("--robot", choices=["v02", "v03"], default="v02")
  p.add_argument("--head-mode", choices=["active", "fixed_down"], default="active")
  p.add_argument(
      "--policy",
      choices=["strategy", "residual", "dexterous", "dexterous_code", "dexterous_learned", "agentic"],
      default="dexterous",
  )
  p.add_argument("--log-dir", type=Path, default=None, help="Optional gate log & snapshot output dir for agentic policy")
  p.add_argument(
      "--vlm",
      choices=["none", "gemini", "antigravity", "subagent"],
      default="none",
      help="Optional VLM multimodal grounder backend (subagent=Antigravity file bridge, antigravity=google-antigravity SDK, gemini=API key)",
  )
  p.add_argument("--vlm-bridge-dir", type=Path, default=None, help="Bridge directory for --vlm subagent")
  p.add_argument("--gemini-model", type=str, default="gemini-2.5-flash", help="Gemini model ID (e.g. gemini-2.5-flash or gemini-robotics-er-1.5-preview)")
  p.add_argument("--shelf-pair", action="store_true", help="Run floor-to-multi-layer-shelf shoe-pair arrangement subtask")
  p.add_argument("--shelf-asset", choices=["auto", "synthetic", "real"], default="auto", help="Shelf asset: auto (real for real_* shoes), synthetic, or real (shoe_shelf_mujoco)")
  p.add_argument("--shelf-tier", type=int, default=2, choices=[1, 2, 3, 4], help="Target shelf tier (default 2 = Layer 2)")
  p.add_argument("--allow-base", action="store_true", help="Enable holonomic TidyBot2 mobile base in sim (default OFF)")
  p.add_argument("--weights", type=Path, default=None, help="Optional residual policy weights (.npz)")
  p.add_argument("--regime", choices=["bare_1500", "bare_2300", "silicone_1500", "silicone_2300"], default="silicone_2300")
  p.add_argument("--object", default="bottle_520g")
  p.add_argument("--state", default="upright")
  p.add_argument("--seed", type=int, default=0)
  p.add_argument("--video", type=str, default=None)
  p.add_argument("--max-vel", type=float, default=0.20, help="Max YAM joint velocity rad/s (<=0.22)")
  p.add_argument("--max-time", type=float, default=45.0)
  p.add_argument("--task", type=str, default="Pick up the object on the floor, hold 3.5 s, and place it back gently.")
  p.add_argument("--bridge-host", type=str, default="127.0.0.1")
  p.add_argument("--bridge-port", type=int, default=18765)
  p.add_argument("--camera-host", type=str, default="127.0.0.1")
  p.add_argument("--camera-port", type=int, default=18775)
  p.add_argument("--dry-run", action="store_true", help="Offline RealDragonbotEnv safety dry-run")
  p.add_argument("--record", action="store_true", help="Record 20 Hz trajectory + 3-cam rollout MP4 + keyframes sheet + telemetry plot into --log-dir (encoded strictly after safe_park)")
  p.add_argument("--record-fps", type=float, default=4.0, help="Background RGB recording FPS for --record (default 4.0)")
  p.add_argument("--local-side-cam", type=str, default="", help="Optional macOS AVFoundation USB camera name (e.g. 'Logitech Webcam C930e') recorded locally as side_cam_left with --record")
  args = p.parse_args()

  policy = _build_policy(
      args.policy,
      weights_path=args.weights,
      robot_version=args.robot,
      head_mode=args.head_mode,
      log_dir=args.log_dir,
      vlm_backend=args.vlm,
      gemini_model=args.gemini_model,
      vlm_bridge_dir=args.vlm_bridge_dir,
  )
  if args.env == "sim":
    return _run_sim(args, policy)
  return _run_real(args, policy)


if __name__ == "__main__":
  raise SystemExit(main())

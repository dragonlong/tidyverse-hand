#!/usr/bin/env python3
"""Reusable Real2Sim Manipulation Benchmark Suite for Calibrated DragonBot V0.3.

Evaluates DragonBot V0.3 (`simulation/dragonbot/dragonbot_v03.xml`, Base OFF,
`head_mode="fixed_down"` by default, strict `DragonbotCollisionGuard`, zero oracle poses)
on the user's actual photo-reconstructed real2sim 3D MuJoCo assets:
  - `real_sand_shoe` (`sand_shoes`, Sand Under Armour trainer, 266 x 111.6 x 86 mm, 310 g)
  - `real_olive_shoe` (`shoe_assets`, Olive ASICS runner, 300 x 112.8 x 90 mm, 300 g)
  - `shoe_shelf_mujoco` (real 4-tier fabric/steel shoe rack, Layer 2 z=0.3595 m, 17.0 cm headroom)

Two benchmark suites:
  1. `floor`: Floor pick -> 3.5 s hold -> gentle place -> retreat across both real shoes,
              states (`upright`, `on_side_left`, `on_side_right`, `upside_down`), and regimes.
  2. `shelf`: Floor pick -> lift -> localize Layer-2 opposite-foot partner on the real 4-tier rack
              -> collision-free Layer-2 bay insertion & pair alignment -> retreat to `unfold`.
              Strictly grades real MuJoCo robot-to-rack contacts (Tier 3/posts/deck) in G1!

Examples:
  # Run full Real2Sim benchmark (floor upright + all-states + real 4-tier shelf Layer-2 pair):
  python scripts/manipulation/run_real2sim_benchmark.py --suite all --workers 6 --tag baseline

  # Run quick Layer-2 real-shelf iteration loop (20 episodes):
  python scripts/manipulation/run_real2sim_benchmark.py --suite shelf --shelf-seeds 3 --workers 6 --tag iter1
"""

from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing as mp
from pathlib import Path
import sys
import time
from typing import Any, Optional

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from manipulation.agentic.orchestrator import AgenticGraspPolicy
from manipulation.policies.dexterous_shoe_policy import DexterousShoePolicy
from simulation.dragonbot_grasp_bench.runner import run_episode
from simulation.dragonbot_grasp_bench.sim_env import SimDragonbotEnv


def _make_policy(kind: str, head_mode: str = "fixed_down", log_dir: Optional[Path] = None):
  if kind == "dexterous":
    pol = DexterousShoePolicy(use_learned_scorer=False)
    pol._init_robot_kinematics("v03")
    return pol
  if kind == "agentic":
    return AgenticGraspPolicy(
        robot_version="v03",
        head_mode=head_mode,
        log_dir=log_dir,
        save_snapshots=(log_dir is not None),
        name=f"agentic_{head_mode}",
    )
  raise ValueError(f"Unsupported policy kind: {kind}")


def _run_floor_worker(task: dict[str, Any]) -> dict[str, Any]:
  pol_kind = str(task["policy_kind"])
  head_mode = str(task["head_mode"])
  allow_base = bool(task.get("allow_base", False))
  vid_path = Path(task["video"]) if task.get("video") else None
  log_dir = Path(task["log_dir"]) if task.get("log_dir") else None
  pol = _make_policy(pol_kind, head_mode=head_mode, log_dir=log_dir)

  extra_env_kw: dict[str, Any] = {}
  if task.get("initial_base_pose") is not None:
    extra_env_kw["initial_base_pose"] = tuple(task["initial_base_pose"])

  rep = run_episode(
      policy=pol,
      obj_name=task["obj_name"],
      obj_state=task["obj_state"],
      regime=task["regime"],
      seed=int(task["seed"]),
      max_time_s=float(task.get("max_time_s", 45.0)),
      record_video_path=vid_path,
      spawn_xy=tuple(task["spawn_xy"]) if task.get("spawn_xy") is not None else None,
      spawn_yaw_rad=task.get("spawn_yaw_rad"),
      robot_version="v03",
      head_mode=head_mode,
      allow_base=allow_base,
      env_kwargs=extra_env_kw or None,
  )
  out = rep.to_dict()
  out["suite"] = "floor"
  out["shoe_type"] = "sand" if "sand" in task["obj_name"] else "olive"
  out["policy_kind"] = pol_kind
  out["head_mode"] = head_mode
  out["allow_base"] = allow_base
  if hasattr(pol, "get_run_summary"):
    s = pol.get_run_summary()
    out["strategy"] = s.get("strategy", "")
    out["agentic_metrics"] = {
        "g2_micro_nudges": s["g2_micro_nudges"],
        "g3_bump_retries": s["g3_bump_retries"],
        "g4_lift_retries": s["g4_lift_retries"],
        "total_tokens_est": s["total_tokens_est"],
        "max_gate_tokens": s["max_gate_tokens"],
        "total_gate_events": s["total_gate_events"],
    }
  return out


def _run_shelf_worker(task: dict[str, Any]) -> dict[str, Any]:
  pol_kind = str(task["policy_kind"])
  head_mode = str(task["head_mode"])
  allow_base = bool(task.get("allow_base", False))
  vid_path = Path(task["video"]) if task.get("video") else None
  log_dir = Path(task["log_dir"]) if task.get("log_dir") else None
  pol = _make_policy(pol_kind, head_mode=head_mode, log_dir=log_dir)

  env = SimDragonbotEnv(
      obj_name=task["obj_name"],
      obj_state=task.get("obj_state", "upright"),
      regime=task["regime"],
      seed=int(task["seed"]),
      spawn_xy=tuple(task["spawn_xy"]) if task.get("spawn_xy") is not None else None,
      spawn_yaw_rad=task.get("spawn_yaw_rad"),
      robot_version="v03",
      head_mode=head_mode,
      shelf_pair_mode=True,
      shelf_asset="real",
      shelf_tier=int(task.get("shelf_tier", 2)),
      rack_pos=tuple(task["rack_pos"]) if task.get("rack_pos") is not None else None,
      allow_base=allow_base,
      initial_base_pose=tuple(task["initial_base_pose"]) if task.get("initial_base_pose") is not None else None,
      record_video_path=vid_path,
  )
  try:
    obs = env.reset(policy_name=pol.name)
    pol.reset(
        obs.task_instruction,
        {
            "regime": task["regime"],
            "i_latch_ma": env.regime.i_latch_ma,
            "allow_torque_limit": env.regime.allow_torque_limit,
            "max_yam_vel": env.max_yam_vel,
            "robot_version": "v03",
            "head_mode": head_mode,
            "allow_base": env.allow_base,
            "max_base_lin_vel": env.max_base_lin_vel,
            "max_base_ang_vel": env.max_base_ang_vel,
            "task_mode": "shelf_pair",
            "shelf_asset": "real",
            "shelf_tier": int(task.get("shelf_tier", 2)),
        },
    )
    status = "running"
    default_shelf_t = 120.0 if allow_base else 75.0
    n_steps = int(round(float(task.get("max_time_s", default_shelf_t)) / 0.05))
    for _ in range(n_steps):
      act, status = pol.act(obs)
      obs, _ = env.step(act, duration_s=0.05)
      if status in ("succeeded", "failed") or obs.hand_latched:
        break
    rep = env.grade_shelf_pair(policy_status=status)
    if vid_path is not None:
      env.save_video(vid_path)
  finally:
    env.close()

  out = rep.to_dict()
  out["suite"] = "shelf_real"
  out["shoe_type"] = "sand" if "sand" in task["obj_name"] else "olive"
  out["policy_kind"] = pol_kind
  out["head_mode"] = head_mode
  out["allow_base"] = allow_base
  if hasattr(pol, "get_run_summary"):
    s = pol.get_run_summary()
    out["strategy"] = s.get("strategy", "")
    out["agentic_metrics"] = {
        "g2_micro_nudges": s["g2_micro_nudges"],
        "g3_bump_retries": s["g3_bump_retries"],
        "g4_lift_retries": s["g4_lift_retries"],
        "total_tokens_est": s["total_tokens_est"],
        "max_gate_tokens": s["max_gate_tokens"],
        "total_gate_events": s["total_gate_events"],
    }
  return out


def _build_floor_tasks(
    policy_kind: str,
    head_mode: str,
    regimes: list[str],
    states: list[str],
    seeds: list[int],
    out_dir: Path,
    record_videos: bool = True,
    allow_base: bool = False,
    max_time_s: float = 45.0,
) -> list[dict[str, Any]]:
  tasks: list[dict[str, Any]] = []
  for reg in regimes:
    for obj in ("real_sand_shoe", "real_olive_shoe"):
      for st in states:
        for sd in seeds:
          rec = record_videos and (sd == seeds[0] and reg == regimes[-1] and st == "upright")
          vid = str(out_dir / "videos" / f"floor_{obj}_{st}_{reg}_s{sd}.mp4") if rec else None
          ldir = str(out_dir / f"floor_{obj}_{st}_{reg}_s{sd}") if rec else None
          tasks.append({
              "policy_kind": policy_kind,
              "head_mode": head_mode,
              "allow_base": allow_base,
              "obj_name": obj,
              "obj_state": st,
              "regime": reg,
              "seed": sd,
              "max_time_s": max_time_s,
              "video": vid,
              "log_dir": ldir,
          })
  return tasks


def _build_shelf_tasks(
    policy_kind: str,
    head_mode: str,
    regimes: list[str],
    seeds: list[int],
    out_dir: Path,
    record_videos: bool = True,
    allow_base: bool = False,
    max_time_s: float = 75.0,
) -> list[dict[str, Any]]:
  """Real 4-tier shoe-rack Layer-2 pair alignment tasks across both real shoe pairs (L/R)."""
  # Varied sweet-spot floor positions & orientations (strictly non-oracle; sampled deterministically per seed)
  shoe_variants = (
      "real_sand_shoe_right",
      "real_sand_shoe_left",
      "real_olive_shoe_right",
      "real_olive_shoe_left",
  )
  spawn_presets = [
      (0.60, -0.05),
      (0.58, -0.02),
      (0.62, -0.08),
      (0.57, 0.02),
      (0.63, -0.04),
  ]
  tasks: list[dict[str, Any]] = []
  for reg in regimes:
    for obj in shoe_variants:
      for sd in seeds:
        sxy = spawn_presets[sd % len(spawn_presets)]
        rec = record_videos and (sd == seeds[0] and obj in ("real_sand_shoe_right", "real_olive_shoe_right"))
        vid = str(out_dir / "videos" / f"shelf_{obj}_{reg}_{head_mode}_s{sd}.mp4") if rec else None
        ldir = str(out_dir / f"shelf_{obj}_{reg}_{head_mode}_s{sd}") if rec else None
        tasks.append({
            "policy_kind": policy_kind,
            "head_mode": head_mode,
            "allow_base": allow_base,
            "obj_name": obj,
            "obj_state": "upright",
            "regime": reg,
            "seed": sd,
            "spawn_xy": sxy,
            "shelf_tier": 2,
            "max_time_s": max_time_s,
            "video": vid,
            "log_dir": ldir,
        })
  return tasks


def _summarize(rows: list[dict[str, Any]]) -> dict[str, Any]:
  n = len(rows)
  if n == 0:
    return {"n": 0}
  n_pass = sum(1 for r in rows if r["overall_pass"])
  n_lift = sum(1 for r in rows if r.get("g3_stable_lift", r.get("g3_grasp_lift", False)))
  n_col = sum(int(r["collision_violations"]) for r in rows)
  n_rack_hits = sum(1 for r in rows if int(r.get("rack_collision_steps", 0)) > 0)
  n_latch = sum(1 for r in rows if r["hand_latched"])
  reasons = Counter()
  for r in rows:
    if not r["overall_pass"]:
      for fr in r.get("failure_reasons", []):
        reasons[fr.split("(")[0]] += 1
  out: dict[str, Any] = {
      "n": n,
      "pass": n_pass,
      "pass_rate": round(n_pass / n, 4),
      "lift": n_lift,
      "lift_rate": round(n_lift / n, 4),
      "guard_collisions": n_col,
      "rack_hit_eps": n_rack_hits,
      "latches": n_latch,
      "mean_elapsed_s": round(float(np.mean([r["elapsed_s"] for r in rows])), 2),
      "top_failure_modes": dict(reasons.most_common(8)),
  }
  if any("pair_yaw_err_deg" in r for r in rows):
    lifted_rows = [r for r in rows if r.get("g3_grasp_lift", False)]
    if lifted_rows:
      out["lifted_mean_dx_cm"] = round(float(np.mean([r["pair_lateral_dx_cm"] for r in lifted_rows])), 2)
      out["lifted_mean_dy_cm"] = round(float(np.mean([r["pair_depth_dy_cm"] for r in lifted_rows])), 2)
      out["lifted_mean_yaw_err_deg"] = round(float(np.mean([r["pair_yaw_err_deg"] for r in lifted_rows])), 1)
  return out


def _print_table(title: str, rows: list[dict[str, Any]]) -> None:
  s = _summarize(rows)
  print(f"\n=== {title} ===")
  print(
      f"  OVERALL : {s['pass']}/{s['n']} ({s['pass_rate']*100:.1f}%) PASS | "
      f"{s['lift']}/{s['n']} ({s['lift_rate']*100:.1f}%) LIFT | "
      f"guard_col={s['guard_collisions']} rack_hits={s['rack_hit_eps']} latches={s['latches']} | "
      f"mean_t={s['mean_elapsed_s']:.1f}s"
  )
  for shoe in ("sand", "olive"):
    sub = [r for r in rows if r["shoe_type"] == shoe]
    if sub:
      ss = _summarize(sub)
      print(
          f"    {shoe:6s}: {ss['pass']}/{ss['n']} ({ss['pass_rate']*100:.1f}%) PASS | "
          f"{ss['lift']}/{ss['n']} ({ss['lift_rate']*100:.1f}%) LIFT | "
          f"rack_hits={ss['rack_hit_eps']} latches={ss['latches']}"
      )
  for reg in ("bare_1500", "silicone_2300"):
    sub = [r for r in rows if r["regime"] == reg]
    if sub:
      sr = _summarize(sub)
      print(
          f"    {reg:13s}: {sr['pass']}/{sr['n']} ({sr['pass_rate']*100:.1f}%) PASS | "
          f"{sr['lift']}/{sr['n']} ({sr['lift_rate']*100:.1f}%) LIFT | "
          f"rack_hits={sr['rack_hit_eps']} latches={sr['latches']}"
      )
  if s["top_failure_modes"]:
    print(f"  Failure modes: {s['top_failure_modes']}")


def main() -> int:
  p = argparse.ArgumentParser(description="Run Real2Sim Benchmark for Calibrated DragonBot V0.3.")
  p.add_argument("--suite", choices=["all", "floor", "shelf"], default="all")
  p.add_argument("--policy", choices=["agentic", "dexterous"], default="agentic")
  p.add_argument("--head-mode", choices=["fixed_down", "active"], default="fixed_down")
  p.add_argument("--regimes", nargs="+", default=["bare_1500", "silicone_2300"], choices=["bare_1500", "bare_2300", "silicone_1500", "silicone_2300"])
  p.add_argument("--floor-states", nargs="+", default=["upright", "on_side_left", "on_side_right", "upside_down"])
  p.add_argument("--floor-seeds", type=int, default=3)
  p.add_argument("--shelf-seeds", type=int, default=3)
  p.add_argument("--allow-base", action="store_true", help="Enable holonomic TidyBot2 mobile base in sim (default OFF)")
  p.add_argument("--floor-max-time-s", type=float, default=45.0, help="Per-episode timeout for floor suite (default 45.0 s)")
  p.add_argument("--shelf-max-time-s", type=float, default=None, help="Per-episode timeout for shelf suite (default 75.0 s Base OFF, 160.0 s Base ON)")
  p.add_argument("--workers", type=int, default=6)
  p.add_argument("--no-videos", action="store_true")
  p.add_argument("--tag", type=str, default="run")
  p.add_argument("--out-dir", type=Path, default=REPO_ROOT / "logs" / "real2sim_bench")
  args = p.parse_args()

  shelf_max_time_s = (
      float(args.shelf_max_time_s)
      if args.shelf_max_time_s is not None
      else (160.0 if args.allow_base else 75.0)
  )

  run_dir = args.out_dir / args.tag
  run_dir.mkdir(parents=True, exist_ok=True)
  if not args.no_videos:
    (run_dir / "videos").mkdir(parents=True, exist_ok=True)

  floor_tasks = (
      _build_floor_tasks(
          args.policy, args.head_mode, list(args.regimes), list(args.floor_states),
          list(range(args.floor_seeds)), run_dir, record_videos=not args.no_videos,
          allow_base=args.allow_base, max_time_s=float(args.floor_max_time_s),
      )
      if args.suite in ("all", "floor")
      else []
  )
  shelf_tasks = (
      _build_shelf_tasks(
          args.policy, args.head_mode, list(args.regimes),
          list(range(args.shelf_seeds)), run_dir, record_videos=not args.no_videos,
          allow_base=args.allow_base, max_time_s=shelf_max_time_s,
      )
      if args.suite in ("all", "shelf")
      else []
  )

  base_label = "Base ON (holonomic <=0.15m/s)" if args.allow_base else "Base OFF"
  print(
      f"=== DragonBot V0.3 Real2Sim Benchmark ({args.tag}) ===\n"
      f"  Policy      : {args.policy} (robot=v03, head_mode={args.head_mode}, {base_label})\n"
      f"  Regimes     : {args.regimes}\n"
      f"  Floor tasks : {len(floor_tasks)} ({args.floor_states}, max_t={args.floor_max_time_s:.0f}s)\n"
      f"  Shelf tasks : {len(shelf_tasks)} (real shoe_shelf_mujoco Layer 2, z=35.95 cm, 17 cm bay, max_t={shelf_max_time_s:.0f}s)\n"
      f"  Workers     : {args.workers}",
      flush=True,
  )

  t0 = time.monotonic()
  ctx = mp.get_context("spawn")
  floor_results: list[dict[str, Any]] = []
  shelf_results: list[dict[str, Any]] = []

  with ProcessPoolExecutor(max_workers=args.workers, mp_context=ctx) as pool:
    if floor_tasks:
      print(f"\n[Floor] Running {len(floor_tasks)} real2sim floor episodes...", flush=True)
      floor_results = list(pool.map(_run_floor_worker, floor_tasks))
      _print_table("Real2Sim Floor Grasp & Place", floor_results)
      for st in args.floor_states:
        sub = [r for r in floor_results if r["object_state"] == st]
        if sub:
          ss = _summarize(sub)
          print(f"    state={st:13s}: {ss['pass']}/{ss['n']} ({ss['pass_rate']*100:.1f}%) PASS | {ss['lift']}/{ss['n']} ({ss['lift_rate']*100:.1f}%) LIFT")

    if shelf_tasks:
      print(f"\n[Shelf] Running {len(shelf_tasks)} real2sim Layer-2 shelf-pair episodes...", flush=True)
      shelf_results = list(pool.map(_run_shelf_worker, shelf_tasks))
      _print_table("Real2Sim Floor-to-Real-Shelf Layer-2 Pair Alignment", shelf_results)

  payload = {
      "tag": args.tag,
      "policy": args.policy,
      "robot_version": "v03",
      "head_mode": args.head_mode,
      "allow_base": bool(args.allow_base),
      "elapsed_wall_s": round(time.monotonic() - t0, 1),
      "summary": {
          "floor": _summarize(floor_results) if floor_results else None,
          "floor_upright": _summarize([r for r in floor_results if r["object_state"] == "upright"]) if floor_results else None,
          "shelf_real": _summarize(shelf_results) if shelf_results else None,
          "combined": _summarize(floor_results + shelf_results),
      },
      "floor_results": floor_results,
      "shelf_results": shelf_results,
  }
  out_json = run_dir / "scoreboard_real2sim.json"
  out_json.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
  print(f"\nSaved Real2Sim scoreboard: {out_json} (wall={time.monotonic()-t0:.1f}s)")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())

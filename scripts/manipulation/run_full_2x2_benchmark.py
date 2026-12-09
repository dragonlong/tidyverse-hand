#!/usr/bin/env python3
"""Runs the full 2x2 Hardware-Realism Benchmark Matrix & Records Rollout Videos.

Evaluates any `GraspPolicy` (`strategy` or `residual`) across:
  - 4 hardware regimes: {bare_1500, bare_2300, silicone_1500, silicone_2300}
  - 10 (object, state) cells: bottle_250g/520g (upright/lying),
    shoe_280g (upright/on_side_left/on_side_right/upside_down),
    box_250g (upright/lying)
  - 10 held-out seeds (0..9) -> 100 episodes per regime (400 episodes total!)
  - Multi-view MP4 videos saved under `logs/grasp_bench/videos/`
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from manipulation.policies.residual_policy import ResidualGraspPolicy
from manipulation.policies.strategy_policy import StrategyGraspPolicy
from simulation.dragonbot_grasp_bench.assets import BENCHMARK_CELLS
from simulation.dragonbot_grasp_bench.hand_physics import HARDWARE_REGIMES
from simulation.dragonbot_grasp_bench.runner import run_benchmark_suite, run_episode


def main() -> int:
  p = argparse.ArgumentParser(description="Run full 2x2 DragonBot grasp benchmark matrix.")
  p.add_argument("--policy", choices=["strategy", "residual"], default="residual")
  p.add_argument("--regimes", nargs="+", default=list(HARDWARE_REGIMES.keys()))
  p.add_argument("--seeds", type=int, default=10, help="Number of held-out seeds starting at 0")
  p.add_argument("--workers", type=int, default=5)
  p.add_argument("--out-dir", type=Path, default=REPO_ROOT / "logs/grasp_bench")
  p.add_argument("--record-videos", action="store_true", help="Export multi-view MP4 diagnostic videos")
  args = p.parse_args()

  if args.policy == "strategy":
    factory = StrategyGraspPolicy
    factory_path = "manipulation.policies.strategy_policy:StrategyGraspPolicy"
  else:
    factory = ResidualGraspPolicy
    factory_path = "manipulation.policies.residual_policy:ResidualGraspPolicy"

  out_dir = args.out_dir
  out_dir.mkdir(parents=True, exist_ok=True)
  summary = run_benchmark_suite(
      policy_factory=factory,
      cells=list(BENCHMARK_CELLS),
      regimes=args.regimes,
      seeds=list(range(args.seeds)),
      out_dir=None,
      record_first_seed_video=False,
      verbose=True,
      n_workers=args.workers,
      policy_factory_path=factory_path,
  )

  sb_path = out_dir / f"scoreboard_2x2_{args.policy}.json"
  sb_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
  print(f"Saved scoreboard: {sb_path} (wall={summary['wall_time_s']}s)")

  if args.record_videos:
    vid_dir = out_dir / "videos"
    vid_dir.mkdir(parents=True, exist_ok=True)
    # 1. All 10 cells (seed 0) on winning regime `silicone_2300`
    vid_jobs: list[tuple[str, str, str, int]] = [
        ("silicone_2300", obj, st, 0) for obj, st in BENCHMARK_CELLS
    ]
    # 2. Direct 2x2 ablation comparison videos for bottle_520g:upright & shoe_280g:upright
    for reg in ("bare_1500", "bare_2300", "silicone_1500"):
      vid_jobs.append((reg, "bottle_520g", "upright", 0))
      vid_jobs.append((reg, "bottle_520g", "lying", 0))
      vid_jobs.append((reg, "shoe_280g", "upright", 0))

    print(f"\nRecording {len(vid_jobs)} multi-view MP4 rollout videos into {vid_dir}...", flush=True)
    for reg, obj, st, sd in vid_jobs:
      vpath = vid_dir / f"{args.policy}_{reg}_{obj}_{st}_s{sd}.mp4"
      rep = run_episode(
          policy=factory(),
          obj_name=obj,
          obj_state=st,
          regime=reg,
          seed=sd,
          record_video_path=vpath,
      )
      tag = "PASS" if rep.overall_pass else f"FAIL({';'.join(rep.failure_reasons)})"
      print(f"  [VID] {vpath.name:58s} -> {tag}", flush=True)

  return 0


if __name__ == "__main__":
  raise SystemExit(main())

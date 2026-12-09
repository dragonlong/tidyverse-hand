#!/usr/bin/env python3
"""Multi-Shoe CAD Grasp Benchmark Runner (6 sculpted CAD shoes x 4 states = 24 cells).

Evaluates any `GraspPolicy` across diverse real-world footwear geometries:
  - `cad_runner_asics`  (285 g, 260 x  98 x  94 mm, mu=0.61)
  - `cad_sneaker_wide`  (380 g, 275 x 106 x 102 mm, mu=0.57)
  - `cad_loafer_low`    (240 g, 255 x  88 x  68 mm, mu=0.41)
  - `cad_sandal_slide`  (180 g, 260 x  96 x  54 mm, mu=0.46)
  - `cad_boot_high`     (460 g, 270 x 102 x 145 mm, mu=0.55)
  - `cad_sneaker_slim`  (230 g, 220 x  76 x  80 mm, mu=0.63)
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing as mp
from pathlib import Path
import sys
import time
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from manipulation.policies.residual_policy import ResidualGraspPolicy
from manipulation.policies.strategy_policy import StrategyGraspPolicy
from simulation.dragonbot_grasp_bench.assets import CAD_SHOE_CELLS, CAD_SHOE_NAMES
from simulation.dragonbot_grasp_bench.cad_shoes import build_all_cad_shoes
from simulation.dragonbot_grasp_bench.runner import run_episode


def _make_policy(policy_name: str):
  if policy_name == "strategy":
    return StrategyGraspPolicy()
  if policy_name == "residual":
    return ResidualGraspPolicy()
  if policy_name == "dexterous_code":
    from manipulation.policies.dexterous_shoe_policy import DexterousShoePolicy
    return DexterousShoePolicy(use_learned_scorer=False)
  if policy_name == "dexterous_learned":
    from manipulation.policies.dexterous_shoe_policy import DexterousShoePolicy
    return DexterousShoePolicy(use_learned_scorer=True)
  raise ValueError(f"Unknown policy '{policy_name}'")


def _worker(args: tuple[str, str, str, str, int]) -> dict[str, Any]:
  pol_name, obj, st, reg, seed = args
  pol = _make_policy(pol_name)
  rep = run_episode(policy=pol, obj_name=obj, obj_state=st, regime=reg, seed=seed)
  d = rep.to_dict()
  d["strategy_used"] = str(getattr(pol, "last_plan_meta", {}).get("strategy", ""))
  d["perceived_state"] = str(getattr(pol, "last_plan_meta", {}).get("perceived_state", ""))
  d["retries"] = int(getattr(pol, "_retry_count", 0))
  return d


def main() -> int:
  ap = argparse.ArgumentParser()
  ap.add_argument("--policy", default="residual", choices=["strategy", "residual", "dexterous_code", "dexterous_learned"])
  ap.add_argument("--regimes", nargs="+", default=["bare_1500", "silicone_2300"])
  ap.add_argument("--seeds", type=int, default=3)
  ap.add_argument("--seed-start", type=int, default=0)
  ap.add_argument("--workers", type=int, default=5)
  ap.add_argument("--out-dir", type=Path, default=Path("logs/grasp_bench/cad_shoes"))
  ap.add_argument("--record-videos", action="store_true")
  args = ap.parse_args()

  build_all_cad_shoes(force=False)
  args.out_dir.mkdir(parents=True, exist_ok=True)
  seed_list = list(range(args.seed_start, args.seed_start + args.seeds))
  t0 = time.time()

  all_eps: list[dict[str, Any]] = []
  summary_by_regime: dict[str, Any] = {}

  ctx = mp.get_context("spawn")
  with ProcessPoolExecutor(max_workers=max(1, args.workers), mp_context=ctx) as ex:
    for reg in args.regimes:
      tasks = [(args.policy, obj, st, reg, sd) for obj, st in CAD_SHOE_CELLS for sd in seed_list]
      rows = list(ex.map(_worker, tasks))
      all_eps.extend(rows)

      n_pass = sum(1 for r in rows if r["overall_pass"])
      n_g3 = sum(1 for r in rows if r["g3_stable_lift"])
      n_lat = sum(1 for r in rows if r["hand_latched"])
      n_col = sum(int(r["collision_violations"]) for r in rows)
      by_shoe = {}
      print(f"\n=== [{args.policy}] REGIME {reg}: PASS {n_pass}/{len(rows)} ({100*n_pass/len(rows):.1f}%) | G3 {n_g3}/{len(rows)} ({100*n_g3/len(rows):.1f}%) | latches={n_lat} cols={n_col} ===", flush=True)
      for name in CAD_SHOE_NAMES:
        srows = [r for r in rows if r["object_name"] == name]
        sp = sum(1 for r in srows if r["overall_pass"])
        sg3 = sum(1 for r in srows if r["g3_stable_lift"])
        st_str = []
        for st in ("upright", "on_side_left", "on_side_right", "upside_down"):
          cr = [r for r in srows if r["object_state"] == st]
          cp = sum(1 for r in cr if r["overall_pass"])
          cg3 = sum(1 for r in cr if r["g3_stable_lift"])
          st_str.append(f"{st[:4]}={cp}/{len(cr)}(L{cg3})")
        print(f"  {name:18s} | PASS {sp:2d}/{len(srows):2d} ({100*sp/len(srows):5.1f}%) | G3 {sg3:2d}/{len(srows):2d} | " + " ".join(st_str), flush=True)
        by_shoe[name] = {"pass": sp, "g3": sg3, "total": len(srows), "rate": sp / len(srows)}
      summary_by_regime[reg] = {
          "pass": n_pass,
          "g3": n_g3,
          "total": len(rows),
          "rate": n_pass / len(rows),
          "g3_rate": n_g3 / len(rows),
          "latches": n_lat,
          "collisions": n_col,
          "by_shoe": by_shoe,
      }

  out_json = args.out_dir / f"scoreboard_cad_shoes_{args.policy}.json"
  out_json.write_text(
      json.dumps(
          {
              "policy": args.policy,
              "regimes": args.regimes,
              "seeds": seed_list,
              "wall_time_s": round(time.time() - t0, 1),
              "summary_by_regime": summary_by_regime,
              "episodes": all_eps,
          },
          indent=2,
      ) + "\n",
      encoding="utf-8",
  )
  print(f"\nSaved CAD shoe scoreboard: {out_json} (wall={time.time()-t0:.1f}s)", flush=True)

  if args.record_videos:
    vid_dir = args.out_dir / "videos"
    vid_dir.mkdir(parents=True, exist_ok=True)
    for reg in args.regimes:
      for name in CAD_SHOE_NAMES:
        vpath = vid_dir / f"{args.policy}_{reg}_{name}_upright_s0.mp4"
        rep = run_episode(policy=_make_policy(args.policy), obj_name=name, obj_state="upright", regime=reg, seed=0, record_video_path=vpath)
        tag = "PASS" if rep.overall_pass else f"FAIL({';'.join(rep.failure_reasons)})"
        print(f"  [VID] {vpath.name:58s} -> {tag}", flush=True)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())

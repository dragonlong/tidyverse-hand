#!/usr/bin/env python3
"""Trains `LearnedGraspScorer` (Grasp-Quality Scorer + Per-Strategy Placement Residual).

Strictly uses DISJOINT training seeds (default seeds 10..13) across all 6 sculpted CAD
shoes x 4 floor orientations x {bare_1500, silicone_2300}, rolling out EVERY distinct
grasp family (`thumb_in_cav`, `com_ortho_wrap`, `adaptive_waist_wrap`) so the pure-NumPy
Ridge-RBF model learns from BOTH successes and failures:
  1. `score_w`: predicts expected grasp quality P(G1-G5 pass / stable lift) per candidate
     given strictly camera+kinematics features (ZERO oracle pose/mass/friction!).
  2. `plc_w`: predicts per-strategy setdown residual `[dplc_fwd, dplc_left]` to cancel
     shoe-geometry-dependent in-hand shift during wrap/tilt/release.

Weights (< 25 KB) are saved to `manipulation/policies/dexterous_scorer_weights.npz` and
evaluated strictly on HELD-OUT seeds `0..4`.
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

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from manipulation.policies.dexterous_shoe_policy import (
    SCORER_WEIGHTS_PATH,
    DexterousShoePolicy,
    LearnedGraspScorer,
)
from simulation.dragonbot_grasp_bench.assets import CAD_SHOE_CELLS
from simulation.dragonbot_grasp_bench.cad_shoes import build_all_cad_shoes
from simulation.dragonbot_grasp_bench.sim_env import SimDragonbotEnv


def _rollout_one(args: tuple[str, str, str, int, str]) -> dict[str, Any]:
  obj, st, reg, seed, family = args
  env = SimDragonbotEnv(obj_name=obj, obj_state=st, regime=reg, seed=seed)
  try:
    pol = DexterousShoePolicy(use_learned_scorer=False, force_family=family, name=f"train_{family}")
    obs = env.reset(policy_name=pol.name)
    env_info = {
        "regime": reg,
        "allow_torque_limit": bool(env.regime.allow_torque_limit),
        "i_latch_ma": float(env.regime.i_latch_ma),
    }
    pol.reset(env.obj_spec.instruction, env_info)
    obj_bid = env.model.body("target_object").id
    init_xy = env.data.xpos[obj_bid][:2].copy()

    status = "running"
    for _ in range(900):
      act, status = pol.act(obs)
      obs, _ = env.step(act, duration_s=0.05)
      if status != "running":
        break

    rep = env.grade(policy_status=status)
    fin_xy = env.data.xpos[obj_bid][:2].copy()
    meta = pol.last_plan_meta
    feat = meta.get("cand_feat", None)
    if feat is None or meta.get("family") != family:
      return {"valid": False}

    # Grasp quality label in [-0.5, 1.0]
    if rep.collision_violations > 0 or rep.hand_latched:
      y_score = -0.50
    elif rep.overall_pass:
      y_score = 1.00
    elif rep.g3_stable_lift:
      # Stable lift that only missed placement/drop velocity -> strong grasp quality (0.78)
      y_score = 0.78
    elif rep.max_lowest_z_m > 0.03:
      y_score = 0.22 * min(1.0, rep.max_lowest_z_m / 0.15)
    else:
      y_score = 0.0

    # Signed placement residual target (ONLY on clean stable lifts!)
    has_plc = False
    dplc = [0.0, 0.0]
    plc_w = 1.0
    if rep.g3_stable_lift and rep.collision_violations == 0 and not rep.hand_latched:
      dxy = fin_xy - init_xy
      err_m = float(np.linalg.norm(dxy))
      if err_m < 0.16:
        fwd = np.asarray(meta["fwd"][:2], dtype=np.float64)
        left = np.asarray(meta["left"][:2], dtype=np.float64)
        # Positive residual compensates negative shift: fin_xy = init_xy + dxy -> shift place by -dxy
        df = float(np.clip(-np.dot(dxy, fwd), -0.055, 0.055))
        dl = float(np.clip(-np.dot(dxy, left), -0.055, 0.055))
        dplc = [df, dl]
        has_plc = True
        plc_w = 1.6 if err_m > 0.038 else 1.0

    return {
        "valid": True,
        "obj": obj,
        "state": st,
        "regime": reg,
        "seed": seed,
        "family": family,
        "strategy": str(meta.get("strategy", "")),
        "feat": feat,
        "y_score": y_score,
        "overall_pass": bool(rep.overall_pass),
        "g3": bool(rep.g3_stable_lift),
        "has_plc": has_plc,
        "dplc": dplc,
        "plc_w": plc_w,
    }
  finally:
    env.close()


def main() -> int:
  ap = argparse.ArgumentParser()
  ap.add_argument("--seed-start", type=int, default=10)
  ap.add_argument("--seeds", type=int, default=4, help="Disjoint training seeds (default 10..13)")
  ap.add_argument("--workers", type=int, default=5)
  ap.add_argument("--out-weights", type=Path, default=SCORER_WEIGHTS_PATH)
  ap.add_argument("--out-log", type=Path, default=Path("logs/grasp_bench/cad_shoes/train_scorer_log.json"))
  args = ap.parse_args()

  build_all_cad_shoes(force=False)
  train_seeds = list(range(args.seed_start, args.seed_start + args.seeds))
  regimes = ["bare_1500", "silicone_2300"]

  tasks: list[tuple[str, str, str, int, str]] = []
  for reg in regimes:
    for obj, st in CAD_SHOE_CELLS:
      # Roll out all physically applicable families per state so scorer sees true counterfactuals!
      if st == "upright":
        fams = ("thumb_in_cav", "com_ortho_wrap", "adaptive_waist_wrap") if obj != "cad_sandal_slide" else ("com_ortho_wrap", "adaptive_waist_wrap")
      else:
        fams = ("com_ortho_wrap", "adaptive_waist_wrap")
      for sd in train_seeds:
        for fam in fams:
          tasks.append((obj, st, reg, sd, fam))

  print(f"Collecting {len(tasks)} counterfactual multi-family rollouts on disjoint seeds {train_seeds}...", flush=True)
  t0 = time.time()
  ctx = mp.get_context("spawn")
  with ProcessPoolExecutor(max_workers=max(1, args.workers), mp_context=ctx) as ex:
    rows = [r for r in ex.map(_rollout_one, tasks) if r.get("valid")]

  X_score = np.asarray([r["feat"] for r in rows], dtype=np.float64)
  y_score = np.asarray([r["y_score"] for r in rows], dtype=np.float64)
  plc_rows = [r for r in rows if r["has_plc"]]
  X_plc = np.asarray([r["feat"] for r in plc_rows], dtype=np.float64)
  Y_plc = np.asarray([r["dplc"] for r in plc_rows], dtype=np.float64)
  sw_plc = np.asarray([r["plc_w"] for r in plc_rows], dtype=np.float64)

  model = LearnedGraspScorer.fit(
      X_score=X_score,
      y_score=y_score,
      X_plc=X_plc,
      Y_plc=Y_plc,
      sw_plc=sw_plc,
      n_centers=40,
      gamma=0.055,
      l2_score=6.0,
      l2_plc=10.0,
  )
  model.save(args.out_weights)

  # Training diagnostics
  preds_s = np.array([model.predict_score(x) for x in X_score])
  mse_s = float(np.mean((preds_s - y_score) ** 2))
  preds_p = np.array([model.predict_place_delta(x) for x in X_plc])
  err_before = float(np.mean(np.linalg.norm(Y_plc, axis=1)) * 100.0)
  err_after = float(np.mean(np.linalg.norm(Y_plc - preds_p, axis=1)) * 100.0)

  fam_stats: dict[str, dict[str, Any]] = {}
  for fam in ("thumb_in_cav", "com_ortho_wrap", "adaptive_waist_wrap"):
    fr = [r for r in rows if r["family"] == fam]
    if fr:
      fam_stats[fam] = {
          "n": len(fr),
          "pass_rate": sum(1 for r in fr if r["overall_pass"]) / len(fr),
          "g3_rate": sum(1 for r in fr if r["g3"]) / len(fr),
      }

  summary = {
      "train_seeds": train_seeds,
      "valid_rollouts": len(rows),
      "plc_samples": len(plc_rows),
      "score_rmse": float(np.sqrt(mse_s)),
      "plc_mean_err_before_cm": err_before,
      "plc_mean_err_after_cm": err_after,
      "family_stats": fam_stats,
      "weights_path": str(args.out_weights),
      "weights_bytes": args.out_weights.stat().st_size,
      "wall_s": time.time() - t0,
  }
  args.out_log.parent.mkdir(parents=True, exist_ok=True)
  args.out_log.write_text(json.dumps(summary, indent=2), encoding="utf-8")
  print(json.dumps(summary, indent=2), flush=True)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())

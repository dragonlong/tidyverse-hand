#!/usr/bin/env python3
"""Trains the tiny pure-NumPy Vision+Tactile Residual Policy (`ResidualGraspPolicy`).

Strict train/test discipline:
  - Training seeds: `10..29` (200 episodes across all 10 `(object, state)` cells)
  - Held-out evaluation seeds: `0..9` (NEVER seen during training!)

How training targets `[dx, dy, dz, dyaw, dcurl, dplc_fwd, dplc_left]` are collected:
  1. Roll out base `StrategyGraspPolicy` across training seeds `10..29`.
  2. For every lifted episode (`G3=True`), project the measured placement error
     `(final_xy - drop_xy)` into the grasp `(fwd, left)` frame to obtain the
     exact placement residual target `[-err_fwd, -err_left]` (weighted higher
     when `place_xy_err > 3.0 cm`).
  3. For any training episode that failed `G3` (missed/slipped lift), evaluate
     a compact bank of candidate grasp refinements `(dx, dy, dz, dyaw, dcurl)`
     and distill any passing refinement with elevated sample weight.
  4. Fit closed-form weighted Ridge-RBF `VisionResidualModel` and save to
     `manipulation/policies/residual_weights.npz`.
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import json
import math
import multiprocessing as mp
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from manipulation.policies.residual_policy import (
    DEFAULT_WEIGHTS_PATH,
    RESIDUAL_BOUNDS,
    VisionResidualModel,
    extract_visual_features,
)
from manipulation.policies.strategy_policy import StrategyGraspPolicy
from simulation.dragonbot_grasp_bench.assets import BENCHMARK_CELLS
from simulation.dragonbot_grasp_bench.sim_env import SimDragonbotEnv


_RECOVER_BANK: list[np.ndarray] = [
    np.array([0.0, 0.0, -0.004, 0.0, 0.04, 0.0, 0.0]),
    np.array([-0.010, 0.0, -0.003, 0.0, 0.04, 0.0, 0.0]),
    np.array([0.0, 0.0, 0.0, 6.0, 0.03, 0.0, 0.0]),
    np.array([0.0, 0.0, 0.0, -6.0, 0.03, 0.0, 0.0]),
    np.array([-0.012, 0.0, 0.0, 0.0, 0.04, 0.0, 0.0]),
]


def _run_with_const_residual(
    obj_name: str,
    obj_state: str,
    regime: str,
    seed: int,
    const_res: np.ndarray | None = None,
) -> dict[str, Any]:
  env = SimDragonbotEnv(obj_name=obj_name, obj_state=obj_state, regime=regime, seed=seed)
  try:
    res_fn = (lambda _p, _e: const_res) if const_res is not None else None
    pol = StrategyGraspPolicy(residual_fn=res_fn)
    obs = env.reset(policy_name=pol.name)
    env_info = {
        "regime": regime,
        "i_latch_ma": env.regime.i_latch_ma,
        "allow_torque_limit": env.regime.allow_torque_limit,
        "max_yam_vel": env.max_yam_vel,
    }
    pol.reset(obs.task_instruction, env_info)

    status = "running"
    for _ in range(900):
      act, status = pol.act(obs)
      obs, _ = env.step(act, duration_s=0.05)
      if status in ("succeeded", "failed") or obs.hand_latched:
        break

    rep = env.grade(policy_status=status)
    feat = None
    err_fwd = 0.0
    err_left = 0.0
    if pol.last_perception is not None:
      feat = extract_visual_features(pol.last_perception, env_info).tolist()
      # Compute exact grasp-frame placement error vector for training supervision
      bid = env.grader.obj_body_id
      cur_xy = env.data.xpos[bid][:2]
      drop_xy = np.asarray(rep.drop_xy, dtype=np.float64)
      dxy = cur_xy - drop_xy
      # Project placement error onto the exact grasp (fwd, left) axes
      fwd_meta = pol.last_plan_meta.get("fwd")
      left_meta = pol.last_plan_meta.get("left")
      if fwd_meta is not None and left_meta is not None:
        fwd = np.asarray(fwd_meta[:2], dtype=np.float64)
        left = np.asarray(left_meta[:2], dtype=np.float64)
      else:
        yr = pol.last_perception.major_yaw_rad + 0.5 * math.pi
        fwd = np.array([math.cos(yr), math.sin(yr)])
        left = np.array([-fwd[1], fwd[0]])
      err_fwd = float(np.dot(dxy, fwd))
      err_left = float(np.dot(dxy, left))

    return {
        "obj_name": obj_name,
        "obj_state": obj_state,
        "seed": seed,
        "overall_pass": rep.overall_pass,
        "g1": rep.g1_safety,
        "g3": rep.g3_stable_lift,
        "g4": rep.g4_place_retreat,
        "xy_err_cm": rep.place_xy_err_cm,
        "feat": feat,
        "err_fwd": err_fwd,
        "err_left": err_left,
    }
  finally:
    env.close()


def _collect_train_sample(task: tuple[str, str, str, int]) -> dict[str, Any]:
  obj_name, obj_state, regime, seed = task
  base = _run_with_const_residual(obj_name, obj_state, regime, seed, None)
  if base["feat"] is None:
    return {"valid": False, "base": base}

  # Case A: Base lifted cleanly -> supervise exact placement pull-back compensation
  # Deadzone <= 3.2 cm avoids chasing random release micro-tilt on already-centered trajectories!
  if base["g1"] and base["g3"] and abs(base["err_fwd"]) < 0.14 and abs(base["err_left"]) < 0.14:
    if base["xy_err_cm"] <= 3.2:
      target = np.zeros(7, dtype=np.float64)
      weight = 1.4
    else:
      tgt_fwd = float(np.clip(-0.72 * base["err_fwd"], -RESIDUAL_BOUNDS[5], RESIDUAL_BOUNDS[5]))
      tgt_left = float(np.clip(-0.72 * base["err_left"], -RESIDUAL_BOUNDS[6], RESIDUAL_BOUNDS[6]))
      target = np.array([0.0, 0.0, 0.0, 0.0, 0.0, tgt_fwd, tgt_left], dtype=np.float64)
      weight = 2.8 if not base["g4"] else 1.3
    return {"valid": True, "feat": base["feat"], "target": target.tolist(), "weight": weight, "kind": "place_calib", "base": base}

  # Case B: Base failed G3 -> search compact grasp refinement bank (top 3 candidates to stay fast)
  for cand in _RECOVER_BANK[:3]:
    trial = _run_with_const_residual(obj_name, obj_state, regime, seed, cand)
    if trial["overall_pass"]:
      return {"valid": True, "feat": base["feat"], "target": cand.tolist(), "weight": 3.0, "kind": "grasp_recover", "base": base}

  return {"valid": False, "base": base}


def main() -> int:
  t0 = time.time()
  # Multi-regime training across ALL 4 hardware regimes on strictly disjoint training seeds 10..19
  # (400 training episodes; held-out test seeds 0..9 are NEVER touched during training!).
  train_regimes = ("bare_1500", "silicone_1500", "bare_2300", "silicone_2300")
  train_seeds = list(range(10, 20))
  tasks = [
      (obj, st, reg, sd)
      for reg in train_regimes
      for obj, st in BENCHMARK_CELLS
      for sd in train_seeds
  ]
  print(f"Collecting multi-regime residual training targets across {len(tasks)} episodes (seeds 10..19, 5 workers)...", flush=True)

  ctx = mp.get_context("spawn")
  with ProcessPoolExecutor(max_workers=5, mp_context=ctx) as ex:
    rows = list(ex.map(_collect_train_sample, tasks))

  valid_rows = [r for r in rows if r["valid"]]
  X = np.asarray([r["feat"] for r in valid_rows], dtype=np.float64)
  Y = np.asarray([r["target"] for r in valid_rows], dtype=np.float64)
  sw = np.asarray([r["weight"] for r in valid_rows], dtype=np.float64)

  n_place = sum(1 for r in valid_rows if r["kind"] == "place_calib")
  n_rec = sum(1 for r in valid_rows if r["kind"] == "grasp_recover")
  base_pass = sum(1 for r in rows if r["base"]["overall_pass"])
  print(
      f"Collected {len(valid_rows)}/{len(tasks)} valid samples "
      f"(place_calib={n_place}, grasp_recover={n_rec}, base_train_pass={base_pass}/{len(tasks)}) "
      f"in {time.time() - t0:.1f}s",
      flush=True,
  )

  model = VisionResidualModel.fit(X, Y, sample_weights=sw, n_centers=36, gamma=0.06, l2_reg=16.0)
  preds = np.vstack([model.predict(x) for x in X])
  rmse = np.sqrt(np.mean((preds - Y) ** 2, axis=0))
  print(f"Fit train RMSE [dx,dy,dz,dyaw,dcurl,dplc_f,dplc_l]: {np.round(rmse, 4).tolist()}")

  model.save(DEFAULT_WEIGHTS_PATH)
  meta = {
      "train_seeds": train_seeds,
      "train_regimes": list(train_regimes),
      "n_samples": len(valid_rows),
      "n_place_calib": n_place,
      "n_grasp_recover": n_rec,
      "base_train_pass": base_pass,
      "base_train_total": len(tasks),
      "rmse": rmse.tolist(),
      "weights_bytes": DEFAULT_WEIGHTS_PATH.stat().st_size,
  }
  meta_path = DEFAULT_WEIGHTS_PATH.with_suffix(".json")
  meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
  print(f"Saved weights ({meta['weights_bytes']} bytes) to {DEFAULT_WEIGHTS_PATH}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())

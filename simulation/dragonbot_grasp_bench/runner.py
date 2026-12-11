"""Verifiable Benchmark Runner for DragonBot V0.2 Grasp Policies.

Runs any `GraspPolicy` across `(object, state)` cells, seeds, and the 2x2
hardware-realism matrix `{bare_tips, silicone_pads} x {1500 mA, 2300 mA}`,
grading strictly via G1-G5 and optionally exporting multi-view MP4 videos.
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import importlib
import json
import multiprocessing as mp
from pathlib import Path
import time
from typing import Any, Callable, Optional

import numpy as np

from manipulation.api import GraspPolicy, HeadMode, RobotVersion
from simulation.dragonbot_grasp_bench.assets import BENCHMARK_CELLS, ObjectState
from simulation.dragonbot_grasp_bench.grader import GradeReport
from simulation.dragonbot_grasp_bench.hand_physics import HARDWARE_REGIMES
from simulation.dragonbot_grasp_bench.sim_env import SimDragonbotEnv


def run_episode(
    policy: GraspPolicy,
    obj_name: str,
    obj_state: ObjectState,
    regime: str = "bare_1500",
    seed: int = 0,
    max_time_s: float = 45.0,
    step_dt_s: float = 0.05,
    sensor_noise: bool = True,
    record_video_path: Optional[Path] = None,
    spawn_xy: Optional[tuple[float, float]] = None,
    spawn_yaw_rad: Optional[float] = None,
    max_yam_vel: float = 0.22,
    robot_version: RobotVersion = "v02",
    head_mode: HeadMode = "active",
    allow_base: bool = False,
    env_kwargs: Optional[dict[str, Any]] = None,
) -> GradeReport:
  """Executes one complete episode under strict Observation-only policy contract."""
  extra_kw = dict(env_kwargs or {})
  use_spawn_xy = extra_kw.pop("spawn_xy", spawn_xy)
  use_spawn_yaw = extra_kw.pop("spawn_yaw_rad", spawn_yaw_rad)
  use_allow_base = bool(extra_kw.pop("allow_base", allow_base))
  env = SimDragonbotEnv(
      obj_name=obj_name,
      obj_state=obj_state,
      regime=regime,
      seed=seed,
      spawn_xy=use_spawn_xy,
      spawn_yaw_rad=use_spawn_yaw,
      max_yam_vel=max_yam_vel,
      sensor_noise=sensor_noise,
      record_video_path=record_video_path,
      robot_version=robot_version,
      head_mode=head_mode,
      allow_base=use_allow_base,
      **extra_kw,
  )
  try:
    obs = env.reset(policy_name=policy.name)
    env_info = {
        "regime": regime,
        "i_latch_ma": env.regime.i_latch_ma,
        "allow_torque_limit": env.regime.allow_torque_limit,
        "max_yam_vel": env.max_yam_vel,
        "robot_version": robot_version,
        "head_mode": head_mode,
        "allow_base": env.allow_base,
        "max_base_lin_vel": env.max_base_lin_vel,
        "max_base_ang_vel": env.max_base_ang_vel,
    }
    policy.reset(obs.task_instruction, env_info)

    status = "running"
    n_steps = int(round(max_time_s / step_dt_s))
    for _ in range(n_steps):
      action, status = policy.act(obs)
      obs, _info = env.step(action, duration_s=step_dt_s)
      if status in ("succeeded", "failed"):
        break
      if obs.hand_latched:
        status = "failed"
        break

    report = env.grade(policy_status=status)
    if record_video_path is not None:
      env.save_video(record_video_path)
    return report
  finally:
    env.close()


def _run_episode_worker(task: tuple[Any, ...]) -> dict[str, Any]:
  """Top-level picklable worker for parallel benchmark sweeps."""
  factory_path, obj_name, obj_state, reg, sd, max_time_s, vid_str = task[:7]
  robot_version = task[7] if len(task) > 7 else "v02"
  head_mode = task[8] if len(task) > 8 else "active"
  allow_base = bool(task[9]) if len(task) > 9 else False
  mod_name, fn_name = factory_path.rsplit(":", 1)
  fn = getattr(importlib.import_module(mod_name), fn_name)
  pol = fn()
  rep = run_episode(
      policy=pol,
      obj_name=obj_name,
      obj_state=obj_state,
      regime=reg,
      seed=sd,
      max_time_s=max_time_s,
      record_video_path=Path(vid_str) if vid_str else None,
      robot_version=robot_version,
      head_mode=head_mode,
      allow_base=allow_base,
  )
  return rep.to_dict()


def run_benchmark_suite(
    policy_factory: Callable[[], GraspPolicy],
    cells: Optional[list[tuple[str, ObjectState]]] = None,
    regimes: Optional[list[str]] = None,
    seeds: Optional[list[int]] = None,
    out_dir: Optional[Path] = None,
    record_first_seed_video: bool = False,
    max_time_s: float = 45.0,
    verbose: bool = True,
    n_workers: int = 1,
    policy_factory_path: Optional[str] = None,
    robot_version: RobotVersion = "v02",
    head_mode: HeadMode = "active",
    allow_base: bool = False,
) -> dict[str, Any]:
  """Runs full `(regime x cell x seed)` benchmark matrix and writes JSON scoreboard."""
  use_cells = cells if cells is not None else list(BENCHMARK_CELLS)
  use_regimes = regimes if regimes is not None else list(HARDWARE_REGIMES.keys())
  use_seeds = seeds if seeds is not None else list(range(10))

  if out_dir is not None:
    out_dir.mkdir(parents=True, exist_ok=True)

  all_reports: list[dict[str, Any]] = []
  summary_by_regime: dict[str, Any] = {}
  t0_wall = time.monotonic()

  pool: Optional[ProcessPoolExecutor] = None
  if n_workers > 1 and policy_factory_path:
    ctx = mp.get_context("spawn")
    pool = ProcessPoolExecutor(max_workers=n_workers, mp_context=ctx)

  try:
    for reg in use_regimes:
      reg_reports: list[GradeReport] = []
      cell_stats: dict[str, dict[str, Any]] = {}

      for obj_name, obj_state in use_cells:
        cell_key = f"{obj_name}:{obj_state}"
        c_reps: list[GradeReport] = []
        if pool is not None and policy_factory_path:
          tasks = []
          for idx_s, sd in enumerate(use_seeds):
            vid_str = (
                str(out_dir / "videos" / f"{reg}_{obj_name}_{obj_state}_s{sd}.mp4")
                if (record_first_seed_video and idx_s == 0 and out_dir is not None)
                else None
            )
            tasks.append((
                policy_factory_path, obj_name, obj_state, reg, sd, max_time_s, vid_str,
                robot_version, head_mode, allow_base,
            ))
          dicts = list(pool.map(_run_episode_worker, tasks))
          for d in dicts:
            all_reports.append(d)
            c_reps.append(GradeReport(**d))
            reg_reports.append(c_reps[-1])
        else:
          for idx_s, sd in enumerate(use_seeds):
            vid_path = None
            if record_first_seed_video and idx_s == 0 and out_dir is not None:
              vid_path = out_dir / "videos" / f"{reg}_{obj_name}_{obj_state}_s{sd}.mp4"
            pol = policy_factory()
            rep = run_episode(
                policy=pol,
                obj_name=obj_name,
                obj_state=obj_state,
                regime=reg,
                seed=sd,
                max_time_s=max_time_s,
                record_video_path=vid_path,
                robot_version=robot_version,
                head_mode=head_mode,
                allow_base=allow_base,
            )
            c_reps.append(rep)
            reg_reports.append(rep)
            all_reports.append(rep.to_dict())

        n = len(c_reps)
        n_pass = sum(1 for r in c_reps if r.overall_pass)
        n_g1 = sum(1 for r in c_reps if r.g1_safety)
        n_g2 = sum(1 for r in c_reps if r.g2_clean_approach)
        n_g3 = sum(1 for r in c_reps if r.g3_stable_lift)
        n_g4 = sum(1 for r in c_reps if r.g4_place_retreat)
        n_g5 = sum(1 for r in c_reps if r.g5_electrical)
        n_latch = sum(1 for r in c_reps if r.hand_latched)
        reasons = [";".join(r.failure_reasons) for r in c_reps if not r.overall_pass]
        cell_stats[cell_key] = {
            "n": n,
            "pass": n_pass,
            "pass_rate": round(n_pass / max(n, 1), 4),
            "g1_rate": round(n_g1 / max(n, 1), 4),
            "g2_rate": round(n_g2 / max(n, 1), 4),
            "g3_rate": round(n_g3 / max(n, 1), 4),
            "g4_rate": round(n_g4 / max(n, 1), 4),
            "g5_rate": round(n_g5 / max(n, 1), 4),
            "latches": n_latch,
            "mean_max_z_cm": round(float(np.mean([r.max_lowest_z_m * 100.0 for r in c_reps])), 2),
            "mean_peak_sust_ma": round(float(np.mean([r.peak_sustained_ma for r in c_reps])), 1),
            "sample_failures": reasons[:3],
        }
        if verbose:
          print(
              f"[{reg:13s}] {cell_key:26s} | PASS {n_pass:2d}/{n:2d} ({100*n_pass/max(n,1):5.1f}%) "
              f"| G1={n_g1} G2={n_g2} G3={n_g3} G4={n_g4} G5={n_g5} "
              f"| maxZ={cell_stats[cell_key]['mean_max_z_cm']:4.1f}cm I={cell_stats[cell_key]['mean_peak_sust_ma']:5.0f}mA",
              flush=True,
          )

      rn = len(reg_reports)
      rpass = sum(1 for r in reg_reports if r.overall_pass)
      rlatch = sum(1 for r in reg_reports if r.hand_latched)
      rcoll = sum(r.collision_violations for r in reg_reports)
      summary_by_regime[reg] = {
          "total_episodes": rn,
          "total_pass": rpass,
          "pass_rate": round(rpass / max(rn, 1), 4),
          "total_latches": rlatch,
          "total_collision_violations": rcoll,
          "cells": cell_stats,
      }
      if verbose:
        print(
            f"==> REGIME {reg:13s} OVERALL: {rpass}/{rn} ({100*rpass/max(rn,1):.1f}%) "
            f"| latches={rlatch} collisions={rcoll}\n",
            flush=True,
        )
  finally:
    if pool is not None:
      pool.shutdown(wait=True)

  payload = {
      "policy_name": policy_factory().name,
      "wall_time_s": round(time.monotonic() - t0_wall, 1),
      "regimes": use_regimes,
      "seeds": use_seeds,
      "summary_by_regime": summary_by_regime,
      "episodes": all_reports,
  }
  if out_dir is not None:
    (out_dir / "scoreboard.json").write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
  return payload

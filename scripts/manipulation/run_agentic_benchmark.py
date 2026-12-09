#!/usr/bin/env python3
"""Head-to-Head Verification Suite for DragonBot V0.3 Closed-Loop Agentic Pipeline.

Benchmarks Open-Loop `--policy dexterous` vs. Closed-Loop `--policy agentic` (in both
`fixed_down` and `active` pan-tilt head modes) on DragonBot V0.3 across:
  1. Standard Multi-Object & 6-CAD-Shoe Non-Regression Suite (`bare_1500` & `silicone_2300`)
  2. Adversarial Sim2Real Perturbation Suite:
       - A1: +-15..25 mm initial localization / extrinsic calibration bias
       - A2: 80-90% transparent PET bottle depth dropouts
       - A3: Mid-approach object shift/rotation (2-4 cm / 15 deg) & bare_1500 slip
       - A4: Multi-object clutter with natural-language target selection
  3. Multi-Layer 3-Tier Shoe-Rack Pair Arrangement Subtask (`fixed_down` vs `active` head)

Outputs:
  - Compact scoreboard JSON (`logs/agentic/scoreboard_v03_agentic.json`)
  - Token / latency / retry efficiency breakdown
  - Saved multi-view MP4 rollout videos (`logs/agentic/videos/`)
"""

from __future__ import annotations

import argparse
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
from simulation.dragonbot_grasp_bench.cad_shoes import build_all_cad_shoes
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
  raise ValueError(kind)


def _run_std_or_adv_worker(task: dict[str, Any]) -> dict[str, Any]:
  pol_kind = str(task["policy_kind"])
  head_mode = str(task.get("head_mode", "fixed_down"))
  vid_path = Path(task["video"]) if task.get("video") else None
  log_dir = Path(task["log_dir"]) if task.get("log_dir") else None
  pol = _make_policy(pol_kind, head_mode=head_mode, log_dir=log_dir)

  rep = run_episode(
      policy=pol,
      obj_name=task["obj_name"],
      obj_state=task["obj_state"],
      regime=task["regime"],
      seed=int(task["seed"]),
      max_time_s=float(task.get("max_time_s", 45.0)),
      record_video_path=vid_path,
      robot_version="v03",
      head_mode=head_mode,
      env_kwargs=task.get("env_kwargs") or {},
  )
  out = rep.to_dict()
  out["suite"] = task["suite"]
  out["category"] = task["category"]
  out["policy_kind"] = pol_kind
  out["head_mode"] = head_mode
  if hasattr(pol, "get_run_summary"):
    s = pol.get_run_summary()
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
  head_mode = str(task.get("head_mode", "active"))
  vid_path = Path(task["video"]) if task.get("video") else None
  log_dir = Path(task["log_dir"]) if task.get("log_dir") else None
  pol = _make_policy("agentic", head_mode=head_mode, log_dir=log_dir)

  env = SimDragonbotEnv(
      obj_name=task["obj_name"],
      obj_state="upright",
      regime=task["regime"],
      seed=int(task["seed"]),
      spawn_xy=tuple(task.get("spawn_xy", (0.60, -0.05))),
      robot_version="v03",
      head_mode=head_mode,
      shelf_pair_mode=True,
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
            "task_mode": "shelf_pair",
        },
    )
    status = "running"
    n_steps = int(round(float(task.get("max_time_s", 60.0)) / 0.05))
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
  out["suite"] = "shelf_pair"
  out["category"] = f"shelf_{head_mode}"
  out["policy_kind"] = "agentic"
  s = pol.get_run_summary()
  out["agentic_metrics"] = {
      "g2_micro_nudges": s["g2_micro_nudges"],
      "g3_bump_retries": s["g3_bump_retries"],
      "g4_lift_retries": s["g4_lift_retries"],
      "total_tokens_est": s["total_tokens_est"],
      "max_gate_tokens": s["max_gate_tokens"],
      "total_gate_events": s["total_gate_events"],
  }
  return out


def _build_standard_tasks(seeds: list[int], out_dir: Path) -> list[dict[str, Any]]:
  """Standard multi-object + 6 sculpted CAD shoe cells across bare_1500 & silicone_2300."""
  cells = [
      ("bottle_250g", "upright"),
      ("bottle_520g", "upright"),
      ("bottle_520g", "lying"),
      ("box_250g", "upright"),
      ("box_250g", "lying"),
      ("shoe_280g", "upright"),
      ("cad_runner_asics", "upright"),
      ("cad_sneaker_wide", "upright"),
      ("cad_loafer_low", "upright"),
      ("cad_sandal_slide", "upright"),
      ("cad_boot_high", "upright"),
      ("cad_sneaker_slim", "upright"),
  ]
  tasks: list[dict[str, Any]] = []
  for reg in ("bare_1500", "silicone_2300"):
    for obj, st in cells:
      for sd in seeds:
        for pk, hm in (("dexterous", "fixed_down"), ("agentic", "fixed_down")):
          vid = None
          ldir = None
          if pk == "agentic" and sd == seeds[0] and reg == "bare_1500" and obj in ("bottle_520g", "cad_boot_high"):
            if st == "upright":
              vid = str(out_dir / "videos" / f"std_{obj}_{st}_{reg}_s{sd}.mp4")
              ldir = str(out_dir / f"std_{obj}_{st}_{reg}_s{sd}")
          tasks.append({
              "suite": "standard",
              "category": "cad_shoes" if obj.startswith("cad_") else "objects_and_shoe",
              "policy_kind": pk,
              "head_mode": hm,
              "obj_name": obj,
              "obj_state": st,
              "regime": reg,
              "seed": sd,
              "video": vid,
              "log_dir": ldir,
          })
  return tasks


def _build_adversarial_tasks(out_dir: Path) -> list[dict[str, Any]]:
  """4 real-world adversarial perturbation categories comparing open-loop dexterous vs closed-loop agentic."""
  scenarios: list[tuple[str, str, str, str, int, dict[str, Any], bool]] = [
      # A1: +-15..25 mm initial localization / extrinsic calibration bias
      ("A1_loc_bias", "bottle_520g", "upright", "bare_1500", 0, {"initial_loc_bias_xy_m": (0.020, -0.015)}, True),
      ("A1_loc_bias", "bottle_520g", "upright", "silicone_2300", 1, {"initial_loc_bias_xy_m": (-0.018, 0.016)}, False),
      ("A1_loc_bias", "shoe_280g", "upright", "bare_1500", 0, {"initial_loc_bias_xy_m": (0.022, -0.018)}, True),
      ("A1_loc_bias", "cad_runner_asics", "upright", "silicone_2300", 0, {"initial_loc_bias_xy_m": (-0.020, 0.018)}, False),
      ("A1_loc_bias", "box_250g", "upright", "bare_1500", 1, {"initial_loc_bias_xy_m": (0.022, -0.016)}, False),
      # A2: 80-90% transparent PET bottle stereo depth dropouts
      ("A2_transparent_dropout", "bottle_520g", "upright", "bare_1500", 0, {"transparent_depth_dropout_prob": 0.85}, True),
      ("A2_transparent_dropout", "bottle_520g", "upright", "silicone_2300", 1, {"transparent_depth_dropout_prob": 0.90}, False),
      ("A2_transparent_dropout", "bottle_250g", "upright", "bare_1500", 2, {"transparent_depth_dropout_prob": 0.85}, False),
      ("A2_transparent_dropout", "bottle_520g", "lying", "silicone_2300", 0, {"transparent_depth_dropout_prob": 0.80}, False),
      # A3: Mid-approach object shift/rotation (2-4 cm / 15 deg) + bare_1500 slip
      ("A3_mid_shift_slip", "shoe_280g", "upright", "bare_1500", 0, {"mid_approach_shift": {"trigger_t": 5.8, "dxy": [0.028, -0.018], "dyaw_deg": 15.0}}, True),
      ("A3_mid_shift_slip", "shoe_280g", "upright", "silicone_2300", 1, {"mid_approach_shift": {"trigger_t": 5.5, "dxy": [-0.025, 0.020], "dyaw_deg": -15.0}}, False),
      ("A3_mid_shift_slip", "cad_runner_asics", "upright", "bare_1500", 0, {"mid_approach_shift": {"trigger_t": 5.8, "dxy": [0.026, 0.016], "dyaw_deg": 12.0}}, False),
      ("A3_mid_shift_slip", "box_250g", "upright", "bare_1500", 0, {"mid_approach_shift": {"trigger_t": 4.2, "dxy": [0.024, -0.020], "dyaw_deg": 15.0}}, False),
      # A4: Multi-object clutter with natural-language target selection
      ("A4_clutter_lang", "bottle_520g", "upright", "bare_1500", 0, {
          "spawn_xy": (0.62, -0.09),
          "clutter_objects": [{"obj_name": "shoe_280g", "obj_state": "upright", "xy": (0.61, 0.11), "yaw_rad": 0.3}],
          "custom_task_instruction": "Pick up the PET water bottle on the floor, lift it cleanly, and place it back down.",
      }, True),
      ("A4_clutter_lang", "shoe_280g", "upright", "bare_1500", 0, {
          "spawn_xy": (0.61, 0.09),
          "clutter_objects": [{"obj_name": "bottle_520g", "obj_state": "upright", "xy": (0.62, -0.11), "yaw_rad": 0.0}],
          "custom_task_instruction": "Pick up the olive running shoe on the floor, lift it cleanly, and place it back down.",
      }, True),
      ("A4_clutter_lang", "box_250g", "upright", "silicone_2300", 1, {
          "spawn_xy": (0.60, -0.08),
          "clutter_objects": [{"obj_name": "bottle_520g", "obj_state": "upright", "xy": (0.62, 0.11), "yaw_rad": 0.0}],
          "custom_task_instruction": "Pick up the reference box on the floor, lift it cleanly, and place it back down.",
      }, False),
      ("A4_clutter_lang", "bottle_250g", "upright", "silicone_2300", 2, {
          "spawn_xy": (0.63, 0.08),
          "clutter_objects": [{"obj_name": "box_250g", "obj_state": "upright", "xy": (0.60, -0.10), "yaw_rad": 0.4}],
          "custom_task_instruction": "Pick up the water bottle on the floor, lift it cleanly, and place it back down.",
      }, False),
  ]
  tasks: list[dict[str, Any]] = []
  for cat, obj, st, reg, sd, ekw, rec in scenarios:
    for pk, hm in (("dexterous", "fixed_down"), ("agentic", "fixed_down")):
      vid = str(out_dir / "videos" / f"adv_{cat}_{obj}_{pk}_s{sd}.mp4") if (rec and pk == "agentic") else None
      ldir = str(out_dir / f"adv_{cat}_{obj}_{pk}_s{sd}") if (rec and pk == "agentic") else None
      tasks.append({
          "suite": "adversarial",
          "category": cat,
          "policy_kind": pk,
          "head_mode": hm,
          "obj_name": obj,
          "obj_state": st,
          "regime": reg,
          "seed": sd,
          "env_kwargs": ekw,
          "video": vid,
          "log_dir": ldir,
      })
  return tasks


def _build_shelf_tasks(out_dir: Path) -> list[dict[str, Any]]:
  """Multi-layer 3-tier shoe-rack pair arrangement trials comparing fixed_down vs active pan-tilt head."""
  configs = [
      ("shoe_280g", "bare_1500", 0, (0.60, -0.05)),
      ("shoe_280g", "silicone_2300", 0, (0.60, -0.05)),
      ("shoe_280g", "silicone_2300", 1, (0.58, -0.03)),
      ("cad_runner_asics", "silicone_2300", 0, (0.60, -0.05)),
      ("cad_runner_asics", "bare_1500", 1, (0.59, -0.04)),
      ("cad_loafer_low", "silicone_2300", 0, (0.60, -0.05)),
      ("cad_sneaker_slim", "silicone_2300", 0, (0.60, -0.05)),
  ]
  tasks: list[dict[str, Any]] = []
  for obj, reg, sd, sxy in configs:
    for hm in ("fixed_down", "active"):
      rec = (sd == 0 and obj in ("shoe_280g", "cad_runner_asics", "cad_loafer_low"))
      vid = str(out_dir / "videos" / f"shelf_{obj}_{reg}_{hm}_s{sd}.mp4") if rec else None
      ldir = str(out_dir / f"shelf_{obj}_{reg}_{hm}_s{sd}") if rec else None
      tasks.append({
          "obj_name": obj,
          "regime": reg,
          "seed": sd,
          "spawn_xy": sxy,
          "head_mode": hm,
          "max_time_s": 60.0,
          "video": vid,
          "log_dir": ldir,
      })
  return tasks


def _summarize_group(rows: list[dict[str, Any]]) -> dict[str, Any]:
  n = len(rows)
  if n == 0:
    return {"n": 0}
  n_pass = sum(1 for r in rows if r["overall_pass"])
  n_lift = sum(1 for r in rows if r.get("g3_stable_lift", r.get("g3_grasp_lift", False)))
  n_col = sum(int(r["collision_violations"]) for r in rows)
  n_latch = sum(1 for r in rows if r["hand_latched"])
  mean_t = float(np.mean([r["elapsed_s"] for r in rows]))
  out: dict[str, Any] = {
      "n": n,
      "pass": n_pass,
      "pass_rate": round(n_pass / n, 4),
      "lift": n_lift,
      "lift_rate": round(n_lift / n, 4),
      "collisions": n_col,
      "latches": n_latch,
      "mean_elapsed_s": round(mean_t, 2),
  }
  ag_m = [r["agentic_metrics"] for r in rows if "agentic_metrics" in r]
  if ag_m:
    out["mean_total_tokens"] = round(float(np.mean([m["total_tokens_est"] for m in ag_m])), 1)
    out["max_gate_tokens"] = int(max(m["max_gate_tokens"] for m in ag_m))
    out["total_g2_nudges"] = int(sum(m["g2_micro_nudges"] for m in ag_m))
    out["total_g4_retries"] = int(sum(m["g4_lift_retries"] for m in ag_m))
  return out


def main() -> int:
  p = argparse.ArgumentParser(description="Run V0.3 Closed-Loop Agentic Manipulation Benchmark Suite.")
  p.add_argument("--seeds", type=int, default=2, help="Seeds per standard cell")
  p.add_argument("--workers", type=int, default=6)
  p.add_argument("--out-dir", type=Path, default=REPO_ROOT / "logs" / "agentic")
  args = p.parse_args()

  build_all_cad_shoes(force=False)
  args.out_dir.mkdir(parents=True, exist_ok=True)
  (args.out_dir / "videos").mkdir(parents=True, exist_ok=True)

  t0 = time.monotonic()
  std_tasks = _build_standard_tasks(list(range(args.seeds)), args.out_dir)
  adv_tasks = _build_adversarial_tasks(args.out_dir)
  shelf_tasks = _build_shelf_tasks(args.out_dir)

  print(
      f"=== DragonBot V0.3 Agentic Benchmark Suite ===\n"
      f"  Standard tasks   : {len(std_tasks)} ({args.seeds} seeds x 12 cells x 2 regimes x 2 policies)\n"
      f"  Adversarial tasks: {len(adv_tasks)} (17 perturbations x 2 policies)\n"
      f"  Shelf-pair tasks : {len(shelf_tasks)} (7 configs x 2 head modes: fixed_down vs active)\n"
      f"  Workers          : {args.workers}",
      flush=True,
  )

  ctx = mp.get_context("spawn")
  with ProcessPoolExecutor(max_workers=args.workers, mp_context=ctx) as pool:
    print("\n[1/3] Running Standard V0.3 Non-Regression Suite...", flush=True)
    std_results = list(pool.map(_run_std_or_adv_worker, std_tasks))
    print(f"      Done ({len(std_results)} eps in {time.monotonic()-t0:.1f}s)", flush=True)

    t1 = time.monotonic()
    print("[2/3] Running Adversarial Sim2Real Perturbation Suite...", flush=True)
    adv_results = list(pool.map(_run_std_or_adv_worker, adv_tasks))
    print(f"      Done ({len(adv_results)} eps in {time.monotonic()-t1:.1f}s)", flush=True)

    t2 = time.monotonic()
    print("[3/3] Running Multi-Layer Shelf Shoe-Pair Arrangement Subtask...", flush=True)
    shelf_results = list(pool.map(_run_shelf_worker, shelf_tasks))
    print(f"      Done ({len(shelf_results)} eps in {time.monotonic()-t2:.1f}s)", flush=True)

  # Aggregate summary tables
  summary: dict[str, Any] = {
      "wall_time_s": round(time.monotonic() - t0, 1),
      "standard": {},
      "adversarial": {},
      "shelf_pair": {},
  }
  for pk in ("dexterous", "agentic"):
    sub = [r for r in std_results if r["policy_kind"] == pk]
    summary["standard"][pk] = {
        "overall": _summarize_group(sub),
        "bare_1500": _summarize_group([r for r in sub if r["regime"] == "bare_1500"]),
        "silicone_2300": _summarize_group([r for r in sub if r["regime"] == "silicone_2300"]),
    }

  for cat in ("A1_loc_bias", "A2_transparent_dropout", "A3_mid_shift_slip", "A4_clutter_lang"):
    summary["adversarial"][cat] = {
        pk: _summarize_group([r for r in adv_results if r["category"] == cat and r["policy_kind"] == pk])
        for pk in ("dexterous", "agentic")
    }
  summary["adversarial"]["overall"] = {
      pk: _summarize_group([r for r in adv_results if r["policy_kind"] == pk])
      for pk in ("dexterous", "agentic")
  }

  for hm in ("fixed_down", "active"):
    sub = [r for r in shelf_results if r["head_mode"] == hm]
    grp = _summarize_group(sub)
    lifted = [r for r in sub if r["g3_grasp_lift"]]
    if lifted:
      grp["mean_pair_dx_cm"] = round(float(np.mean([r["pair_lateral_dx_cm"] for r in lifted])), 2)
      grp["mean_pair_dy_cm"] = round(float(np.mean([r["pair_depth_dy_cm"] for r in lifted])), 2)
      grp["mean_pair_yaw_deg"] = round(float(np.mean([r["pair_yaw_err_deg"] for r in lifted])), 1)
      grp["max_partner_disp_cm"] = round(float(np.max([r["partner_disp_cm"] for r in lifted])), 2)
    summary["shelf_pair"][hm] = grp

  out_json = args.out_dir / "scoreboard_v03_agentic.json"
  out_json.write_text(
      json.dumps(
          {
              "summary": summary,
              "standard_episodes": std_results,
              "adversarial_episodes": adv_results,
              "shelf_pair_episodes": shelf_results,
          },
          indent=2,
      ) + "\n",
      encoding="utf-8",
  )

  print("\n================ DRAGONBOT V0.3 SCOREBOARD SUMMARY ================")
  print(json.dumps(summary, indent=2))
  print(f"\nSaved full scoreboard to: {out_json}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())

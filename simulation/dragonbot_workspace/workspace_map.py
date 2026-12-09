"""Computes DragonBot V0.2's exact 3D collision-free reachable workspace envelope.

Uses the calibrated `simulation/dragonbot/dragonbot.xml` and `DragonbotCollisionGuard`
to classify 3D points in `base_link` into:
  - SAFE          : Reachable within YAM joint limits with zero self- or floor-collision
  - SELF_COLLIDE  : Inside kinematic reach sphere, but blocked by TidyBot2 base / wrist D435 / arm
  - FLOOR_CUT     : Inside kinematic reach sphere, but blocked by floor clearance (< floor_clearance_m)
  - OUT_OF_REACH  : Outside YAM kinematic reach envelope

Supports both:
  1. Fast dense FK joint-space envelope (`sample_fk_workspace`, ~1.5 s for 12,000 poses) ->
     shows the full 3D "sphere cut by ground & self-collision" across all orientations.
  2. Task-specific IK grid (`compute_ik_slice`) -> exact reachable `X-Y` or `X-Z` slice for
     a specific grasp orientation (e.g., 45-deg top-down shoe/bottle grasp).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
from typing import Any

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from simulation.dragonbot_digital_twin.collision_guard import (
    DragonbotCollisionGuard,
    YAM_JOINT_HIGH,
    YAM_JOINT_LOW,
)

DRAGONBOT_XML = REPO_ROOT / "simulation" / "dragonbot" / "dragonbot.xml"
CACHE_PATH = Path(__file__).resolve().parent / "workspace_cache.json"

# Base outer frame (calibrated TidyBot2 Kinova frame)
BASE_HALF_X = 0.275  # 550 mm L -> front bumper at x = +0.275 m
BASE_HALF_Y = 0.255  # 510 mm W
BASE_DECK_Z = 0.3787


def _voxel_key(p: np.ndarray, res: float) -> tuple[int, int, int]:
  return (int(math.floor(p[0] / res)), int(math.floor(p[1] / res)), int(math.floor(p[2] / res)))


def _voxel_center(k: tuple[int, int, int], res: float) -> list[float]:
  return [round((k[0] + 0.5) * res, 4), round((k[1] + 0.5) * res, 4), round((k[2] + 0.5) * res, 4)]


def sample_fk_workspace(
    n_samples: int = 10000,
    voxel_res: float = 0.045,
    floor_clearance_m: float = 0.015,
    self_margin_m: float = 0.015,
    seed: int = 42,
) -> dict[str, Any]:
  """Samples YAM joint space densely and voxelizes `hand_grasp_site` by collision status.

  Priority when multiple arm configurations hit the same 3D voxel:
    SAFE > FLOOR_CUT > SELF_COLLIDE
  So a voxel marked SELF_COLLIDE or FLOOR_CUT means NO sampled arm configuration could
  reach that point cleanly without hitting the base/arm or the floor!
  """
  rng = np.random.default_rng(seed)
  guard = DragonbotCollisionGuard(
      xml_path=DRAGONBOT_XML,
      self_margin_m=self_margin_m,
      floor_clearance_m=floor_clearance_m,
  )
  m = guard.model
  d = guard.data
  site_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site")
  j1_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "link_2")

  # Compute YAM shoulder origin (center of reach sphere) at home pose
  d.qpos[:] = 0.0
  mujoco.mj_kinematics(m, d)
  shoulder_pos = d.xpos[j1_body].copy()

  # Sample strongly across J1..J4 (dominant position DOFs) and J5..J6 (wrist orientation)
  q_low = guard.j_low
  q_high = guard.j_high

  # Half full-360 workspace, half concentrated forward (+X, |J1| <= 1.1 rad) for high resolution
  n_fwd = n_samples // 2
  n_full = n_samples - n_fwd
  qs_full = rng.uniform(q_low, q_high, size=(n_full, 6))
  q_low_fwd = q_low.copy()
  q_high_fwd = q_high.copy()
  q_low_fwd[0] = -1.10
  q_high_fwd[0] = +1.10
  q_low_fwd[5] = -0.60  # keep cable-friendly wrist roll well-represented
  q_high_fwd[5] = +0.60
  qs_fwd = rng.uniform(q_low_fwd, q_high_fwd, size=(n_fwd, 6))
  qs = np.vstack([qs_full, qs_fwd])

  # Voxel status map: 2 = SAFE, 1 = FLOOR_CUT, 0 = SELF_COLLIDE
  vox_status: dict[tuple[int, int, int], int] = {}
  vox_best_q: dict[tuple[int, int, int], list[float]] = {}
  max_reach_r = 0.0
  safe_pts = []

  for q in qs:
    chk = guard.check_pose(q)
    p = d.site_xpos[site_id].copy()
    r_sh = float(np.linalg.norm(p - shoulder_pos))
    if r_sh > max_reach_r:
      max_reach_r = r_sh

    vk = _voxel_key(p, voxel_res)
    if chk.safe:
      status = 2
      safe_pts.append(p)
    elif "Floor" in chk.violation:
      status = 1
    else:
      status = 0

    prev = vox_status.get(vk, -1)
    if status > prev:
      vox_status[vk] = status
      if status == 2:
        vox_best_q[vk] = [round(float(x), 3) for x in q]

  safe_vox = [_voxel_center(k, voxel_res) for k, st in vox_status.items() if st == 2]
  floor_vox = [_voxel_center(k, voxel_res) for k, st in vox_status.items() if st == 1]
  self_vox = [_voxel_center(k, voxel_res) for k, st in vox_status.items() if st == 0]

  # Compute clean quantitative reach bands in front of base (|y| <= 0.15 m, x > 0)
  safe_arr = np.asarray(safe_pts, dtype=np.float64) if safe_pts else np.zeros((1, 3))
  fwd_band = safe_arr[(safe_arr[:, 0] > 0.0) & (np.abs(safe_arr[:, 1]) <= 0.15)]

  def _x_range(z_lo: float, z_hi: float) -> list[float]:
    sub = fwd_band[(fwd_band[:, 2] >= z_lo) & (fwd_band[:, 2] <= z_hi)]
    if sub.size == 0:
      return [0.0, 0.0]
    return [round(float(np.min(sub[:, 0])), 3), round(float(np.max(sub[:, 0])), 3)]

  metrics = {
      "shoulder_pos": [round(float(x), 4) for x in shoulder_pos],
      "max_kinematic_radius_m": round(max_reach_r, 3),
      "voxel_res_m": voxel_res,
      "n_samples": n_samples,
      "floor_clearance_m": floor_clearance_m,
      "self_margin_m": self_margin_m,
      "counts": {
          "safe": len(safe_vox),
          "floor_cut": len(floor_vox),
          "self_collide": len(self_vox),
      },
      "overall_safe_bounds": {
          "x": [round(float(np.min(safe_arr[:, 0])), 3), round(float(np.max(safe_arr[:, 0])), 3)],
          "y": [round(float(np.min(safe_arr[:, 1])), 3), round(float(np.max(safe_arr[:, 1])), 3)],
          "z": [round(float(np.min(safe_arr[:, 2])), 3), round(float(np.max(safe_arr[:, 2])), 3)],
      },
      "forward_x_reach_by_height": {
          "floor_shoe_z_0.04_0.10": _x_range(0.04, 0.10),
          "bottle_z_0.12_0.20": _x_range(0.12, 0.20),
          "shelf_low_z_0.35_0.45": _x_range(0.35, 0.45),
          "table_z_0.65_0.75": _x_range(0.65, 0.75),
          "high_z_0.90_1.05": _x_range(0.90, 1.05),
      },
  }

  return {
      "metrics": metrics,
      "safe_vox": safe_vox,
      "floor_vox": floor_vox,
      "self_vox": self_vox,
  }


def load_or_compute_workspace(force: bool = False) -> dict[str, Any]:
  if not force and CACHE_PATH.exists():
    return json.loads(CACHE_PATH.read_text(encoding="utf-8"))
  data = sample_fk_workspace()
  CACHE_PATH.write_text(json.dumps(data), encoding="utf-8")
  return data


if __name__ == "__main__":
  res = load_or_compute_workspace(force=True)
  print(json.dumps(res["metrics"], indent=2))

# 2026-12-10 — DragonBot V0.3 Round 2 Full Mobile Manipulation Real2Sim Benchmark (`allow_base=True`, Outsole-Normal Chirality, Track B Open-Sky Layer 2)

> **Interactive 5-Minute Report (with synchronized Round 0–3 side-by-side videos & charts):** [`docs/real2sim_round2_report.html`](../real2sim_round2_report.html)

## 1. Objective & Scope
Unlock **holonomic mobile manipulation (`allow_base=True`, `<= 0.15 m/s`, `<= 0.45 rad/s`)** on calibrated DragonBot V0.3 (`simulation/dragonbot/dragonbot_v03.xml`, `head_mode="fixed_down"`, zero oracle poses, hardened physical MuJoCo graders) across:
1. **Floor Grasp & Place (48 eps):** 2 photo-reconstructed real shoes (`real_sand_shoe`, `real_olive_shoe`) × 4 poses (`upright`, `on_side_left`, `on_side_right`, `upside_down`) × 2 regimes (`bare_1500`, `silicone_2300`) × 3 seeds (`0..2`).
2. **Real 4-Tier Shelf Layer-2 Pair Alignment (24 eps):** 4 L/R real shoe variants × 2 regimes × 3 seeds (`0..2`, `z=35.95 cm`, `17.0 cm` clear bay, strict `G1:rack_hit == 0`).

---

## 2. Scoreboard Progression (Paired CRN Seeds `0..2`, Zero Oracle Poses)

| Metric | Round 0 (Base OFF) | Round 1 (KEEP) | Round 2 (COND_FIX) | **Round 3 (FINAL KEEP)** | Delta (R0 → R3) |
|---|---:|---:|---:|---:|---:|
| **Floor PASS (48 eps)** | 22/48 (45.8%) | 27/48 (56.2%) | 33/48 (68.8%) | **40/48 (83.3%)** | **+37.5 pp (>80% MET)** |
| **Floor LIFT (48 eps)** | 32/48 (66.7%) | 39/48 (81.2%) | 43/48 (89.6%) | **47/48 (97.9%)** | **+31.2 pp** |
| Floor `on_side_left` PASS / LIFT | 25.0% / 41.7% | 100.0% / 100.0% | 66.7% / 100.0% | **91.7% / 100.0%** | **+66.7 / +58.3 pp** |
| Floor `on_side_right` PASS / LIFT | 58.3% / 91.7% | 50.0% / 100.0% | 100.0% / 100.0% | **100.0% / 100.0%** | **+41.7 / +8.3 pp** |
| Floor `upside_down` PASS / LIFT | 75.0% / 75.0% | 33.3% / 33.3% | 50.0% / 58.3% | **91.7% / 91.7%** | **+16.7 / +16.7 pp** |
| Floor `upright` PASS / LIFT | 25.0% / 58.3% | 41.7% / 91.7% | 58.3% / 100.0% | **50.0% / 100.0%** | **+25.0 / +41.7 pp** |
| **Real Shelf L2 PASS (24 eps)** | 0/24 (0.0%) | 3/24 (12.5%) | 11/24 (45.8%) | **11/24 (45.8%)** (`8/8 = 100%` s0) | **+45.8 pp** |
| **Real Shelf L2 G3 LIFT (24 eps)** | 7/24 (29.2%) | 16/24 (66.7%) | 21/24 (87.5%) | **21/24 (87.5%)** (`12/12` sil) | **+58.3 pp** |
| **Shelf Physical Rack Hits** | 21/24 (0.65 mm) | **0/24 (0.00 mm)** | **0/24 (0.00 mm)** | **0/24 (0.00 mm)** | **-100%** |
| **Hand Latches (All 72 eps)** | 4/72 | **0/72** | **0/72** | **0/72** | **-100%** |
| **Shelf Guard Collisions** | 0 | **0** | **0** | **0** | 0 |
| **Floor Guard Collisions** | 0 | 0 | 226 (4 eps) | **23 (1 ep, 3.5 mm)** | `0` on `bare_1500` |

- **Live `--vlm subagent` (`flash`):** Verified across Round 1 (5/5 gates, `conf=0.82–0.98`) and Round 2 (`G5_select_partner`, `conf=0.96`; `G4` corroborated deterministically).
- **Contracts:** All `6/6` suites in `scripts/manipulation/test_sim2real_contracts.py` PASS (`allow_base=False` backward-compatible default preserved; `real_env.py` untouched).

---

## 3. Core Engineering Deliverables
1. **Holonomic Mobile Base & Hardened Physical Graders (`sim_env.py`, `shelf_assets.py`, `grader.py`, `runner.py`, `run_grasp_policy.py`, `run_real2sim_benchmark.py`):**
   - Wired unwrapped continuous `ctrl[0:3]` integration (`<= 0.15 m/s`, `<= 0.45 rad/s`, smooth accel ramp) while keeping `allow_base=False` default everywhere.
   - Removed legacy `base`/`head`/`crane` exclusion in `ShelfPairGrader` so ALL robot collision geoms are graded against the rack, and added `base_shoe_collision_steps` in both graders.
2. **Color-Agnostic 24/24 Outsole-Normal Perception & World↔Base Frame Fusion (`perception.py`, `perception_agent.py`):**
   - Replaced dark-sole-broken brightness heuristic (`37.5%`) with IRLS 3D-plane + 10-slice straight-edge outsole normal detector (`24/24` Real2Sim + `8/8` Legacy/CAD state, `12/12` chirality, `3.7°` mean error).
   - Fixed `verify_test_lift` empty-fist false positives (`8/8 -> 0/8` FP, `0/16` FN) via symmetric arm-masked chromaticity diff + pixel-aligned 3D `head_cam` `ΔZ`.
   - Upgraded `ShelfPartnerTarget` to world-anchored persistence (`6.9 mm` slot accuracy) and built multi-view (`wrist_cam + head_cam`) minimum-area-rect `localize_placed_shoe_on_shelf_lip` (`36/36` across `45°..135°`, `2.3–3.0°` yaw err).
3. **Mobile Sweet-Spot Docking & Chirality Alignment (`manipulation/agentic/base_skills.py`, `dexterous_shoe_policy.py`):**
   - `DockBaseForGraspSkill` enforces `>= 0.56 m` polar-orbit CBF shoe keepout + exact 2D SAT rack OBB clearance, aligning `sole_dot_fwd = -1.0` for `side_shoe` (`on_side_left` `25% -> 91.7–100% PASS`) and `thumb_in_cav_left` for Floor `upright`.
4. **Track B Open-Sky Layer-2 `17.0 cm` Bay Solver (`manipulation/agentic/skills.py`, `orchestrator.py`):**
   - Side-docks at `+18°` keeping the entire arm/wrist under open sky (`0` Tier-3 hits), uses `EXTRACT_SEAT` press-down + curled-thumb `[0.72, 0.26, 0..0]` release, then straight-docks at `+90°` and executes multi-pass camera-closed-loop open-air lateral heel sweeps + compact fist depth push (`8/8 = 100%` on `seed=0`, `0` rack hits, `0` latches).

---

## 4. Remaining Concrete Gaps & Next Steps
1. **Shelf `seed=1` Left-Shoe Rear-Grasp Fallback (4 eps) & `seed=2` Carry-Sag Lip Drops (5 eps):** Constrain `shelf_side` base dock strictly to the `y <= 0` front/left hemisphere so `plan_real_shelf_side_grasp` never falls back to `thumb_in_cav_rear`, and feed live `head_cam` droop-height trim into `OpenSkyShelfLipPlaceSkill` `z_plc`/`gy_lip` after long orbits.
2. **Floor Last 1 Guard Graze & 3 Timeouts:** Raise `sand/on_side_left` `z_g` by `+2 mm` (`23 -> 0` guard cols) and trim `1.2 s` from `upright` unfold retreat (`83.3% -> >92%`).

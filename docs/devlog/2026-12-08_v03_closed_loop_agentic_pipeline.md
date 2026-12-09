# 2026-12-08 — DragonBot V0.3 Closed-Loop Agentic Manipulation Pipeline & Multi-Layer Shelf Shoe-Pair Arrangement

## Summary
Upgraded DragonBot V0.3 (`simulation/dragonbot/dragonbot_v03.xml`, `nq=27, nu=18`) with a **sim-verified, backward-compatible Closed-Loop Agentic Manipulation Pipeline** (`manipulation/agentic/`) under the unified `GraspPolicy` contract (`run_grasp_policy.py --robot v03 --policy agentic`), plus a **3-Layer Wooden Shoe-Rack Pair Arrangement Subtask** (`--shelf-pair`), strictly in simulation (zero real hardware actuation).

## 1. DragonBot V0.3 Stack Wiring (Backward-Compatible with V0.2)
- **`manipulation/api.py`, `collision_guard.py`, `hand_physics.py`, `sim_env.py`, `real_env.py`, `runner.py`, `strategy_policy.py`:**
  - Added `robot_version="v02" | "v03"` and `head_mode="fixed_down" | "active"` (supporting both the user's simplified **fixed downward neck `pan=0°, tilt=+65°`** — which centers the entire `[0.48, 0.74] × [-0.20, +0.20]` floor workspace at `(320, 311)` AND sees all 3 tiers of the front-left shoe rack — and **active 2-DOF pan-tilt tracking** via `compute_head_pan_tilt_for_target()`).
  - Resolved hand actuator IDs dynamically via `find_hand_actuator_ids(model)` (`9..15` on V0.2 vs `11..17` on V0.3) and split `SimDragonbotEnv` camera vs. hand motor RNG streams for strict Common Random Numbers (CRN).
  - Updated `scripts/manipulation/test_sim2real_contracts.py` to verify both V0.2 and V0.3 (`ALL PASS`, `0` self-collisions).

## 2. Closed-Loop Agentic Architecture (`manipulation/agentic/`)
- **Time-Bounded Atomic Skills (`manipulation/agentic/skills.py`):** 10 steppable skills (`aim_head_cam`, `look_and_scan`, `move_pregrasp`, `micro_nudge`, `descend_contact_watch`, `admittance_close`, `test_lift_check`, `lift_hold_place`, `place_on_shelf`, `recover_local`) returning compact `SkillResult(status, reason, duration_s, metrics, snapshot_paths)` while wrapping our verified `DragonbotCollisionGuard`, `DexterousShoePolicy` planners, and 20 Hz proportional current-admittance controller.
- **Context-Efficient Multimodal Perception (`manipulation/agentic/perception_agent.py`):** Emits compact `<= 143 tokens/gate` JSON `GateSituation` summaries (`~448–660` total tokens/episode), with adaptive 2D clutter clustering + negated-clause-aware language target selection, multi-view RGB-silhouette fallback for 80–90% transparent PET depth dropouts, full arm+hand link-segment FK exclusion (`link_2..link_6` + `hand_*` in both 3D clouds and `base_cam` RGB masks), Gate 2 close-up alignment delta, Gate 4 tactile+visual 4 cm test-lift verification (catching empty-fist palm-stop self-stall), zero-oracle Layer 2 shelf partner shoe localization (`localize_shelf_partner`), and **closed-loop live in-hand shoe orientation estimation** (`estimate_in_hand_shoe_pose`) before shelf placement.
- **5-Gate Closed-Loop Orchestrator (`manipulation/agentic/orchestrator.py`):** `G1 Active Scene Grounding -> G2 Pre-Grasp Alignment Micro-Nudge -> G3 Contact-Guarded Descent & Admittance Close -> G4 4 cm Test-Lift Check -> G5 Lift/Hold/Place (or Multi-Layer Shelf Pair Alignment with wide-pregrasp constant-pitch vertical collar exit)`, logging replayable `logs/agentic/<run_id>/gate_log.json` and annotated keyframes.

## 3. 144-Episode Head-to-Head Verification on DragonBot V0.3 (`logs/agentic/scoreboard_v03_agentic.json`)

| Suite | Policy | Episodes | PASS | LIFT (G3) | Collisions | Latches | Mean Time | Max Gate Tokens |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| **Standard V0.3** (`bare_1500` + `silicone_2300`, 12 cells incl. 6 CAD shoes) | `dexterous` (open-loop) | 48 | `28/48 (58.3%)` | `41/48 (85.4%)` | `5` | `0` | `41.5 s` | — |
| **Standard V0.3** (`bare_1500` + `silicone_2300`, 12 cells incl. 6 CAD shoes) | **`agentic` (`fixed_down`)** | 48 | `27/48 (56.3%)` (`silicone_2300` **`14/24 (58.3%)` vs `12/24`**) | **`41/48 (85.4%)`** | **`0`** | **`0`** | `42.5 s` | `134` (`448` total) |
| **Adversarial Overall** (A1–A4 combined) | `dexterous` (open-loop) | 17 | `6/17 (35.3%)` | `8/17 (47.1%)` | `7` | `0` | `42.8 s` | — |
| **Adversarial Overall** (A1–A4 combined) | **`agentic` (`fixed_down`)** | 17 | **`9/17 (52.9%, +17.6 pp)`** | **`15/17 (88.2%, +41.2 pp)`** | **`0`** | **`0`** | `42.8 s` | `143` (`488` total) |
| ↳ *A1. `±15–25 mm` Loc/Calib Bias* | `dexterous` → **`agentic`** | 5 | `20%` → **`40%`** | `20%` → **`100%`** (`5/5` lifts, `6` nudges) | `0` → **`0`** | `0` | `42.6 s` | `142` |
| ↳ *A2. `80–90%` PET Depth Dropout* | `dexterous` → **`agentic`** | 4 | `75%` → **`75%`** | `100%` → **`100%`** | `7` → **`0`** | `0` | `43.2 s` | `138` |
| ↳ *A3. `2–4 cm / 15°` Mid-Shift* | `dexterous` → **`agentic`** | 4 | `50%` → **`75%`** | `75%` → **`75%`** (`3` nudges) | `0` → **`0`** | `0` | `42.8 s` | `143` |
| ↳ *A4. Multi-Object Clutter + Lang* | `dexterous` → **`agentic`** | 4 | `0%` → **`25%`** | `0%` → **`75%`** (`3/4` target lifts) | `0` → **`0`** | `0` | `42.9 s` | `136` |
| **3-Layer Shelf Pair Arrangement** (`fixed_down`) | **`agentic` (`fixed_down`)** | 7 | **`3/7 (42.9%)`** | **`4/7 (57.1%)`** | **`0`** | **`0`** | `52.6 s` | `138` (`dx=15.0cm, dy=1.7cm, yaw=15.4°`) |
| **3-Layer Shelf Pair Arrangement** (`active` pan-tilt) | **`agentic` (`active`)** | 7 | **`4/7 (57.1%)`** (`4/4` lifted placed!) | **`4/7 (57.1%)`** | **`0`** | **`0`** | `52.7 s` | `137` (`dx=14.0cm, dy=1.7cm, yaw=9.2°`) |

### Key Takeaways
- **Fixed Downward Neck (`pan=0°, tilt=+65°`) vs. Active 2-DOF Pan-Tilt:** `fixed_down` covers 100% of the floor sweet spot cleanly (`0` pan-tilt calibration overhead, `3/7` shelf pair PASS, `yaw=15.4°`). On off-axis multi-layer shelves (`y=+0.50 m`, ~50° left), **`active` pan-tilt** centers Layer 2 in FOV and cuts mean pair yaw error nearly in half (**`9.2°`** vs `15.4°`), jumping shelf arrangement to **`4/7 (57.1%)` PASS (`100%` of lifted shoes cleanly aligned on Layer 2, down to `1.6°–2.7°` yaw err!)**.
- **Closed-Loop In-Hand Shoe Pose + Constant-Pitch Vertical Collar Exit:** Compliant 5-finger grasps twist shoes `15–35°` in-hand during lift; estimating live in-hand shoe yaw from `head_cam` at `q_lift` (`estimate_in_hand_shoe_pose`) + holding constant `R_plc` pitch with wide-pregrasp `thumb_abd` during vertical collar exit eliminated shelf thumb-hook drag and cut pair yaw error from `38°` to `1.6°–15.2°`.
- **Zero Collisions Across All 79 Agentic Episodes:** `0` collisions and `0` latches across standard, adversarial, and multi-layer shelf trials (vs `12` collisions for open-loop `dexterous`).
- **Multi-view MP4 videos saved in `logs/agentic/videos/`** covering standard, adversarial A1–A4, and 3-layer shelf pair arrangement (`fixed_down` & `active`).

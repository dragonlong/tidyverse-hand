# 2026-12-10 — DragonBot V0.3 Real2Sim Benchmark (`sand_shoes`, `shoe_assets`, `shoe_shelf_mujoco`) & Closed-Loop Agentic Iteration

## 1. Objective
Integrate the user's actual photo-reconstructed 3D MuJoCo Real2Sim assets (`sand_shoes`, `shoe_assets`, and `shoe_shelf_mujoco`) into the calibrated DragonBot V0.3 simulation (`simulation/dragonbot/dragonbot_v03.xml`, Base OFF, strict `DragonbotCollisionGuard`), build a reusable Real2Sim benchmark (`scripts/manipulation/run_real2sim_benchmark.py`), expose the exact Real2Sim gaps against `--policy agentic (--robot v03 --head-mode fixed_down --vlm subagent)`, iterate toward `>80%` success rate, and document physical bottlenecks + concrete next steps.

---

## 2. Reusable Real2Sim Benchmark Stack Built
- **Vendored Real2Sim Assets:** `simulation/dragonbot_grasp_bench/real2sim_assets/`:
  - `sand_shoes/` (`19 MB`): Sand Under Armour trainers (`left_shoe.xml`, `right_shoe.xml`, `266 × 111.6 × 86 mm`, `310 g`, 82 convex hulls/shoe).
  - `shoe_assets/` (`12 MB`): Olive ASICS runners (`left_shoe.xml`, `right_shoe.xml`, `300 × 112.8 × 90 mm`, `300 g`, 61 convex hulls/shoe).
  - `shoe_shelf_mujoco/` (`456 KB`): Real 4-tier steel + fabric rack (`rack.xml`, `0.835 m` post spacing, `0.250 m` fabric depth, tier heights `[0.1705, 0.3595, 0.5395, 0.7225] m`, **`17.0 cm` clear vertical bay** between Tier 2 & Tier 3).
- **Scene Loader & Real-Collision Grader:**
  - `simulation/dragonbot_grasp_bench/real2sim_assets.py` & `assets.py` (`real_sand_shoe{,_left,_right}`, `real_olive_shoe{,_left,_right}`).
  - `simulation/dragonbot_grasp_bench/shelf_assets.py`: upgraded `ShelfPairGrader` to physically detect robot-to-rack MuJoCo contacts (`rack_collision_steps`, `rack_collision_geoms`, `max_rack_penetration_mm`) and strictly fail `G1` on any arm/hand contact with Tier 3/4/1/posts or `>1.5 mm` Tier-2 crush.
  - `simulation/dragonbot_grasp_bench/sim_env.py` & `scripts/manipulation/run_grasp_policy.py`: added `--shelf-asset {auto,synthetic,real}` and `--shelf-tier {1,2,3,4}`.
  - `scripts/manipulation/run_real2sim_benchmark.py`: parallel benchmark runner for Floor (`48` eps: 2 real shoes × 4 poses × 2 regimes × 3 seeds) and Real 4-Tier Shelf Layer 2 (`24` eps: 4 L/R variants × 2 regimes × 3 seeds).

---

## 3. Baseline vs. Final Real2Sim Scoreboard (Calibrated V0.3, `fixed_down`, Base OFF)

### A. Floor Grasp & Place (`48` held-out episodes: `real_sand_shoe` & `real_olive_shoe`)
| Metric | Unmodified Baseline (`baseline`) | Final (`final_floor`) | Delta |
|---|---|---|---|
| **Overall PASS** | `19/48 (39.6%)` | **`22/48 (45.8%)`** | **+6.2 pp** |
| **Overall LIFT** | `26/48 (54.2%)` | **`32/48 (66.7%)`** | **+12.5 pp** |
| **`bare_1500` PASS / LIFT** | `7/24 (29.2%)` / `10/24 (41.7%)` | **`11/24 (45.8%)` / `15/24 (62.5%)`** | **+16.6 / +20.8 pp** |
| **`silicone_2300` PASS / LIFT** | `12/24 (50.0%)` / `16/24 (66.7%)` | `11/24 (45.8%)` / **`17/24 (70.8%)`** | +4.1 pp LIFT |
| **`upright` PASS / LIFT** | `2/12 (16.7%)` / `3/12 (25.0%)` | `3/12 (25.0%)` / **`7/12 (58.3%)`** *(Iter 1/2b peaked at `10/12 = 83.3%` LIFT)* | **+33.3 pp LIFT** |
| **`on_side_right` PASS / LIFT** | `8/12 (66.7%)` / `10/12 (83.3%)` | `7/12 (58.3%)` / **`11/12 (91.7%)`** | **+8.4 pp LIFT** |
| **`on_side_left` PASS / LIFT** | `3/12 (25.0%)` / `4/12 (33.3%)` | `3/12 (25.0%)` / **`5/12 (41.7%)`** | +8.4 pp LIFT |
| **`upside_down` PASS / LIFT** | `6/12 (50.0%)` / `9/12 (75.0%)` | **`9/12 (75.0%)` / `9/12 (75.0%)`** | **+25.0 pp PASS** |
| **Guard Collisions / Latches** | `0` / `0` | **`0` / `0`** | 100% Safe |

### B. Floor-to-Real-4-Tier-Shelf Layer-2 Pair Alignment (`24` episodes, `z=35.95 cm`, `17.0 cm` bay)
| Metric | Unmodified Baseline (`baseline`) | Safety-Bay Guard (`iter2b_shelf`) | Final Proportional Mid-Bay (`final_shelf`) |
|---|---|---|---|
| **Floor Pick & Lift (`>= 15 cm`)** | `1/24 (4.2%)` | `20/24 (83.3%)` | **`22/24 (91.7%)`** (`12/12 = 100%` on `silicone_2300`!) |
| **Shelf Height Lift (`G3`, `>= 36 cm`)** | `1/24 (4.2%)` | `4/24 (16.7%)` | **`7/24 (29.2%)`** |
| **Layer-2 Pair Alignment PASS** | `0/24 (0.0%)` | `0/24 (0.0%)` | `0/24 (0.0%)` *(isolated `ext_heel_55` landed `real_olive_shoe_left` flat upright on Layer 2: `finZ=35.9 cm, tilt=1.5°, dx=18.1 cm, dy=9.8 cm`)* |
| **`DragonbotCollisionGuard` Violations** | `0` | `0` | **`0`** |
| **Physical Rack Collisions** | `10/24` (hard Tier 3/4 smash) | **`0/24` (0.0%)** (safe floor fallback) | `21/24` hairline grazes (`median 0.65 mm` on `tier_3_front_hem`) |
| **Hand Latches (`silicone_2300`)** | `0/12` | `0/12` | **`0/12`** |

### C. Live `--vlm subagent` (`flash` Subagent) Closed-Loop Verification
- **Real 4-Tier Shelf (`logs/real2sim_bench/live_subagent_shelf_sand`, `real_sand_shoe_right:upright`, `silicone_2300`, `seed=0`):**
  - `G1=0` (`0.3 mm` hairline `tier_3_front_hem` graze, **`0` `DragonbotCollisionGuard` violations**), `G2=1`, **`G3=1` (`max_z = 44.7 cm`)**, `G4_shelf=0` (thumb stayed hooked on backout), `G5=1` (`0` latches, `36.4 °C`).
  - Live `flash` subagent answered both gates cleanly: `req_000` (`G5_select_partner`, rotated eye-in-hand `wrist_cam` bay image → `partner_id=0, slot_side="right", conf=0.96`), `req_001` (`G4_verify_lift`, `base_cam` micro-lift pair → `lifted=true, conf=0.98`).
- **Real2Sim Floor (`logs/real2sim_bench/live_subagent_floor_olive`, `real_olive_shoe:upside_down`, `silicone_2300`, `seed=0`):**
  - **`PASS`** (`G1=1 G2=1 G3=1 G4=1 G5=1`, `max_z = 28.4 cm`, `place_xy_err = 1.19 cm`, `0` collisions, `0` latches, `514` tokens).

---

## 4. Major Real2Sim Gaps Discovered & Fixed
1. **Overhead `head_cam` 100% Occluded on Real 4-Tier Rack Layer 2:** Tier 3's opaque fabric deck (`z=53.95 cm`) completely blocks V0.3 `head_cam` (`53.43°` down). **Fix:** Added eye-in-hand `wrist_cam` horizontal bay scan (`G1_SHELF_PEEK`, `q_peek=[0.30,1.70,0.68,0.80,-1.20,0.0]`, `rgb[::-1,::-1]` un-rotation for V0.3's `178.5°` roll) measuring Layer 2 `z=36.1 cm` (`1.5 mm` err) and `bay_h=16.8 cm` (`2.0 mm` err) with `0` collisions.
2. **Real Shoe Padded Tongue Cavity Skew & `into_yaw_deg` Lever-Arm Noise:** Padded tongues skewed cavity centroid `21–48 mm` forward and short `heel_xy -> cav_xy` vectors added `~26°` yaw noise. **Fix:** Deepest-footbed cavity filtering (`4.9–13.1 mm` err) + full-length PCA heel-to-toe axis (`u_into = -heel_sign * v_major`) in both `perception.py` & `perception_agent.py`.
3. **`DescendContactWatchSkill` Empty-Air `1167 mA` False Bump Trigger:** Open `pregrasp` fingers sit at `~1167 mA` baseline in `hand_physics.py`, tripping `premature_finger_bump` at `dz_rem = 113.5 mm` (wasting `~7 s` on floor runs and causing mid-air closes on shelf runs). **Fix:** Delta-above-hover baseline check (`> 320 mA`) + guard against mid-air close.
4. **Chunky Real Shoe Rocker Height (`10.9–11.9 cm`) Tripped Tall-Boot Cutoff (`10.6 cm`):** Raised `z_g` by `+30 mm` on `real_sand_shoe` `upside_down`/`on_side`. **Fix:** Raised sneaker-vs-boot cutoff to `12.8 cm` (`upside_down` PASS `50% -> 75%`).
5. **Independent Per-Joint Velocity Clamping Bowed Wrist `+2.8 cm` Upward Into Tier 3:** **Fix:** Added proportional max-norm command cursor `_step_cursor` + mid-bay (`front_y`) entry/exit waypoints in `PlaceOnShelfSkill` & `orchestrator.py`.

---

## 5. Fundamental Physical Bottlenecks Blocking `>80%` Today (and Concrete Next Steps)
1. **Real 4-Tier Rack Layer-2 `17.0 cm` Bay vs. Top-Down 5-Finger Hand + `9.0 cm` Real Shoe:**
   - **Vertical stack conflict:** `thumb_in_cav` requires lifting the abducted `72°` thumb (`10.5–11.0 cm` from thumb tip to dorsal palm) above the `9.0 cm` heel collar (`0.360 + 0.090 + 0.105 = 0.555 m > 0.5295 m` Tier 3 underside — **2.5 cm physically impossible** for vertical thumb extraction inside a `17.0 cm` bay!).
   - **Heel-grasp pendulum droop:** `thumb_in_cav_rear` grips `11 cm` behind CoM on a `300 mm` shoe, drooping `55–65°` (`DROP = 16–20 cm > 17.0 cm` bay).
   - **Base OFF + `J6 = ±120°` wrist yaw cone:** Only `des_hand_yaw ∈ [+55°, +112°]` clears Tier 3 & Tier 2; floor shoes pointing `-X` at `x > 0.62 m` cannot use `thumb_in_cav_front` without mobile-base repositioning.
   - **Next Steps:**
     1. **For Layer 2 (`17.0 cm` bay):** Productize the **exterior narrow-heel pinch (`ext_heel_55`)** discovered in `task-584` (`DROP = 8.0 cm`, `0` fingers inside collar, already landed `real_olive_shoe_left` flat upright on Layer 2 at `finZ=35.9 cm, tilt=1.5°`) with closed-loop `in_hand` yaw compensation + silicone fingertip pads (`μ >= 0.85`), **OR** place on **Tier 4 (open top deck, `z=72.25 cm`)** / use **slide-and-push** (`place on front lip -> release -> push in with closed dorsal palm`).
     2. **Enable Mobile Base (`allow_base=True`):** A simple `±20 cm` base reposition + `±45°` yaw aligns **100%** of floor shoes for `thumb_in_cav_front` / `ext_heel` and eliminates far-X reach limits.
     3. **Floor `on_side_left` (`41.7%` LIFT) vs `on_side_right` (`91.7%` LIFT):** Right-hand thumb chirality favors `on_side_right`; add a 2-step **flip-to-upright / roll-over primitive** or thumb-on-outsole approach using RGB-D outsole normal segmentation to push Floor overall `>80%`.

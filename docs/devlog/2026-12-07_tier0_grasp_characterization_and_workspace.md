# 2026-12-07 — Tier 0 Real-Hardware Grasp Characterization, 3D Operating Range Explorer & Sim-to-Real Benchmark Spec

## 1. Objective
Validate whether DragonBot V0.2's newly calibrated kinematics (`T_base_yam` `1.87 mm` RMS) and 3-camera RGB-D hand-eye extrinsics (`head_cam`, `wrist_cam`, `base_cam`) transfer cleanly to real-world stationary floor manipulation (**Base OFF**), map the exact 3D collision-free operating envelope in MuJoCo Studio, characterize Aero Hand Open's grasp mechanics under real contact, and define a verifiable close-to-real benchmark & API for systematic grasping strategy / policy exploration.

---

## 2. Interactive 3D Operating Range Explorer (`simulation/dragonbot_workspace/`)
Built a 10,000-pose Monte Carlo workspace mapper (`workspace_map.py` → `workspace_cache.json`) evaluated against `DragonbotCollisionGuard` (`floor_clearance = 15 mm`, `self_margin = 15 mm`, including `wrist_d435_col`) and an interactive MuJoCo Studio Web panel (`sim_plugin.py` / `viewer_plugin.py`):

| Height Band (Base Frame) | Safe Forward `x` Reach (`|y| <= 0.15 m`) | Distance Ahead of Front Bumper (`x = +0.275 m`) | Notes |
|---|---|---|---|
| **Floor shoe (`z = 4–10 cm`)** | **`[0.469, 0.740] m`** | `19.4 – 46.5 cm` | **Recommended floor sweet spot: `x ∈ [0.54, 0.70] m, |y| <= 0.14 m`** |
| **Water bottle (`z = 12–20 cm`)** | `[0.331, 0.838] m` | `5.6 – 56.3 cm` | Comfortable for 90°-roll side/diagonal wrap |
| **Low shoe shelf (`z = 35–45 cm`)** | `[0.278, 0.888] m` | `0.3 – 61.3 cm` | Widest forward envelope |
| **Desk / table (`z = 65–75 cm`)** | `[0.005, 0.873] m` | — | Reaches over front deck cleanly |
| **High shelf (`z = 90–105 cm`)** | `[0.005, 0.751] m` | — | Overhead clearance band |

- **Shoulder center:** `[+0.1353, +0.0162, +0.4894] m`, max kinematic radius **`0.837 m`**.
- **Voxel breakdown (`45 mm` grid, 10k samples):** `3,866` safe, `245` floor-cut, `2,525` self-collision cut.
- **Mandatory unfold transit:** Direct `home [0..0] -> ready` clips `wrist_d435_col <-> yam_link2_col` (`1.1–4.5 mm`); every script now transits via `unfold = [0.0, 0.80, 0.85, 0.0, 0.0, 0.0]`.

---

## 3. Aero Hand Open Empirical Characterization (`logs/tier0/hand_calib/`)
- Verified exact 7-actuator telemetry map from Robot-PC `AeroHandConstants`:
  `[0] thumb_abd (0..100°)`, `[1] thumb_cmc (0..104.1°)`, `[2] thumb_mcp_ip (-15.3..247.2°)`, `[3] index (0..288.2°)`, `[4] middle (0..288.2°)`, `[5] ring (0..288.2°)`, `[6] pinky (0..288.2°)`.
- **Thumb CMC Hard Stop Discovered (`empty` → fixed in `empty_v2`):** `JointsToActuationsModel` couples `thumb_abd` into `act[1]` (`24.2°` already at `thumb_abd = 88°`), hitting a physical stop around `~40°` (`1015–1814 mA` in empty air). Capping `thumb_abd <= 74°` and `thumb_cmc_flex <= 15°` keeps `act[1] <= 33°` (`70–165 mA`) while driving full opposition via `thumb_mcp + thumb_ip` (`act[2]`).
- **Measured Empty Return-Spring Load (`hand_sweep_empty_v2.json`, 0 faults, `T <= 29 °C`):**
  - `open (0%)`: `<= 81 mA`
  - `power_wrap 30%`: `314–438 mA`
  - `power_wrap 55%`: `388–572 mA`
  - `power_wrap 75%`: `580–899 mA`
  - `power_wrap 90%`: `651–1069 mA`

---

## 4. Real-Hardware Manipulation Trials (Base OFF, `scripts/manipulation/tier0_characterize.py`)
### A. Water Bottle (`~520 g` full Kirkland 500 mL PET, `logs/tier0/bottle_test/`)
- Progressed from top-down pinch (`bottle_grasp1..2`) to 90°-wrist-roll side/diagonal L-mitt wraps (`bottle_side_grasp1..10`).
- Resolved single-view `base_cam` front-rim `-3.3 cm` X bias by adding `+r` cylinder radius, verified 1-to-1 against real overhead photos with top-down MuJoCo renders (`sim_topdown_grasp9.png`, `sim_grasp10_*.png`).
- **`bottle_side_grasp10`:** Zero-bump L-mitt wrap (`thumb_abd = 39.6 mA` steady, `act = [72.1, 28.1, 170.0, 225.2, 223.4, 214.5, 196.9]°`, `mean_abs_ma = [39.6, 74.8, 616.2, 838.5, 856.0, 925.0, 1385.8] mA`, `T = 31–32 °C`). On vertical lift, the slick `520 g` PET bottle slid downward through the fingertips (Pinky dropped `1385.8 → 692.1 mA`).

### B. Olive ASICS Running Shoe (`~280 g`, 25 cm, `logs/tier0/shoe_test/`)
- Top-down `wrist_cam` D435 scans (`shoe_obs`, `0.60 m` overhead, `91.2%` valid depth) localized the shoe collar cavity (`z_std = 1.3–8.8 mm`), heel rim (`z = 8.4 cm`), and toe (`z_std = 0.9 mm`).
- **`shoe_collar_grasp1` (`grasp_pt = [0.612, -0.048, 0.060]`):** Closed to `46–63%` curl (`mean_abs_ma`: Thumb `1207.7 mA`, Middle `1399.5 mA`, Ring `1116.7 mA`), firmly engaged and rotated the shoe `~45°` / dragged `~12 cm`, then slipped on vertical lift (`Middle 1399.5 → 437.1 mA`, `Thumb 1207.7 → 609.9 mA`).
- **`shoe_collar_grasp2` (`grasp_pt = [0.533, -0.038, 0.062]`, deeper `--min-curl 0.78` J-hook + wrist scoop):** Rigid heel-cup resistance drove Middle (`act[4]`) to `2096.2 mA` (Ring `1940.2 mA`), tripping the Robot-PC `1500 mA / 0.8 s` bridge overcurrent latch (`latched: true`, auto-opened cleanly, `T = 31 °C`).

---

## 5. Root-Cause Diagnosis: Why All Real Lifts Failed Despite mm Calibration
1. **Return-spring overhead vs. `1500 mA` bridge latch:** Empty springs already draw `750–1070 mA` at `75–90%` curl (`60–80%` of the bridge's `1500 mA` safety latch), leaving very little net clamping margin before tripping.
2. **High position-servo stiffness on rigid contact:** A `1.5–3%` slider increment on a rigid heel cup or bottle wall swings current by `1000+ mA` (tripping the `1500 mA` latch), whereas backing off `1.5%` unloads tension down to `~160–240 mA`. We need net-current / torque-limited grasping (`2200–2500 mA` soft cap with thermal `< 50 °C` guard — max observed temperature was only `32 °C`) rather than pure open-loop position stepping.
3. **Low fingertip friction (`μ ≈ 0.25–0.35`) & no closed-loop slip keeper during lift:** Especially severe on a `520 g` smooth PET bottle without a rim/lip; thin silicone fingertip pads (`2–3×` friction) plus closed-loop re-tightening during lift are high-leverage fixes.
4. **Old `dragonbot_shoe_tidy` sim hid these physics:** It modeled a `90 g` shoe with `friction = 1.25`, oracle poses, and no return-spring current budget.

---

## 6. Safe Shutdown & Next-Session Handoff
- Parked YAM smoothly to `[0..0]` and stopped all Robot-PC stacks (`start_dragonbot_mac.sh --stop`, `start_cameras_mac.sh --stop`).
- Authored [`docs/SIM2REAL_BENCHMARK_SPEC.md`](../SIM2REAL_BENCHMARK_SPEC.md) defining a unified Sim/Real API (`DragonbotManipEnv` / `GraspPolicy`), a close-to-real multi-object/multi-state MuJoCo benchmark (`dragonbot_grasp_bench`), and a copy-paste prompt for the next exploration session.

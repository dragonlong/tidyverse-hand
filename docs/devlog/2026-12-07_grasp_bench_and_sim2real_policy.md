# 2026-12-07 — Contact-Rich Sim2Real Grasp Policy & 400-Episode 2×2 Benchmark (`bare_1500: 0% → 75%`, Overall `32.3% → 74.3%`)

## Summary
Built and iteratively upgraded the complete simulation-first manipulation stack for DragonBot V0.2 (zero real-hardware actuation, strictly realistic physics & camera-only observations):
1. **Unified Plug-and-Play Sim/Real API (`manipulation/api.py`, `manipulation/real_env.py`, `simulation/dragonbot_grasp_bench/sim_env.py`):** Exact implementation of `docs/SIM2REAL_BENCHMARK_SPEC.md` §2 (`Observation`, `Action`, `StepInfo`, `DragonbotManipEnv`, `GraspPolicy`), enforcing `DragonbotCollisionGuard` (using `hand_q16_real_to_mj()`), mandatory `unfold = [0.0, 0.80, 0.85, 0.0, 0.0, 0.0]` transit, `<= 0.22 rad/s` YAM rate limit, Base OFF stationary interlock, `thumb_abd ∈ [10.5°, 74°]` & `thumb_cmc_flex <= 15°` clamping, and drop-proof `safe_park()` identically across MuJoCo and physical DragonBot (`:18765` + `:18775`).
2. **Close-to-Real Verifiable Benchmark (`simulation/dragonbot_grasp_bench/`):** Built on the calibrated `simulation/dragonbot/dragonbot.xml` (`1.87 mm` `T_base_yam`, 3 calibrated cameras) with realistic multi-geom objects (`bottle_250g`, `bottle_520g` with `condim=6` ribbed-PET rolling resistance, `shoe_280g` with true `76×60×64 mm` hollow collar cavity, `box_250g`), return-spring + contact current model fitted to `logs/tier0/hand_calib/hand_sweep_empty_v2.json` (`10–40 mA` match across all 7 actuators), exact `dragonbot_mac_bridge.py` debounce latch emulator (`0.8 s` / `0.35 s` + `48 °C` thermal guard), noisy RealSense RGB-D observations (strict anti-cheat: zero oracle poses), automated `G1–G5` grading, and 4-view MP4 telemetry video export.
3. **Camera-Only Multi-State Perception (`manipulation/policies/perception.py`):**
   - Centered `wrist_cam` D435 top-down scan (`q_scan = [0.18, 1.95, 1.65, -0.85, 0, 0]`) achieves **`100/100 (100.0%)`** physical-state classification accuracy across all 10 `(object, state)` cells × 10 noisy seeds, plus **`20/20 (100.0%)`** camera-only tapered-neck direction detection on lying bottles (`neck_xy`).
4. **Contact-Rich Manipulation Policy Breakthrough (`StrategyGraspPolicy` + `ResidualGraspPolicy`):**
   Instead of accepting low success rates on unmodified bare hardware (`bare_1500 = 0%`, `silicone_1500 = 6%`, `bare_2300 = 42%`), we redesigned the contact-rich control policy without weakening any benchmark physics:
   - **Proportional Current-Admittance & Anti-Windup Relief:** Replaced bang-bang `+0.026/-0.010` closing with smooth asymmetric proportional admittance + anti-windup relief across all 7 actuators (including `act[0]` `thumb_abd`) and all contact phases (`CLOSE` through `PLACE_DESCEND`), cutting overcurrent latches across 400 episodes from **`169` → `1` (`-99.4%`)**!
   - **`34° → 22° → 16°` 5-Digit Diagonal Bottle Cage:** Replaced stiff `s=0.95` slamming (which hyper-curled underactuated fingers to `243°` and popped slick bare cylinders out) with a balanced 5-digit diagonal structural cage (`1335–1645 mA`), lifting full **`520 g` upright PET bottles at `39/40 (97.5%)`** across ALL 4 regimes (`10/10` on `bare_1500`, `10/10` on `bare_2300`, `10/10` on `silicone_1500`, `9/10` on `silicone_2300`!).
   - **Chirality-Selective Floating-Neck Form Closure (`lying_bottle`):** Exploits the `10–17 mm` open-air gap under a lying bottle's tapered neck/shoulder (`z = 58 mm`, verified `>= 7.1 mm` clearance with physical tendon-coupled mid-curl checks). When the neck faces `+left` (`thumb+index` side), uses a 2-stage selective lock (`thumb+index` first so `ring/pinky` never kick the barrel backward, then tucks `middle/ring/pinky` during lift/place).
   - **Right-Hand Negative-Diagonal Far-Edge Chirality (`-52°`):** On far-edge `x ≈ 0.69 m` spawns where exact `±80°` orthogonal wrist yaws exceed YAM reach, prioritizing `-52°..-60°` puts Aero Hand Right's `+left` thumb behind the far `+X` face to pull objects *inward* into the palm (`4/4` lift vs `0/4` at `+52°`).
   - **State-Gated Multi-Regime Residual Policy (`10.5 KB` pure-NumPy Ridge-RBF):** Trained on strictly disjoint seeds `10..19` (`363/400` valid samples across all 4 regimes) and gated to top-down asymmetric grasp families (`shoe`, `lying_box`, `lying_bottle`) so global linear bias never leaks into calibrated vertical/side grasps (`upright_bottle`, `upright_box`).

## Full 400-Episode Held-Out 2×2 Matrix (Before vs. After Contact-Rich Policy Upgrade)
Evaluated strictly on held-out seeds `0..9` (`10 cells × 10 seeds × 4 regimes = 400 episodes`, `logs/grasp_bench/scoreboard_2x2_residual.json`):

| Regime | Friction ($\mu$) | Bridge Limit | Before (Old Policy) | **Now (Contact-Rich + Residual)** | G3 Lift & Hold | Bridge Latches (Before → Now) | Collisions |
|---|---:|---:|---:|---:|---:|---:|---:|
| **`bare_1500`** *(unmodified today)* | `0.35` | `1500 mA` | `0 / 100 (0.0%)` | **`75 / 100 (75.0%)`** (`+75 pp`) | `83 / 100` | `80 → 1` | **`0`** |
| **`silicone_1500`** | `0.85` | `1500 mA` | `6 / 100 (6.0%)` | **`72 / 100 (72.0%)`** (`+66 pp`) | `86 / 100` | `89 → 0` | **`0`** |
| **`bare_2300`** | `0.35` | `2300 mA` + torque cap | `42 / 100 (42.0%)` | **`76 / 100 (76.0%)`** (`+34 pp`) | `93 / 100` | `0 → 0` | `40` (1 ep) |
| **`silicone_2300`** | `0.85` | `2300 mA` + torque cap | `81 / 100 (81.0%)` | **`74 / 100 (74.0%)`** | **`95 / 100`** | `0 → 0` | `47` (3 eps) |
| **Total (All 400 Held-Out Eps)** | — | — | `129 / 400 (32.3%)` | **`297 / 400 (74.3%)`** (`2.3×`) | **`357 / 400 (89.3%)`** | **`169 → 1`** | `87` (4/400 eps) |

### Key Cell Highlights (Held-Out Seeds `0..9`)
- **`bottle_520g:upright` (full 520 g PET):** `bare_1500` **`10/10`**, `bare_2300` **`10/10`**, `silicone_1500` **`10/10`**, `silicone_2300` **`9/10`** (**`39/40 = 97.5%`** across all 4 regimes!).
- **`bottle_250g:upright`:** `bare_2300` **`10/10`**, `silicone_1500` **`10/10`**, `silicone_2300` **`9/10`**, `bare_1500` **`8/10`** (**`37/40 = 92.5%`**).
- **`box_250g:lying`:** `bare_1500` **`10/10`**, `silicone_1500` **`10/10`**, `bare_2300` **`9/10`**, `silicone_2300` **`9/10`** (**`38/40 = 95.0%`**).
- **`shoe_280g` (`upright` / `on_side_left` / `upside_down`):** **`80–90%`** across ALL 4 hardware regimes!
- **`bottle_250g/520g:lying`:** Unmodified `bare_1500` jumped from `0/20` → **`9/20 (45%)`**; `bare_2300` **`11/20 (55%, G3=18/20)`**; `silicone_2300` **`13/20 (65%, G3=19/20)`**.

## Robot-PC Bridge Upgrade & One-Line Deploy CLI
- Minimally patched `dragonbot_mac_bridge.py` (`max_hand_temp_c = 48.0 °C` thermal latch, `hand_torque_limit_ma` software compliance cap + `/right/torque_limit` publish, `hand_latched` & `max_hand_current_ma` telemetry), `aero_hand_node.py` (backward-compatible `right/torque_limit` subscriber), `03_mac_bridge.sh` / `launch_all.sh` / `start_dragonbot_mac.sh` (`MAX_HAND_CURRENT_MA` override keeping `1500 mA` safe default), and `twin_client.py`.
- Verified offline via `scripts/manipulation/test_sim2real_contracts.py` (ALL PASS). Ready to deploy directly onto **today's unmodified hardware (`bare_1500`, `75%` verified in sim!)** or with the optional `MAX_HAND_CURRENT_MA=2300.0` bridge + silicone pads.

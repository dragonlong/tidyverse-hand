# 2026-12-10 — Agentic Round 2 (V0.3): First Full Physical Autonomous Shoe Pick-Up, 3.5 s Hold & Gentle Place-Back (`round2_shoe_01..03`, PASS)

> **Milestone:** First complete autonomous closed-loop physical pick-up, **3.52 s** high mid-air hold (`fk_z = 41.9 cm`), and gentle upright place-back of the `~300 g` olive-green ASICS sneaker on **DragonBot V0.3** (`--env real --robot v03 --head-mode fixed_down --policy agentic --vlm subagent`, Base OFF, `--max-vel 0.16`, bare PLA fingertips, **0 collisions, 0 latches, 0 Gate-4 retries**, Aero Hand cool at **`29–32 °C`**).

---

## 1. Robot-PC Sync & Grasp/Lift State-Machine Fixes
1. **Robot-PC Sync & Rebuild (`dragonx@dragonx-MINI-S.local`):** Fast-forwarded Robot PC to `main` and cleanly rebuilt `robot_arms`, `aero_hand_open`, and `dragonbot_teleop` via `colcon build` (clearing blocker `b1`).
2. **Net-Contact Brisk Closing & `real_2300` Firm Admittance (`manipulation/policies/strategy_policy.py`):**
   - Stopped throttling brisk closing (`+0.024..0.030/tick`) at raw `920 mA` empty-spring load; now maintains brisk closing while `net_ma[a_i] < 220 mA` and `cur_ma < target_lo - 220 mA`.
   - Raised `real_2300` (`i_latch >= 2000 mA`, `allow_torque_limit=False`) proportional admittance setpoint to `target_lo = 1850 mA`, `ceil_hi = 1980 mA`, `danger_hi = 2100 mA` (`band_lo = 1600 mA`, `max_ticks = 64`, `timeout_s = 4.2 s`) while preserving strict instant anti-windup relief (`0` latches).
   - Added `not_empty_air` (`act_deg < 220°`) guard in `_slip_keeper_update` so empty fingers never clench into a fist in mid-air.
3. **Seated Descent Gate (`manipulation/agentic/skills.py`):**
   - Required **both** `_arrived(obs.yam_q, q_grasp, tol=0.016)` **and** `dz_rem <= 7 mm` for 2 settled ticks (`timeout_s = 8.5 s` on real) before `AdmittanceCloseSkill` starts — eliminating Round 1 & Trial 01's `13.1 mm` early closing above the collar.
4. **Velocity-Scaled `TestLiftCheckSkill`, Calibrated `222°` Empty-Finger Threshold & Gate-4 Safe-Park (`skills.py`, `orchestrator.py`, `perception_agent.py`):**
   - Scaled `TestLiftCheckSkill` `timeout_s` with `max_yam_vel` (`max(4.5, max_dq / max_yam_vel + 1.8)`) and required `>= 3.5 cm` FK Z gain (or `_arrived(..., tol=0.038)`) before requesting `verify_cams`.
   - Raised real-hardware Gate-4 retry window (`retry_t_lim = 45.0 s`) and replaced empty-fist `G5` fallthrough with clean `SAFE_PARK` (`open_in_place -> unfold -> "failed"`).
   - Calibrated `empty_fingers` threshold to `> 222°` (or `> 205° & net_ma < 160 mA`) to match V0.3's calibrated `229–245°` empty curl without misclassifying tight soft-collar squeezes (`200–218° @ 900–1338 mA`), and added a zero-pause strong-tactile Gate-4 pass (`lifted_ok and max_net_ma >= 450 mA and empty_fingers <= 1`) plus real-hardware `3.5 s` `G5` hold & `G5_hold` / `G5_placed` snapshot capture.

---

## 2. Physical Trial Progression (Agentic Round 2: 3 Live Base-OFF Trials, 0 Collisions, 0 Latches)
- **Trial 01 (`logs/agentic/round2_shoe_01`):** Confirmed Bug 1 & Bug 2 fixes (`admittance_close` `1488.5 mA`, `fk_dz_mm = +37.9 mm`), but `DescendContactWatchSkill` exited `13.1 mm` too high, `1520 mA` grip slipped after a `30.9 s` VLM pause, and `08_G5_hold.png` caught the drop immediately.
- **Trial 02 (`logs/agentic/round2_shoe_02`):** Confirmed seated descent (`dz_rem_mm = -4.5 mm` / `+2.6 mm`), firm closing (`peak_total_ma = 2216.5 mA`, `max_net_ma = 1544.8 mA`, `0` latches), live Gate-4 recovery (`g4_lift_retries = 1`), and clean `SAFE_PARK` (`final_status = "failed"`, zero empty-fist `G5`!). Attempt 1 visibly lifted the shoe off the floor (`max_net_ma = 1222.7 mA`), isolating the `196°` `empty_fingers` mislabeling and `16–27 s` mid-air VLM pause.
- **Trial 03 (`logs/agentic/round2_shoe_03`, FULL PASS — `86.5 s`, `final_status = "succeeded"`):**
  - **G1 Grounding + Live `flash` VLM (`req_000`, `conf = 0.99`):** Grounded olive-green ASICS sneaker (`upright_shoe`, `266 × 107 mm`).
  - **G2 Pre-Grasp Alignment (`g2_micro_nudges = 1`):** Close-up hover corrected `19.9 mm` (`dx = -18.4, dy = -7.5 mm`) -> `q_err = 0.0216 rad`.
  - **G3 Seated Descent & Firm Close:** `dz_rem_mm = -2.1 mm` (`descended_clean`, `peak_bump_ma = 10.3 mA`), `admittance_close` `peak_total_ma = 1365.0 mA`, `max_net_ma = 802.9 mA`.
  - **G4 Test-Lift Verification (`07_G4_test_lift.png`):** `fk_dz_mm = +46.8 mm`, `max_net_ma = 1337.7 mA`, `floor_cleared = 0.25`; live `flash` VLM (`req_001`, `11.4 s`) verified **`lifted: true` (`conf = 0.96`)**.
  - **G5 Full Lift, 3.52 s Hold & Gentle Place-Back (`08_G5_hold.png`, `09_G5_placed.png`):** Lifted entire `~300 g` sneaker cleanly to **`fk_z = 41.9 cm`** (~30 cm above garage floor, unmistakable air gap & separated drop shadow in `base_cam`), held rock-steady for **`3.52 s`** at `peak_ma = 1606 mA`, gently lowered upright onto the floor, released cleanly with zero snag, and retreated to `unfold -> home` (`29–32 °C`, `0` collisions, `0` latches).

---

## 3. Next Steps
1. Fit thin **silicone fingertip pads** (`2–3×` friction) for multi-trial repeatability & multi-pose generalization (upright, on-side, upside-down, bottles/boxes).
2. Enable **Mobile Base** positioning + multi-tier shoe-rack pair arrangement on physical DragonBot V0.3.

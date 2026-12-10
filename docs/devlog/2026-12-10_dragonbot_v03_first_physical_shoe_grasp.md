# 2026-12-10 — DragonBot V0.3 First Physical Closed-Loop Shoe Grasp Trials (`real_shoe_01..09`)

## 1. Objective & Safety Envelope
Execute the first live physical manipulation trials on calibrated **DragonBot V0.3** (`--env real --robot v03 --head-mode fixed_down --policy agentic --vlm subagent`) against the upright olive-green ASICS sneaker (`~300 g`) on the garage floor with **Base OFF**, bare PLA fingertips, `--max-vel 0.16 rad/s`, dual `DragonbotCollisionGuard`, and live Antigravity `flash` VLM gate grounder.

---

## 2. Five Real-Hardware Sim2Real Gaps Isolated & Permanently Fixed
1. **Unix-Epoch Episode Timestamp (`manipulation/real_env.py`):** `RealDragonbotEnv.get_observation()` returned `time.time()` (`~1.79e9 s`), disabling all Gate-2/3/4 retry windows (`obs.timestamp_s < 20..23 s`). **Fix:** Relative monotonic clock `timestamp_s = time.monotonic() - self._episode_t0` reset after `unfold`, excluding stationary `> 0.5 s` VLM think pauses, plus V0.3 `empty_close_curves_v03` overlay from `config/aero_hand_calib.json`.
2. **4× HTTP Camera Step-Pacing Slowdown (`manipulation/real_env.py`):** Sequential 3-cam HTTP fetches (`138 ms`) + fixed `sleep(0.05)` throttled effective YAM velocity from `0.16` down to `~0.042 rad/s`. **Fix:** Parallel `ThreadPoolExecutor(3)` fetch, deadline-based remaining sleep, and clamped `dt_eff` velocity scaling (`max(duration_s, min(last_step_dt, 0.18), 0.02)`).
3. **Robot-PC `25 mm` Floor Guard Mismatch (`yam_safe_controller.py`, `01_yam_arm.sh`):** On-device `yam_safe_controller` instantiated `DragonbotCollisionGuard` with default `dragonbot.xml` and `floor_clearance_m=0.025` (calibration margin), silently clamping floor descent `~20 mm` above `q_grasp`. **Fix:** Added `robot_xml` (default `dragonbot_v03.xml`) and `floor_clearance_m` (default `0.008 m`, clamped `>= 5 mm`).
4. **Physical YAM `J2` DM4340 PD Gravity Lag (`yam_safe_controller.py`):** Mid-air diagnostics measured `-0.0409 rad` `J2` steady-state lag at `shoe_obs` (`FK dz = +12.1 mm`, growing to `+25–28 mm` at floor grasp), causing every `MovePregrasp` & `DescendContactWatch` skill to time out. **Fix:** Added strictly bounded, CollisionGuard-checked slow outer-loop integral trim (`i_trim_ki=0.60`, clamped `±0.08 rad`, `4 mrad` deadband, zeroed on `hold`/`estop`) → **5.6× reduction** (`shoe_obs` `max |q_err|` `0.041 → 0.0073 rad`, `dz` `+12.1 → +3.9 mm`; Trial 7–9 achieved `q_err = 0.0116–0.0125 rad` and `descended_clean` in `2.76–3.72 s`!).
5. **Feetech 20–40 ms Inrush Spikes & Unbuilt `/right/torque_limit` (`manipulation/real_env.py`):** Single-frame `3276–4225 mA` servo acceleration pulses triggered software anti-windup relief mid-grasp, while advertising `allow_torque_limit=True` before rebuilding `aero_hand_open` on Robot PC tripped a `2366 mA` bridge latch in Trial 6. **Fix:** 3-sample per-actuator median filter on `obs.hand_currents_ma` (Robot-PC bridge still enforces raw hardware overcurrent/48 °C thermal latch) + honest `allow_torque_limit=False` so anti-windup proportional admittance (`1200–1450 mA`) runs cleanly under `2300 mA` bridge headroom. Also updated `thumb_in_cav_front` yaw priority (`+30°/+22°`, `l_off=-0.064`) and `admittance_close` settle ticks (`38 → 54`).

---

## 3. Physical Trial Progression (9 Live Base-OFF Trials, 0 Collisions)
- **Trials 01–04 (`logs/agentic/real_shoe_01..04`):** Verified zero-collision end-to-end V0.3 pipeline, `1–2 px` dual-cam grounding (`xy=(0.61–0.65, -0.06), h=94–98 mm`), live `g2_micro_nudges=1` (`12–16 mm` bias correction), and `100%` accurate `flash` VLM slip detection (`0.97–0.99` conf), isolating the HTTP slowdown, `25 mm` guard, and YAM `J2` PD lag.
- **Trial 05 (`logs/agentic/real_shoe_05`, first `i_trim` run):** Attempt 1 physically lifted the sneaker's entire **forefoot & arch ~6–8 cm off the floor** before heel-pivot slip; live **Gate-4 closed-loop recovery (`08_G4_rescan`)** fired on hardware for the first time; Attempt 2 tripped the `2300 mA` latch (`2496 mA`) cleanly and drop-proof parked YAM (`33–35 °C`).
- **Trials 06–09 (`logs/agentic/real_shoe_06..09`, merged Real2Sim perception + `i_trim` + `allow_torque_limit=False`):**
  - Trial 09 achieved **`err_xy = 1.7 mm` (`q_err = 0.0125 rad`)**, **`descended_clean` in `2.76 s` (`dz_rem = 8.5 mm`)**, thumb seated **deep inside the hollow collar cavity with zero left-rim collision**, live **`g4_lift_retries = 1`**, **`max_net_ma = 1217.7 mA, peak_total_ma = 1293.5 mA, empty_fingers = 0`**, **0 collisions, 0 latches**, and Aero Hand cool at **`28–33 °C`**.
  - **Remaining Physical Gap for Full Lift:** On bare PLA fingertips (`μ ≈ 0.30`) at far reach `x = 0.72–0.75 m` (past `0.70 m` sweet spot where `+30°` yaw is IK-limited), IK fell back to `~0°` yaw so only thumb + index pinched the shoe while middle/ring/pinky hung wide — a 2-digit thumb+index pinch on bare plastic cannot hold a `~300 g` compressible mesh sneaker firmly; **full 5-finger contact** (thumb + all 4 fingers on the exterior wall) is required.

---

## 4. Next Immediate Steps
1. Ensure **full 5-finger contact** on the sneaker exterior: place the shoe inside `x ∈ [0.56, 0.66] m` (or enable Mobile Base positioning) so `+30°` `thumb_in_cav_front` (or side-wall wrap) solves cleanly via IK and engages index + middle + ring + pinky together against the thumb.
2. Fit thin **silicone fingertip pads** (`2–3×` friction) on the Aero Hand.
3. Run `git pull && colcon build` on Robot PC to activate hardware `/right/torque_limit` in `aero_hand_open`.
4. Re-run `run_grasp_policy.py --env real --robot v03 --head-mode fixed_down --policy agentic --vlm subagent --max-vel 0.16`.

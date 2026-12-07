# 2026-12-06 — Task 2 Complete: Precision 6-DOF `T_base_yam`, Floor Height & YAM J4 Zero-Offset Calibration

**Outcome:** Calibrated the exact 6-DOF rigid transform `T_base_yam` (`base_link → yam_mount`) and concrete floor height on physical DragonBot V0.2 using 2-tracker HTC Vive sub-mm metrology (`0.005–0.012 mm` static std-dev) + 17-pose settle-gated YAM sweeps (`<= 0.22 rad/s`, `DragonbotCollisionGuard` active, zero base motion). Discovered and baked a 60-sigma **`-5.50°` (`-0.0959 rad`) physical YAM Joint 4 (`J4`) encoder zero offset** into `link_4`, separated the **`-2.12°` garage floor drainage slope** from the chassis-aligned `base_link` frame, and verified `yam_mount` sits flush on the **`37.87 cm`** TidyBot2 deck (`z = 0.3760 m`, `roll = -0.08°`, `pitch = -0.01°`, `yaw = -5.08°`) with **`1.87 mm` in-sample RMS** and **`2.24 mm` LOOCV RMS**.

---

## 1. Stationary Base Reference & Direct Floor-Touch Metrology
- **Dual-tracker stationary base lock (`195` frames @ `98 Hz`):**
  - Baseline: **`68.25 cm` vs `68.21 cm` (`0.368 mm` error)**
  - `LHR-37E5D7F6` (`base_a`, front-left): `[1.3622, 0.6455, 0.4181] m` (`std = 0.0046 mm`)
  - `LHR-9DEC1F7D` (`base_b`, back-right): `[1.7596, 0.0906, 0.3996] m` (`std = 0.0071 mm`)
  - **Garage floor slope:** `z_a - z_b = +18.48 mm` across the `0.500 m` forward span (`-2.12°` nose-up pitch facing North, matching normal garage floor drainage toward the South door and confirmed independently by Tracker #1's flat-deck normal `-2.19°`).
- **Direct differential floor height touch (`146` frames):**
  - Placed `LHR-9DEC1F7D` flat on the epoxy garage floor right beside `base_b`: `[1.73747, 0.02974, 0.01831] m` (`std = 0.0123 mm`).
  - Perpendicular deck height above epoxy floor (zero tracker-origin assumption): **`H_deck = 0.37870 m` (`37.87 cm`)** — confirming `libsurvive`'s Vive Tracker 3.0 `trackref` origin sits at the bottom Datum A/B mounting plane (rather than the `+39 mm` dome top assumed earlier).

---

## 2. Two Independent 17-Pose Sweeps & Root-Cause Diagnostics
- Mounted `LHR-37E5D7F6` rigidly to the YAM wrist (`link_6` / adapter) while leaving `LHR-9DEC1F7D` bolted on `base_b` as a stationary base witness (`0.19 mm` mount shift, `< 2.7 mm` throughout sweeps).
- **Run 1 (`logs/t_base_yam_session_run1.json`)** vs **Run 2 (`logs/t_base_yam_session.json`, settle-gated `q_std <= 0.019°` + synchronized 1.0 s averaging + 20 Hz bridge heartbeat):**
  - Without `dq[J4]`: both runs showed identical `6.51–6.66 mm` pos RMS (`Pose 00` = **`16.67 mm`**!), `2.74–2.78°` rot RMS, and flipped `yam_mount` pitch to the wrong sign (`+1.41°`).
  - Confirmed `simulation/dragonbot/dragonbot.xml` matches official Robot-PC `i2rt/yam_no_gripper.xml` kinematics 1:1.
  - **Root cause:** Adding a single scalar Joint 4 encoder zero offset **`dq[J4] = -5.497° ± 0.091°` (`-0.09594 rad`)** dropped `Pose 00` **7.5×** (`16.67 mm → 2.20 mm`, matching lever arm `170 mm × sin(5.5°) = 16.3 mm`), cut overall RMS **3.5×** (`6.51 mm → 1.87 mm`), and brought `yam_mount` pitch to **`-0.01°`** (dead flat on the chassis deck!).
  - Run 1 vs. Run 2 agreed to **`0.54 / 0.33 / 0.36 mm`** in `(x, y, z)`, **`0.01° / 0.06° / 0.12°`** in `(roll, pitch, yaw)`, and **`0.00°`** on `dq[J4]`.

---

## 3. Final Applied Parameters & Verification
Applied to `simulation/dragonbot/dragonbot.xml` and saved to `config/t_base_yam.json`:
- **`yam_mount` (`base_link → yam_mount`):**
  - `pos = "0.112393 -0.016004 0.375976"` (`37.60 cm` above concrete floor, `-2.7 mm` relative to the `37.87 cm` white acrylic top surface — flush with the aluminum deck!)
  - `quat = "0.999017 -0.000727 -0.000044 -0.044333"` (`roll = -0.083°`, `pitch = -0.009°`, `yaw = -5.082°`)
- **`link_4` (`-5.50°` J4 zero offset baked statically so physical `[0..0]` park stop is untouched):**
  - `quat = "0.998850 0 -0.047952 0"`
- **Independent Verification on Updated `dragonbot.xml` (0 extra parameters):**
  - XML FK vs. MuJoCo 4.0.1 `MjData` parity: **`3.27e-13 mm`**
  - Re-solve delta vs. XML `yam_mount`: **`0.0006 mm`, `0.0001°`**
  - **In-sample RMS:** **`1.87 mm`** (`max 4.12 mm`), **`1.07°`**
  - **Leave-One-Out CV (LOOCV) RMS:** **`2.24 mm`** (`max 4.92 mm`), **`1.16°`**
- **`DragonbotCollisionGuard`:** Added `link_2 <-> link_5` (`8.7 mm` native folded clearance at `[0..0]` with `-5.50°` `link_4` offset) to `_TWO_HOP_ARM_PAIRS` (`4 mm` hard contact guard); **PASSED** `home_park [0..0]`, `ready_travel`, `forward_reach`, `floor_pickup_hover`, and all 16 sweep paths + park `[0..0]`.

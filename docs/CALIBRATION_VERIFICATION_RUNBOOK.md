# DragonBot V0.2 Calibration Verification & Fault-Isolation Runbook (BIST)

> **Industry Pattern:** Tiered Built-In Self-Test (BIST) + Binary-Search Fault Isolation (used by Boston Dynamics, Waymo, TRI, and Physical Intelligence). Run the cheapest zero-motion check first; only recalibrate the **single isolated module** that fails.

---

## 1. The 3-Tier Whole-System Verification Pyramid

All automated checks live in [`scripts/calibration/verify_system_calibration.py`](../scripts/calibration/verify_system_calibration.py) and write timestamped JSON health logs to `logs/calib_bist/`.

### Tier 0 — Config & Collision Sanity (`< 1 s`, Offline, Zero Hardware)
Run after any code edit, `git pull`, or calibration update:
```bash
PY_MJ=/Users/xiaolongli/.gemini/antigravity/brain/1826a0f9-9ae1-419c-97ff-46c0888497cb/scratch/.venv/bin/python
$PY_MJ scripts/calibration/verify_system_calibration.py --mode config
```
- **`T0.1` Config ↔ XML Parity:** Confirms `dragonbot.xml`, `config/cameras.json`, and `config/t_base_yam.json` match within `<= 0.2 mm` / `<= 0.05°`.
- **`T0.2` CollisionGuard BIST Path:** Verifies all Tier 2 poses & transitions clear self-collision and floor margins.

### Tier 1 — Daily 15-Second Garage Check (`~15 s`, ZERO Robot Motion)
**Setup:** Drop **Board A** (`7×5`, `30 mm`) flat on the garage floor **`~62 cm` in front of the TidyBot2 front bumper** (`x ≈ 0.90 m` from `base_link` center) — this single sweet spot is simultaneously 100% full-frame in `head_cam`, `base_cam`, AND `wrist_cam`! No Board B on the hand is needed.
```bash
PY_CV=/opt/homebrew/bin/python3.12
$PY_CV scripts/calibration/verify_system_calibration.py --mode quick
```
| Check | What It Verifies | PASS Threshold | Catches |
|---|---|---|---|
| **`T1.1`** | `head_cam ↔ base_cam` Board A loop closure + floor Z/tilt | `<= 12 mm`, `<= 1.5°`, `<= 4 px` | Bumped head mast, slipped C930e clip, base tilt |
| **`T1.2`** | `head_cam` D455 metric depth vs Board A PnP + floor flatness | Scale `1.00 ± 0.035`, slope `< 1.5°`, valid `>= 65%` | **D455 stereo disparity / thermal warp** |
| **`T1.3`** | `head_cam ↔ YAM FK ↔ wrist_cam` loop + D435 depth vs PnP | `<= 12 mm` / `<= 4 px`, `|ΔZ_d435| <= 8 mm` | Whole kinematic + camera chain in one equation |
| **`T1.4`** | Aero Hand idle currents & servo temps (from `:18765`) | `<= 350 mA` idle, `<= 55 °C` | Thumb hard-stop preload or post-collision tendon jam |
| **`T3.1`** | Vive dual-tracker baseline (automatic if UDP `:19877` active) | `<= 2.5 mm` vs `68.24 cm` | Loose Vive tracker mount or BS2 occlusion |

### Tier 2 — Safe 3-Pose Arm Kinematic, Cable-Flex & Dual-Depth Check (`~45 s`, Stationary Base)
Run whenever you suspect **YAM gravity droop**, **wrist camera cable pull**, **arm-to-base shift**, or after a minor bump:
```bash
PY_CV=/opt/homebrew/bin/python3.12
$PY_CV scripts/calibration/verify_system_calibration.py --mode arm
```
Moves YAM smoothly (`<= 0.20 rad/s`, 20 Hz heartbeat, guaranteed park-on-exit) through 3 pre-validated poses (`J6 = 0°, +31.5°, -31.5°`, including an extended high-torque pose) while viewing Board A on the floor:
| Check | What It Verifies | PASS Threshold | Catches |
|---|---|---|---|
| **`T2.1`** | Board A 3D stationarity across 3 diverse arm poses | `<= 8.0 mm` 3D RMS | YAM encoder/gravity drift OR `wrist_cam` flex |
| **`T2.2`** | `wrist_cam` fingertip Sobel shift across `J6 ∈ [-32°, +32°]` | `<= 3.0 px` | Stiff USB-C cable pulling the D435 bracket |
| **`T2.3`** | Settled `|q_cmd - q_meas|` at extended high-gravity pose | `<= 1.5°` all 6 joints | YAM gravity sag, hot motor, or PD stiffness drop |
| **`T2.4`** | D455 (`head_cam`) vs D435 (`wrist_cam`) 3D depth overlap in `base_link` | `<= 18 mm` 3D centroid Δ | Cross-camera metric depth disagreement |

### Real-World Visual Proof Demo — "50 mm Hover Above Target" (`~30 s`)
The single clearest real-world demonstration of whole-system calibration (`head_cam` → `base_link` → `T_base_yam` → YAM FK → `aero_hand_mount` → index fingertip):
```bash
PY_CV=/opt/homebrew/bin/python3.12
$PY_CV scripts/calibration/verify_system_calibration.py --mode touch-demo --hover-mm 50
```
1. Detects Board A's center **solely from `head_cam`**, transforms to `base_link`, and solves IK for the Aero Hand index fingertip to hover **50 mm directly above the center crosshair**.
2. Prompts `y/N`, approaches from above, and pauses so you can hold a ruler to verify **XY alignment (`~3–8 mm`) and Z height (`50 ± 5 mm`)** before smoothly retracting to `[0..0]`.

### Tier 3 — Mobile Base Odometry & Caster Sanity (`~60 s`, Requires `>= 1 m` Clear Floor)
Run if the base pulls sideways, spins unevenly, or hits an obstacle:
```bash
# 1. Confirm >= 1 m clear floor (NO hardware E-stop on base!)
# 2. Run 0.50 m closed-loop Vive out-and-back check:
PY_MJ=/Users/xiaolongli/.gemini/antigravity/brain/1826a0f9-9ae1-419c-97ff-46c0888497cb/scratch/.venv/bin/python
$PY_MJ scripts/hardware/calibrate_base_vive.py --test fwd --dist 0.50 --speed 0.12
```
- **PASS:** Linear scale error `<= 2.5%`, straight yaw drift `<= 1.5 deg/m`, Vive dual-tracker baseline err `<= 2.5 mm`.

---

## 2. Fault-Isolation Decision Tree & Quick Single-Module Fix Routines

Never recalibrate the whole robot at once. Use the **pass/fail pattern** from `verify_system_calibration.py` to isolate the single broken link:

| Failing Check | What Still Passes | Isolated Root Cause | Quick Fix Routine (Time) |
|---|---|---|---|
| `T0.1` | — | Stale `dragonbot.xml` vs JSON/YAML | Re-apply configs (`calibrate_hand_eye.py --apply-xml` / `calibrate_t_base_yam.py --apply`) (**30 s**) |
| `T1.2` (`head_cam` depth) | `T1.1a` (`head_cam` RGB OK) | **D455 stereo disparity / thermal warp** | Verify direct PC USB port → power-cycle D455 → run Intel **On-Chip Calibration (OCC) + Tare** to EEPROM (**2 min**) |
| `T1.1` (`head ↔ base`) + `T1.1a` bad | `base_cam` floor Z OK | **`head_cam` mast bumped** | Re-tighten mast → run `sweep_hand_eye.py --mode head_cam` (or 8-pose Board B) + `calibrate_hand_eye.py solve --cam head_cam --apply-xml` (**5 min**) |
| `T1.1` (`head ↔ base`) | `T1.1a` (`head_cam` floor Z OK) | **`base_cam` C930e clip slipped** | Re-seat clip → capture 10 floor-bridge frames of Board A → re-solve `base_cam` extrinsics only (**2 min**) |
| `T2.2` (`J6` shift `> 3 px`) | `T1.1`, `T2.3` OK | **`wrist_cam` USB-C cable pull / loose bracket** | Ease cable loop slack, tighten printed wrist mount → re-run `sweep_hand_eye.py --mode wrist_cam_v2` + `solve --cam wrist_cam --apply-xml` (**5 min**) |
| `T2.3` (`|q_cmd - q_meas| > 1.5°`) or Z-sag in `T2.1` | `T1.1`, `T2.2` OK | **YAM gravity droop / `J2`–`J4` zero drift** | Check YAM motor temps/torque; check `[0..0]` mechanical witness marks; if zero drifted, re-run `calibrate_t_base_yam.py` (includes J4 offset fit) (**5 min**) |
| `T1.3` constant bias | `T1.1` OK AND `T2.1` stationarity OK | **`T_base_yam` arm mount shifted** (bolts loosened) | Re-torque YAM base bolts → mount Vive tracker on wrist → run `calibrate_t_base_yam.py` (12–17 poses) (**5 min**) |
| `DEMO` fingertip offset or visual overlay off | `T1.3` & `T2.1` PASS | **Home-printed `aero_hand_mount` shifted** (or finger tendon slip) | Check `T1.4` currents (`< 350 mA`); re-seat white wrist adapter; run `verify-overlay` on `head_cam` + `wrist_cam` and adjust `<frame name="aero_hand_mount">` in `dragonbot.xml` (**3 min**) |
| `T3.2` Base drift `> 1.5 deg/m` | `T3.1` Vive OK | **TidyBot2 caster magnet offset / belt slip** | Inspect 4 casters → run `calibrate_base_vive.py` → update `ENCODER_MAGNET_OFFSETS` in `~/tidybot2/constants.py` (**5 min**) |

---

## 3. Offline Regression Self-Test (Zero Hardware)
Verify the BIST math pipeline itself anytime against saved real garage captures (`logs/hand_eye/*`):
```bash
PY_CV=/opt/homebrew/bin/python3.12
$PY_CV scripts/calibration/verify_system_calibration.py --mode replay --no-save
```

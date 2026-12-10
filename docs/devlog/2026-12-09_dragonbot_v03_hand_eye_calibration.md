# 2026-12-09 — Physical DragonBot V0.3 Upgrade & End-to-End Hand-Eye Recalibration

## Summary
Physically upgraded DragonBot to **V0.3** — DragonCrane v2.1 rear 2020 aluminum H-frame with a fixed/unactuated tilt bracket holding `head_cam` (RealSense D455 S/N `318122301218`) at the forward overhead boom tip, plus the compact 3D-printed split-clamp (`08a+08b`) mounting `wrist_cam` (RealSense D435 S/N `332322072836`) cleanly beneath the Aero Hand wrist with zero thumb occlusion (`~178.5°` inverted roll so the USB-C cable exits on the pinky side). `T_base_yam` (+ `J4=-5.50°`), `aero_hand_mount`, `base_cam` (Logitech C930e), and RealSense factory EEPROM intrinsics/OCC+Tare remained untouched.

Backed up V0.2 configs (`config/cameras_v02.yaml`/`.json`), kept `simulation/dragonbot/dragonbot.xml` untouched as the V0.2 archive, added full `--xml simulation/dragonbot/dragonbot_v03.xml` + nested kinematic camera chain support across the calibration & BIST stack, recaptured and solved both `wrist_cam` and `head_cam`, verified `1–3 px` MuJoCo visual overlay lock, passed Tiers 0/1/2 with **0 FAILs**, and proved end-to-end physical accuracy with `touch-demo --hover-mm 50` landing the index fingertip dead-center `50 mm` above Board A from `head_cam` alone.

---

## Tooling & Infrastructure Upgrades
1. **V0.2 Archive Preserved:** Backed up `config/cameras.yaml`/`.json` → `config/cameras_v02.yaml`/`.json`; `simulation/dragonbot/dragonbot.xml` has zero diff.
2. **Nested Kinematic Camera XML Support (`scripts/calibration/calib_common.py`):** Added `_find_camera_holder_transform` & `get_camera_pose_in_parent_xml` and updated `update_camera_in_xml` so cameras nested inside kinematic sub-chains (`base_link → head_pan_link → head_tilt_link → head_cam` in `dragonbot_v03.xml`) are automatically composed at zero joint angles (`pan=0, tilt=0`). Preserves the full 2-DOF pan-tilt structure (`nq=27, nu=18`) for future `STS3215` servos while matching calibrated `T_base_cam_head` to `0.00 mm / 0.000°`.
3. **V0.3 Calibration & BIST CLI (`sweep_hand_eye.py`, `calibrate_hand_eye.py`, `verify_system_calibration.py`):**
   - Added `--xml` support across all 3 scripts so `DragonbotCollisionGuard` guards the DragonCrane v2.1 H-frame, 45° knee brace, and V0.3 `wrist_d435_col`.
   - Retargeted `HEAD_CAM_WAYPOINTS` (20 poses, `0.52–0.77 m`, `|J6| <= 0.55 rad`) to face the forward overhead boom (`20/20` in-FOV at `50–53°` downward pitch, all `CollisionGuard` PASS on both V0.2 & V0.3).
   - Added mandatory `UNFOLD_Q = [0.0, 0.80, 0.85, 0.0, 0.0, 0.0]` entry/exit transit and per-waypoint tracking verification (`> 0.18 rad` guard) to `sweep_hand_eye.py`, plus CLAHE + 2× upscale fallback in `detect_charuco_corners` and `--yes`/`--hold-s` + hover-snapshot capture in `touch-demo`.

---

## Calibrated DragonBot V0.3 Extrinsics

| Camera | Mode / Parent | Frames / Corners | BA RMS / LOOCV | Calibrated OpenCV Pose (`pos` m / `rpy` deg) | Highlights |
|---|---|---|---|---|---|
| **`head_cam`** (D455 `318122301218`) | `eye_to_hand` / `base_link` (nested in `head_tilt_link` @ `0,0`) | **20/20** (`300` corners, 2-stage ECC homography) | **`0.264 px` / `0.328 px`** (`max 0.44 px`) | `[+0.2151, -0.0438, +1.2587]` / `[-143.43°, -0.28°, -94.06°]` (`pitch_down=53.43°`, `yaw=-4.43°`) | Sub-pixel to `2 px` overlay lock on all fingers, split-clamp, and YAM forearm; `Z=+19.3 mm`, `tilt=0.89°` on floor Board A |
| **`wrist_cam`** (D435 `332322072836`) | `eye_in_hand` / `link_6` | **16/16** (`372` corners, cable-safe `|J6|<=0.45 rad`) | **`2.86 px` / `3.82 px`** | `[+0.0466, +0.0808, +0.0160]` / `[-0.65°, +11.39°, +178.54°]` | `1–3 px` fingertip overlay lock on all 4 fingers + bumper; `2.4 mm` preflight / `7.5 mm` Tier 2 loop closure vs `base_cam`; `2.79 mm` D435 depth |
| **`base_cam`** (C930e `881237AE`) | Unchanged (`base_link`) | V0.2 bridge | `0.523 px` | `[+0.2179, -0.0359, +0.3129]` / `[-115.01°, -0.78°, -91.43°]` | Floor Board A `Z=+27.7 mm`, `tilt=3.19°` |

---

## Verification Results (`logs/calib_bist/`, `logs/hand_eye_v03/`)
- **Tier 0 (`--mode config --xml simulation/dragonbot/dragonbot_v03.xml`):**
  - `T0.1` Config ↔ XML Parity: **`PASS`** (`max Δ = 0.00 mm / 0.000° / fovy 0.00°`, all 4 transforms synced).
  - `T0.2` MuJoCo `DragonbotCollisionGuard`: **`PASS`** (`min clearance = 8.7 mm`).
- **Visual Overlays (`verify-overlay --xml simulation/dragonbot/dragonbot_v03.xml`):**
  - `head_cam`: `logs/hand_eye_v03/head_cam/verify_overlays/verify_head_cam_000..003.png` — `1–2 px` edge lock.
  - `wrist_cam`: `logs/hand_eye_v03/wrist_cam/verify_overlays/verify_wrist_cam_000..003.png` — `1–3 px` lock on all 4 fingertips + bumper, zero self-occlusion after shifting `wrist_d435_vis`/`col` & `stl_08a_wrist_vis` behind calibrated `wrist_cam`.
- **Tier 1 & Tier 2 Live BIST (`--mode arm --xml simulation/dragonbot/dragonbot_v03.xml`, Base OFF):**
  - `T1.1a` `head_cam` Board A Floor Plane: **`PASS`** (`Z = +19.3 mm`, `tilt = 0.89°`)
  - `T1.1b` `base_cam` Board A Floor Plane: **`PASS`** (`Z = +27.7 mm`, `tilt = 3.19°`)
  - `T1.3` `base_cam ↔ YAM FK ↔ wrist_cam` Loop Closure: **`PASS`** (`3D Δ = 7.5 mm`, `3/3` poses; `wrist_cam ↔ head_cam` = `11.8 mm`)
  - `T1.3d` `wrist_cam` D435 Depth vs PnP: **`PASS`** (`median |ΔZ| = 2.79 mm`, `3/3` poses)
  - `T2.1` Multi-Pose Board A Stationarity: **`PASS`** (`3D RMS spread = 3.10 mm`, `3/3` poses)
  - `T2.2` `J6` Cable-Flex Shift (`0° / +32° / -32°`): **`PASS`** (`max shift = 2.24 px <= 3.0 px`)
  - `T2.3` YAM Gravity Droop: **`PASS`** (`max = 1.49° <= 1.50°`)
  - `T1.4` Aero Hand Health: **`PASS`** (`max = 162 mA`, `34.0 °C`)
  - Minor WARNs (`0` FAILs): `T1.2` D455 depth `scale = 1.006 (+7.3 mm)`, `Z = +20.8 mm`, `std = 2.6 mm`, `86%` valid (`slope = 3.17°`); `T1.1` `head_cam ↔ base_cam` `3.58 px / 14.3 mm` (`base_cam` clip likely nudged ~1° during V0.3 build).
- **Physical Proof (`--mode touch-demo --hover-mm 50 --xml simulation/dragonbot/dragonbot_v03.xml`):**
  - **`PASS`** (`IK err = 0.1 mm` at `[0.684, -0.065, 0.069] m`). Live `base_cam` + `head_cam` hover snapshots (`logs/calib_bist/touch_demo_*_20261209_232230.png`) confirm the Aero Hand index fingertip hovers squarely ~50 mm above the exact center of Board A, computed strictly from `head_cam`.

---

## Key Lessons Captured
1. **Unfold Transit Across Mixed Sim/Robot-PC Guards:** Until V0.3 XML is pushed & synced to the Robot PC, `yam_safe_controller` still enforces the V0.2 `wrist_d435_col <-> yam_link2_col` guard. Adding mandatory `UNFOLD_Q` entry/exit + tracking verification (`> 0.18 rad`) prevented silent stationary captures.
2. **Always Verify Hand-Eye With `verify-overlay`:** Dropping early oblique `wrist_cam` frames (`000..005`) lowered numerical BA RMS (`2.86→1.73 px`) but degraded translation-rotation conditioning by `20 mm`, showing up immediately as a `~25 px` fingertip offset at `14 cm` depth (`4.4 px/mm`). Keeping all 16 oblique poses locked all 4 fingertips to `1–3 px`.
3. **Check MuJoCo Camera Self-Clipping After Extrinsics Updates:** Shifting `wrist_d435_vis`/`col` and `stl_08a_wrist_vis` to the calibrated housing pose eliminated the cyan clamp occlusion seen in the first `wrist_cam` render.

# 2026-12-06 — Task 3 Complete: 3-Camera Intrinsics, RGB-D Hand-Eye Extrinsics & MuJoCo Overlay Verification

**Outcome:** Calibrated and verified all 3 cameras on DragonBot V0.2 (`base_cam` Logitech C930e, `head_cam` RealSense D455, and `wrist_cam` RealSense D435) using lossless PNG + `exact16` aligned RGB-D over `:18775` and collision-guarded automated YAM sweeps (`sweep_hand_eye.py`, `<= 0.18 rad/s`, base OFF). Applied all 3 calibrated `<camera>` poses + a real 90×25×25 mm wrist D435 housing box into `simulation/dragonbot/dragonbot.xml` and `config/cameras.yaml`, verified 1–5 px MuJoCo-on-RGB overlays, closed the independent 3-camera kinematic loop (`head_cam` [Board B] ↔ `wrist_cam` [Board A] ↔ `base_cam`) to **`1.79 px` (`6.1 mm` at `1.32 m`)**, and diagnosed two real-world hardware quirks (`head_cam` D455 `+2.65 px` stereo disparity drift and `wrist_cam` stiff USB-C cable push at `|J6| > 40°`).

---

## 1. Intrinsics & Print-Scale Verification
- **`base_cam` (Logitech C930e, `AUTOFOCUS=0`, `focus=0`):** Hands-free auto-capture of **28 lossless PNG views** of Board A across all 4 corners, near/far, and `±45°` tilts → **`RMS = 0.2176 px`** (`max view = 0.314 px`, 0 outliers).
  - `fx = 507.8085`, `fy = 507.9013`, `cx = 334.1148`, `cy = 238.4177`, `fovy = 50.5845°`, `dist_coeffs = [0.092728, -0.20904, -0.00041, 0.000631, 0.028839]`.
- **100.0% Print-Scale Verification (Independent Metric Proofs):**
  - **Board A (`30.0 mm` square):** `wrist_cam` D435 `exact16` aligned depth matched Board A PnP across 19 frames to **`+0.3 mm`** (`median z_pnp/z_depth = 1.0005`).
  - **Board B (`24.0 mm` square, mounted on dorsal Aero Hand):** YAM FK metric-ruler scale sweep showed a sharp global minimum in 2D BA RMS at **`scale = 1.00` (`24.00 mm`, `0.203 px`)**.

---

## 2. Calibrated 3-Camera Extrinsics (`config/cameras.yaml` & `dragonbot.xml`)

| Camera | Mode & Parent | Views / Corners | 2D BA RMS | LOOCV RMS | Calibrated Pose (`OpenCV` in parent body) |
|---|---|---|---|---|---|
| **`head_cam`** (D455) | `eye_to_hand` (`base_link`, Board B) | **15/20** (`225` corners) | **`0.257 px`** (`max 0.37`) | **`0.328 px`** (`max 0.45`) | `pos = [-0.2259, +0.1486, +1.2582] m`, `rpy = [-111.15°, -0.19°, -93.41°]` |
| **`wrist_cam`** (D435) | `eye_in_hand` (`link_6`, Board A) | **10** zero-flex (`217` corners) | **`1.407 px`** (`max 2.54`) | **`2.022 px`** | `pos = [+0.0851, +0.0886, -0.0183] m`, `rpy = [-7.08°, +0.62°, +154.01°]` |
| **`base_cam`** (C930e) | `bridge_from_wrist_cam` (`base_link`, Board A) | **32** frames | **`0.523 px`** | — | `pos = [+0.2179, -0.0359, +0.3129] m`, `rpy = [-115.01°, -0.78°, -91.43°]` |

- **Why `head_cam` used 2-stage ECC Homography on Board B:** At `640×480` wide-FOV (`fx = 384 px`, `0.75–1.0 m`), each `17.6 mm` Board B ArUco marker spans only `~8×7 px` (~`1.2 px/bit`), below OpenCV `ArucoDetector`'s Nyquist decode limit. Initializing from the foreground-masked dark-square quad (`ECC Affine -> Homography`) + ArUco-only NCC (`+0.55..+0.68` margin over 180° flip) + 2-pass kinematic bootstrap locked cleanly on all 20/20 frames with `0.257 px` BA / `0.328 px` LOOCV.

---

## 3. RGB-D Depth & 3-Camera Loop-Closure Diagnostics
1. **Independent 3-Camera Loop Closure (`head_cam` [Board B] vs `wrist_cam` [Board A]):**
   - Projecting `wrist_cam`'s solved Board A floor pose (`T_base_boardA`) through `head_cam`'s independently solved `T_base_cam_head` onto uncovered `head_cam/rgb_005.png` matched real sub-pixel Board A corners at `1.32 m` to **`1.79 px` RMS (`6.1 mm`)**.
2. **`wrist_cam` (D435) RGB-D Floor & Hardware Flex Check:**
   - Bare epoxy floor (`49,860` pts): flatness RMS **`3.7 mm`**, `Board A surface − bare floor = +17.0 mm` vs. measured **`16.0 mm`** wooden cutting board thickness (**`1.0 mm` error**).
   - **Hardware finding:** At large wrist twists (`|J6| > 40°`), the stiff USB-C cable pressed against the 3D-printed D435 mount, shifting the Aero Hand fingertips inside `wrist_cam` by **`+17..+37 px` (`1.6–3.5°`)**. Filtering strictly to zero-flex frames (`fingertip shift <= 2 px` across `v1+v2`) dropped BA RMS **9×** (`12.79 px → 1.41 px`). *Recommended mechanical follow-up:* add strain-relief zip-tie / flexible right-angle USB-C cable on `link_6`.
3. **`head_cam` (D455) Stereo Disparity Drift Discovery:**
   - Raw D455 depth pushed Board B `+51 mm` too far at `0.83 m` and warped the bare epoxy floor (`1.5–2.5 m`) down to `-167.7 mm` with `-4.96°` slope.
   - Modeling a single constant stereo disparity offset **`Δd = +2.65 px`** (`z_corr = 1 / (1/z_raw + 0.0715)`) simultaneously flattened the bare floor from `-4.96° → -0.05°`, brought floor Z from `-167.7 mm → ~0.0 mm`, and aligned Board B within `6 mm`. Recorded under `head_cam.depth_calibration_note` in `config/cameras.yaml` (*recommended follow-up:* run Intel `rs-on-chip-calibration` to update D455 EEPROM permanently).

---

## 4. MuJoCo-on-RGB Overlays, D435 Collision Box & Safe Teardown
- **`verify-overlay`:** Visually verified `head_cam` (~1–2 px alignment across fingers, thumb, wrist adapter, and forearm), `wrist_cam` (~3–5 px alignment on all 4 fingers and front bumper edge), and `base_cam`.
- **Wrist D435 Housing (`simulation/dragonbot/dragonbot.xml`):** Added `wrist_d435_vis` and `wrist_d435_col` (`90 × 25 × 25 mm`) on `link_6`; verified **`0` self-occlusion pixels** in `wrist_cam` and `DragonbotCollisionGuard` **PASS** across `home_park`, `ready_travel`, `forward_reach`, `floor_pickup_hover`, and all 3 calibration sweeps (via `ready_travel` lift).
- **Clean Shutdown:** Parked YAM smoothly to `[0..0]` and stopped both Robot-PC stacks (`start_dragonbot_mac.sh --stop` & `start_cameras_mac.sh --stop`).

## 5. Home-Printed Aero Hand Mount Audit & Full 3-Camera Studio Visualization
- **Home-Printed `aero_hand_mount` Calibration:** Dual-camera zoomed overlays (`head_cam` across 4 diverse poses `000..003` + close-up `wrist_cam`) revealed a consistent translation offset on the home-printed wrist adapter + Aero Hand relative to nominal `(0, 0, 0.046)` in `link_6`: **`+9 mm` along `+X_link6` (pinky), `+6 mm` along `+Y_link6` (palm), and `+6 mm` along `+Z_link6` (axial, ~41 mm effective adapter stack)**, while orientation (`quat="0 0 0 1"`) was already accurate to `< 1°`. Updating `<frame name="aero_hand_mount" pos="0.009 0.006 0.052" quat="0 0 0 1">` snapped all 4 fingertips + thumb + palm from `~10–14 px` (`wrist_cam`) / `~4–6 px` (`head_cam`) down to **`<= 1 px`** in both cameras simultaneously without invalidating any camera extrinsics.
- **Full 3-Camera Visual Models & Studio FOV Frustums:** Added recessed visual housings (`0` self-occlusion pixels verified via segmentation) and collision protection (`head_d455_col`, `head_mast_col`, `wrist_d435_col`) for all 3 cameras in `simulation/dragonbot/dragonbot.xml` (`head_cam` RealSense D455 + aluminum mast, `wrist_cam` RealSense D435 + white bracket, `base_cam` Logitech C930e). Added togglable 3D FOV frustum pyramids (`head_cam` cyan, `wrist_cam` amber, `base_cam` green — strictly outside each camera's own FOV with `0` self-occlusion), `hero_3q_cam` / `side_profile_cam` inspection views, and safe neutral-wrist unfold routing in `simulation/dragonbot_digital_twin/`.

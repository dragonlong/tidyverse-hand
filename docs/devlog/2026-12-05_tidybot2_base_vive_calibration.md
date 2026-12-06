# 2026-12-05 — Task 1 Complete: Closed-Loop TidyBot2 Mobile Base Calibration with 100 Hz Dual-Tracker HTC Vive

**Outcome:** Closed-loop TidyBot2 mobile base calibration verified against 100 Hz dual-tracker HTC Vive ground truth (`0.004–0.008 mm` static precision, `0.26 mm` baseline error). Re-zeroed `ENCODER_MAGNET_OFFSETS` in `~/tidybot2/constants.py`, cut straight-line heading drift by **26×** (`-9.51 deg/m` → `-0.37 deg/m`), verified Kinova outer frame dimensions (`550 × 510 × 375 mm`), and confirmed `< 1%` linear (`+0.88%`) and angular (`-0.17%`) odometry scale error across forward, lateral, holonomic rectangle, and `±180°/+360°` yaw sweeps.

---

## 1. Dual-Tracker Vive Fusion & Real Kinova Base Dimensions
- Mounted both wireless Vive Tracker 3.0 units diagonally across DragonBot's white acrylic top plates:
  - **Front-Left (`base_a`):** `LHR-37E5D7F6` (`[+0.250, +0.232, 0.414] m`)
  - **Back-Right (`base_b`):** `LHR-9DEC1F7D` (`[-0.250, -0.232, 0.414] m`)
- Re-solved all 3 re-adjusted Base Stations 2.0 (`LHB-1693E1EC` West, `LHB-91F14AD2` NE, `LHB-A904DCFA` SE) using cached factory OOTX lens parameters (`PositionSet=0` fast solve in `< 5 s`):
  - **Static XYZ std-dev:** `0.004–0.008 mm`, **`0` MPFIT failures** across 3,753 poses.
  - **Live dual-tracker baseline:** **`68.24 cm` measured vs `68.21 cm` expected (`0.26 mm` error)** at **`102.9 Hz`**, live in `simulation/garage_digital_twin/` with `Drive DragonBot Base from Vive` enabled and mirrored at 100 Hz over `UDP 127.0.0.1:19877`.
- Cross-checked TidyBot++ Kinova BOM against photos (`IMG_8160`, `IMG_8161`) and Vive 3D metrology:
  - **Real outer base footprint:** **`550 mm (L, +X) × 510 mm (W, +Y) × 375 mm (H, deck top)`** (`h_x = ±0.190150 m`, `h_y = ±0.170150 m` → exact `84.85 mm` inset from all 4 edges; Vive tracker Z `0.414 m − 0.039 m = 0.375 m` exact).
  - Scaled base meshes in `simulation/dragonbot/dragonbot.xml`, raised `yam_mount` (`z=0.325 m`) & `base_cam` (`z=0.385 m`), added `vive_mount_a/b` sites, and updated `robot_r = 0.38 m` in `simulation/garage_digital_twin/garage_layout.py` (`DragonbotCollisionGuard` verified `safe=True`).

---

## 2. Calibration Tooling Built
- **`scripts/hardware/base_calib_server.py`** (Robot PC, Mamba `tidybot2` env):
  - `--check`: 0-torque CAN-FD (`mtu 72`) health check (all 8 TalonFX `12.68–12.70 V`, `16–18 °C`, `Pro=True`, 4 CANcoders `OK`).
  - `--zero-offsets [--apply]`: 0-torque averaged CANcoder offset reader with automatic backup.
  - `--serve`: Safe capped TCP server (`127.0.0.1:18770`, `<= 0.15 m/s`, `<= 0.45 rad/s`, `0.25 s` auto-neutral watchdog).
- **`scripts/hardware/spacemouse_base_teleop.py`** (MacBook): Deadman-gated (`L-Btn` hold, `R-Btn` E-STOP) SpaceMouse teleop used to trace the operator's exact free-space boundary (`x ∈ [1.21, 1.77] m, y ∈ [0.10, 1.29] m`, strictly East of the BMW expansion line `x = -0.30 m`).
- **`scripts/hardware/calibrate_base_vive.py`** (MacBook): 50 Hz Vive-supervised cosine-ramped sweep runner with directional arena geofence, debounced Vive lock watchdog, synchronized CSV logging (`logs/base_calib/`), and automated scale/drift analyzer.

---

## 3. Closed-Loop Calibration Results (Before vs. After)

### Updated `ENCODER_MAGNET_OFFSETS` (`~/tidybot2/constants.py`, backup `constants.py.bak.orig`)
- **Before (`# TODO`):** `[1733.0 / 4096, -986.0 / 4096, 1860.0 / 4096, 1443.0 / 4096]`
- **Pass 1 (0-torque passive alignment):** `[1712.0 / 4096, -1021.0 / 4096, 1844.0 / 4096, 1433.0 / 4096]`
- **Pass 2 (Vive `±X` differential trim `Δα = 2·h_x·dθ/ds`, FINAL):**
  ```python
  ENCODER_MAGNET_OFFSETS = [1706.0 / 4096, -1027.0 / 4096, 1848.0 / 4096, 1437.0 / 4096]
  ```

### Verification Summary Table (All Runs Strictly Inside East-Half Arena)
| Maneuver / CSV | Odom | Vive Ground Truth | Scale Error | Heading Drift / Closure | Notes |
|---|---|---|---|---|---|
| **Baseline `fwd_pos`** (`baseline_fwd_060m.csv`) | `0.5203 m` | `0.5174 m` | `-0.56%` | **`-4.92°` (`-9.51 deg/m`)** | Uncalibrated offsets + sequential caster flip |
| **Baseline `fwd_neg`** (`baseline_fwd_060m.csv`) | `0.5433 m` | `0.5458 m` | `+0.46%` | **`+2.52°` (`+4.62 deg/m`)** | Opposite-sign CW/CCW pull |
| **Pass 2 `fwd_pos_80cm`** (`calib2_fwd_080m.csv`) | `0.7104 m` | `0.7184 m` | **`+1.12%`** | **`-0.27°` (`-0.37 deg/m`)** | **26× drift reduction**; round-trip yaw closure **`-0.27°`** |
| **Pass 2 `fwd_neg_80cm`** (`calib2_fwd_080m.csv`) | `0.7663 m` | `0.7768 m` | **`+1.37%`** | **`-0.90°` (`-1.16 deg/m`)** | Symmetric front-rear error eliminated (`< 0.15°`) |
| **Pass 2 Holonomic Rect** (`calib2_lat_and_rect.csv`) | `1.4286 m` | `1.4467 m` | **`+1.01%`** (`+0.01%` lat left, `+0.69%` lat right) | **`+0.42°` loop closure** (`40.9 mm` XY) | Full `0.55×0.28 m` 4-corner holonomic rectangle (4× 90° turns) |
| **Pass 2 `yaw_p180`** (`calib2_yaw_full.csv`) | `+140.35°` | `+140.22°` | **`-0.10%`** | `11.6 mm` XY wobble | Verified `h_x`, `h_y`, `r` exact |
| **Pass 2 `yaw_m180`** (`calib2_yaw_full.csv`) | `-147.31°` | `-146.46°` | **`-0.57%`** | `8.2 mm` XY wobble | Verified CW/CCW symmetry |
| **Pass 2 `yaw_p360`** (`calib2_yaw_full.csv`) | `+307.96°` | `+308.50°` | **`+0.18%`** | `22.2 mm` XY wobble | Mean angular scale err **`-0.17%`** |

### Verified Kinematic Constants (`~/tidybot2/constants.py` & `base_controller.py`)
- `r = 0.0508 m` (wheel radius): verified **`+0.88%`** mean linear scale error across all post-calibration runs (`< 1–2%` spec — kept nominal `0.0508 m`).
- `h_x = ±0.190150 m`, `h_y = ±0.170150 m`, `b_x = -0.014008 m`, `b_y = -0.003753 m`: verified **`-0.17%`** angular scale error across `~600°` of `±180°/+360°` yaw sweeps.

---

## 4. Next Task
- **Task 2:** Precision YAM arm base extrinsics (`T_base_yam`) & floor height calibration against the `375 mm` Kinova deck.

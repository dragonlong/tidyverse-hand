# Devlog — `2026-12-04` — HTC Vive Tracker 3.0 Sub-Millimeter Wireless Tracking & Garage 3D Twin

- **Date:** `2026-12-04`
- **Hardware:** 2× HTC Vive Tracker 3.0 (`LHR-9DEC1F7D`, `LHR-37E5D7F6`), 2× Valve Watchman Dongles (`9D35D86664`, `5E3E282372`), 4× SteamVR Base Station 2.0 (`LHB-1693E1EC`, `LHB-91F14AD2`, `LHB-A904DCFA`, and quarantined `LHB-A3C1D160`)
- **Host & Visualization:** MacBook Apple Silicon running native IOKit HIDAPI `libsurvive` (`~/.local/libsurvive`) + Garage MuJoCo Studio Digital Twin (`simulation/garage_digital_twin/`)

---

## Goals Completed Today
1. **Built Native Apple Silicon `libsurvive` (Zero SteamVR, Zero `sudo`):**
   - Compiled `hidapi` v0.16.0 (native macOS IOKit) + `cntools/libsurvive` into `~/.local/libsurvive` with `-DUSE_HIDAPI=ON` (bypassing macOS `LIBUSB_ERROR_ACCESS` without requiring root).
2. **Built Standalone Multi-Tracker Reader & 2-Tracker Base Estimator (`scripts/hardware/vive_tracker_reader.py`):**
   - Pure `ctypes` binding to `libsurvive.dylib` supporting 1, 2, or N Vive Trackers + solved Base Stations simultaneously, live `Hz` & battery readout, `--csv` trajectory logging, UDP JSON streaming (`127.0.0.1:19876`), safe idle-only dongle pairing (`--pair`), and `DualTrackerBaseEstimator` (diagonal rigid-body `(x, y, yaw)` fusion + mm-level baseline consistency residual).
3. **Built SteamVR Base Station 2.0 BLE Manager (`scripts/hardware/vive_basestation_ble.py`):**
   - Installed `bleak==3.1.0` in the Studio venv and wirelessly reconfigured all 4 factory Channel-1 colliding Base Stations to unique persistent channels over CoreBluetooth (zero paperclip poking), plus `--identify`, `--wake`, and `--sleep`.
4. **Diagnosed & Eliminated `2.4 m` Static Jitter -> `0.01 mm` (10-Micron!) Precision:**
   - Used `sensors-readout` to catch a `29°` (`0.51 rad`) double-hit optical anomaly (`var = 0.06`, missing Y-plane) on `LHB-A3C1D160`, traced physically to a **cracked front IR glass window**.
   - Quarantined/unplugged `LHB-A3C1D160` and re-solved fresh on the **3 healthy Base Stations** (`LHB-1693E1EC` Ch 1, `LHB-91F14AD2` Ch 2, `LHB-A904DCFA` Ch 4) -> static jitter dropped from `2446 mm` to **`0.01 mm` std-dev (`0.04 mm` peak-to-peak)** and **`0.009°` yaw std-dev** at **`100.7 Hz`** with **`0 / 414` MPFIT failures**.
5. **Integrated Live 3D Vive Visualization into Garage MuJoCo Studio (`simulation/garage_digital_twin/`):**
   - Added up to 4 color-coded live Vive Tracker 3.0 pucks (Emerald / Cyan / Amber / Magenta) with `14 cm` RGB XYZ orientation triads, 3D motion trail, solved Base Station markers, dual-tracker fused midpoint & heading arrow (`live_vive_fused_pose`), `wood_desk_vive_cam` preset camera, 1-click anchors (`Zero -> Wood Desk`, `Zero -> Arena`, `Zero -> Base`, `Save Calib`), **`Pair Idle Dongle`**, **`Re-Solve BS2`**, and **`Drive DragonBot Base from Vive`** toggle.

---

## Verified Hardware Snapshot (`2026-12-04`)

| Device | Serial | Channel / Dongle | Verified Status |
|---|---|---|---|
| **Base Station #1** | `LHB-1693E1EC` | **Ch 1** (`mode 0`) | **HEALTHY** (`var ~1e-9 rad²`, reference LH) |
| **Base Station #2** | `LHB-91F14AD2` | **Ch 2** (`mode 1`) | **HEALTHY** (`var ~1e-9 rad²`) |
| **Base Station #3** | `LHB-A904DCFA` | **Ch 4** (`mode 3`) | **HEALTHY** (`var ~5e-10 rad²`) |
| **Base Station #4** | `LHB-A3C1D160` | Ch 5 *(unplugged)* | **QUARANTINED** — cracked front IR window (`29°` ghost beam); keep unplugged |
| **Vive Tracker #1** | `LHR-9DEC1F7D` | Wireless → Dongle `9D35D86664` | **VERIFIED LIVE:** `0.01 mm` std, `0.009°` yaw std, `100.7 Hz`, `0/414` fails |
| **Vive Tracker #2** | `LHR-37E5D7F6` | Wireless → Dongle `5E3E282372` | **VERIFIED LIVE (Wireless):** Battery recovered to `42%` on 5V wall charger; paired & locked simultaneously with `#1` |

---

## Next Session Handoff: Step 4 — Closed-Loop Mobile Base Calibration (Task 1)

Start the next session with the following exact sequence:

1. **Pre-Flight Check (1 minute):**
   - Confirm the **3 healthy Base Stations** (`LHB-1693E1EC` Ch1, `LHB-91F14AD2` Ch2, `LHB-A904DCFA` Ch4) are powered on and rigid (and cracked `LHB-A3C1D160` stays unplugged).
   - Keep Watchman Dongles on USB extension cradles `> 30 cm` away from the USB 3.0 hub.
   - Check Tracker #2 (`LHR-37E5D7F6`) charge state: if awake on battery, pair to `5E3E282372` via `Pair Idle Dongle` (or `vive_tracker_reader.py --pair`). If Tracker #2's battery is worn out, either power it via DragonBot's onboard 5V USB port OR proceed immediately with **1-tracker mode** (Tracker #1 already has `0.009°` yaw precision!).
2. **Mount Tracker(s) on DragonBot Base & Align Garage Frame:**
   - Mount 2 trackers rigidly on opposite diagonal corners of the TidyBot2 top plate (default offsets `[+0.17, +0.17, 0.36]` and `[-0.17, -0.17, 0.36]`, `0.48 m` lever arm; measure exact ruler coordinates and save to `config/vive_calibration.json`).
   - Confirm `>= 1 m` clear floor space East of the BMW 330e line (`x > -0.30 m` — **TidyBot2 base has NO hardware E-stop!**).
   - Run `bash scripts/hardware/start_dragonbot_mac.sh --check-only`, then bring up `--with-base` at low speed (`<= 0.15 m/s`, `L-Btn Deadman` enabled).
3. **Closed-Loop Base Drift & Caster Magnet Offset Calibration:**
   - First re-zero `ENCODER_MAGNET_OFFSETS` in `~/tidybot2/constants.py` (straightedge alignment of all 4 casters).
   - Build & run a closed-loop calibration script (`scripts/hardware/calibrate_base_vive.py`) that commands slow, bounded straight-line (`+X`, `-X`, `+Y`, `-Y`, `0.6–1.0 m` @ `0.10–0.15 m/s`) and pure-yaw (`±90°`) motions while recording `0.01 mm` Vive ground truth vs TidyBot2 wheel odometry (`base_controller.py`), solving:
     - Residual straight-line lateral & yaw drift (verifying caster offsets),
     - Exact linear (`vx`, `vy`) and angular (`wz`) scale factors (`r`, `b_x`, `b_y`),
     - Closed-loop Vive-tracked waypoint tracking verification inside the Garage Digital Twin!

# Dragonbot Engineering Lessons Learned

> **Append-only, low-cost failure & fix ledger.** Whenever we hit a real bug, hardware quirk, or workflow pitfall, add one dated row/entry here so we never lose time to the same issue twice.

---

## Quick Index Table

| Date | Subsystem | Symptom | Root Cause | Permanent Fix / Rule |
|---|---|---|---|---|
| `2026-12-03` | **Aero Hand** | Fingers vibrated in place & HUD currents spiked to ~8,000 mA | Instant (0-debounce) `850 mA` auto-open guard tripped on normal 20 ms Feetech startup pulses, fighting 30 Hz target streaming in a 30–50 Hz reversal tug-of-war | Debounce sustained stall (`>1500 mA` for `0.8 s` or `>4500 mA` for `0.35 s`), latch open once instead of fighting, slew-limit sliders (`1.1 / s`), publish on-change only (`>= 0.015 rad`, `<= 20 Hz`) |
| `2026-12-03` | **Aero Hand** | Serial framing errors (`Expected 34, got 35/37`, read timeouts) | `FEEDBACK_HZ=50.0` (4 sequential serial reads = ~55 ms ≈ 18 Hz max) saturated the ESP32 USB-JTAG bus + 30 Hz redundant writes collided with reads | Set `FEEDBACK_HZ=20.0` in `02_aero_hand.sh` and gate `/right/joint_control` to on-change only |
| `2026-12-03` | **Aero Hand** | Continuous `-312 mA` idle thumb draw | `HAND_OPEN` sent `thumb_abd = 0.0°`, pressing thumb against its `0°` mechanical stop | Set `Open` thumb abduction to `0.12` (`~10°` / `0.18 rad`); idle draw dropped cleanly |
| `2026-12-03` | **TidyBot2 Base** | Phoenix 6 `RX_TIMEOUT` (`V=0.00V`) even though `candump can0` showed traffic | `can0` was activated as classic CAN (`mtu 16`), dropping 64-byte CAN-FD frames from TalonFX/CANcoders | Always bring up CANivore with `bitrate 1000000 dbitrate 2000000 fd on` (`mtu 72`) in `setup_can_by_serial.sh` + verify `mtu >= 72` in `04_mobile_base.sh` |
| `2026-12-03` | **CAN Bus Safety** | Risk of `can0` (Base) and `can1` (YAM) swapping across reboots | Linux assigns `can0`/`can1` by USB enumeration order | Lock by USB serial (`setup_can_by_serial.sh` + `99-dragonbot-can.rules`: `can0`=CANivore `29ca`, `can_yam`=YAM `004E003C594E501820313332`) AND refuse VID `29ca` inside `yam_safe_controller.py` |
| `2026-12-03` | **ROS2 Bash Scripts** | `/opt/ros/humble/setup.bash: AMENT_TRACE_SETUP_FILES: unbound variable` | `set -euo pipefail` (`-u`) aborts on unset ROS2 setup vars | Use `set -eo pipefail` (without `-u`) in any script sourcing `/opt/ros/humble/setup.bash` |
| `2026-12-03` | **ROS2 Python Env / DDS** | Nodes couldn't see each other or failed to import `rclpy`/`phoenix6` | `tidybot2` base requires Mamba `tidybot2` env + default FastDDS, while YAM/Hand use System Python + `ROS_DOMAIN_ID=15` | Hard-code env stripping/activation and `ROS_DOMAIN_ID=15` inside `01..04*.sh`; gate CycloneDDS behind `USE_CYCLONEDDS=1` |
| `2026-12-03` | **SpaceMouse Base Axis** | Base velocity axes swapped/scaled vs. body frame | `~/tidybot2/gamepad_teleop_spacemouse.py` maps Twist via `[-y, +x, -th] * [1.0, 1.0, 3.14]` | Added `base_cmd_mode:="spacemouse_raw"` exact inverse transform in `dragonbot_mac_bridge.py` |
| `2026-12-03` | **Studio Control UI** | Hard to tell which mode/preset button was selected or whether a click registered | Uniform ImGui button colors with no opacity/active highlight | Dim unselected toggles to `0.45` alpha, brighten active toggles (`1.0` alpha + `*` prefix), color-code safety buttons, and add `0.35 s` cyan click-flash in `viewer_plugin.py` |
| `2026-12-03` | **TidyBot2 Base** *(Resolved `2026-12-05`)* | Slight but obvious drift when commanding straight-line motion (`-9.51 deg/m` fwd, `+4.62 deg/m` rev) | `ENCODER_MAGNET_OFFSETS` in `~/tidybot2/constants.py` had `0.9°–3.1°` per-caster zero offsets (`+1.34°` front-vs-rear differential) | Calibrated to `[1706.0/4096, -1027.0/4096, 1848.0/4096, 1437.0/4096]` via 0-torque passive roll + Vive closed-loop differential trim → `-0.37 deg/m` settled straight drift, `+0.42°` 4-turn holonomic closure |
| `2026-12-04` | **HTC Vive / macOS `libsurvive`** | `LIBUSB_ERROR_ACCESS` claiming Watchman Dongle (`28de:2101`) on Apple Silicon macOS | macOS `AppleUserUSBHostHIDDevice` blocks unprivileged `libusb` kernel-driver detach without root/entitlement | Build `libsurvive` with `-DUSE_HIDAPI=ON` against native macOS IOKit `hidapi` (`~/.local/libsurvive`) for zero-`sudo` wireless & USB tracking |
| `2026-12-04` | **SteamVR Base Station 2.0** | `Warning: Two or more lighthouses are on channel 0` — tracking refuses to lock | All 4 factory Base Station 2.0 units default to Channel 1 (`ch 0`), colliding optically | Configure unique channels 1..N permanently over macOS CoreBluetooth via `scripts/hardware/vive_basestation_ble.py --assign-channels` (GATT `00001524-1212-efde-1523-785feabcd124`; `00001525` power is write-only) |
| `2026-12-04` | **HTC Vive Tracking Jitter** | Static wireless tracker teleported `8.0 m` peak-to-peak (`std = 2.4 m`, `714/818` MPFIT rejections) | Cracked front IR polycarbonate window on Base Station `LHB-A3C1D160` split its `850 nm` fan into a `29°` (`0.51 rad`) ghost beam (`var=0.06`, Y-plane missing), poisoning `config.json` (`trace=143`) | Always verify per-channel photodiode variance with `~/.local/libsurvive/bin/sensors-readout` (healthy `< 1e-8`). Unplugged/quarantined `LHB-A3C1D160` & cleared `config.json` → `0.01 mm` static std-dev, `0.009°` yaw std-dev, `0/414` failures |
| `2026-12-04` | **HTC Vive Tracker 3.0 Power/RF** | Tracker LED solid green on USB but `0 Hz` on Watchman; Tracker 2 (`LHR-37E5D7F6`) dies immediately when unplugged and exposes `0` HID interfaces on MacBook USB-C | Solid green *while plugged in* = 100% charged (powered OFF); deeply drained `0%` trackers enter `500 mA` trickle lockout on MacBook USB-C; USB 3.0 hubs radiate 2.4 GHz noise on Watchman band | Unplug to check real power state (press center button 1 s); recover `0%` trackers on a plain `5V` USB-A wall charger + 15 s VIVE button BMS reset; keep Watchman Dongles on extension cradles `> 30 cm` from USB 3.0 hubs |
| `2026-12-05` | **HTC Vive Re-Solve** | Deleting `~/.config/libsurvive/config.json` after moving tripods stalled >25 s waiting for OOTX; stale `PositionSet=1` caused `9.4 mm` baseline distortion & `+13 cm` Z tilt | Factory optical calibration (`fcal*`, `OOTXSet=1`) never changes when moving tripods, only `PositionSet` does | Keep cached `fcal*` & `OOTXSet=1` in `~/.config/libsurvive/config.json` and reset only `"PositionSet":"0"` on moved lighthouse(s) → `< 5 s` MPFIT convergence (`0.004–0.008 mm` std-dev) |
| `2026-12-05` | **TidyBot2 Caster Zeroing** | Blindly running `--zero-offsets` after a backward roll read `-178°` on all 4 casters (a 180° flip would invert trailing `b_x = -0.014 m` into unstable leading-caster flutter); active-drive `q_steer` cannot isolate magnet offset due to controller feedback & floor scrub | `q_steer = 0°` is trailing behind steer axis (`+X` forward push), while `-X` backward push self-aligns to `±180°`; `base_controller.py` drives measured `q_steer` to `q_eq` regardless of magnet offset | Always preview `--zero-offsets` before `--apply` to verify deltas are small (never `±180°`); measure true magnet offsets via 0-torque straight roll + closed-loop Vive `±X` differential yaw drift (`Δα = 2·h_x·dθ/ds`) |
| `2026-12-05` | **Vive Safety Watchdog** | Brief single-frame `15.2 mm` baseline blip during `+180°` yaw (YAM arm shadowing 1 of 3 Base Stations) aborted a clean sweep | Instant 0-debounce `15 mm` baseline threshold tripped on a single-frame optical transition | Keep `35 mm` instant abort + debounce `18 mm` for `0.25 s` in `calibrate_base_vive.py`; completed full `±180°/+360°` sweeps cleanly with `-0.17%` angular error |

---

## Detailed Lessons & Engineering Principles

### 1. Always Diagnose with Raw Telemetry Before Guessing
Logging `ActuatorStates` at 50 Hz during a tiny `2.4°` thumb step immediately revealed the alternating `+2431 mA / -3997 mA / -5063 mA` reversal pattern and `act[0]` bouncing back to `0°`, turning a mysterious "8,000 mA hardware fault" into a 5-minute deterministic software fix.

### 2. Safety Interlocks Must Be Asymmetric (Latch Safe, Never Oscillate)
A safety guard that tries to push an actuator back while a controller keeps pushing forward creates worst-case back-EMF current spikes. Proper safety pattern: **debounce transient spikes → latch fault state → send safe pose once → require explicit operator clear**.

### 3. Design Every Hardware Script to Be Self-Contained & Idempotent
Never depend on which conda env or `ROS_DOMAIN_ID` happens to be active in the terminal. Put environment setup, bus sanity checks (`mtu >= 72`, device serial match), and safe shutdown hooks directly inside `scripts/hardware/`.

### 4. Keep Hardware State Machine & Simulation Synced Early
Updating `dragonbot.xml` from real photos and verifying all 6 YAM joint signs + hand orientation at `0.25 rad/s` early guarantees that our 3D self-collision guard and Cartesian IK match physical reality before we start autonomous tasks.

---

## Template for Adding New Entries
```markdown
| `YYYY-MM-DD` | **Subsystem** | What went wrong / was observed | Verified root cause | Permanent code/process fix |
```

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
| `2026-12-03` | **TidyBot2 Base** *(Open — Task 1)* | Slight but obvious drift when commanding straight-line motion | `ENCODER_MAGNET_OFFSETS` in `~/tidybot2/constants.py` is still marked `# TODO` (small caster zero offset causes lateral/yaw coupling) | Re-zero all 4 casters with alignment jig + run `1.5 m` tape straight-line calibration in next session |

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

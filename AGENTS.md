# Dragonbot (`tidyverse-hand`) Workspace Rules & Learned Hardware Context

Always consult [`docs/KNOWLEDGE_BASE.md`](docs/KNOWLEDGE_BASE.md) and [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md) for detailed hardware measurements, calibration state, and past root causes.

## 1. Control Architecture & Workflow
- **MacBook (this workspace):** Primary control brain, MuJoCo Studio Digital Twin (`simulation/dragonbot_digital_twin/`), Cartesian IK, 3D self-collision guard (`collision_guard.py`), and native SpaceMouse Wireless BT HID (`spacemouse_hid.py`).
- **Robot PC (`dragonx@dragonx-MINI-S.local`, repo `/home/dragonx/tetheria/tidyverse-hand`):** Lightweight hardware drivers only, connected to MacBook over SSH tunnel `127.0.0.1:18765` (`dragonbot_mac_bridge.py`).
- **Code sync flow:** Edit & test on MacBook → `git push` → `git pull` + `colcon build` on Robot PC.

## 2. Verified Hardware, Bus & Python Environment Map
All ROS2 nodes MUST share **`ROS_DOMAIN_ID=15`** and default local **FastDDS** (do **not** source CycloneDDS unless `USE_CYCLONEDDS=1` everywhere).

| Subsystem | Serial / Port | Bus & Framing | Robot-PC Python Env |
|---|---|---|---|
| **TidyBot2 Base** | CANivore `DragonDrive` (`29ca:4481`, `A-F831FBCC50374E5320202047132E10FF-DragonDrive`) | `can0` — **CAN-FD** (`bitrate 1000000 dbitrate 2000000 fd on`, **`mtu 72`**; classic `mtu 16` causes Phoenix 6 `RX_TIMEOUT`) | **Mamba `tidybot2`** (`~/miniforge3/envs/tidybot2/bin/python`) |
| **I2RT YAM Arm** | `canable2` (`1d50:606f`, `004E003C594E501820313332`) | `can_yam` — Classic CAN `1000000` (driver refuses CANivore VID `29ca`) | **System Python** (`/usr/bin/python3`, conda stripped) |
| **Aero Hand Right** | `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_10:20:BA:05:57:6C-if00` | UART `921600`, **`FEEDBACK_HZ=20.0`** | **System Python** (`/usr/bin/python3`, conda stripped) |

## 3. Mandatory Physical Safety & Hardware Rules
1. **Base has NO hardware E-stop** (only YAM arm has a physical E-stop): never launch `04_mobile_base.sh` / `--with-base` without warning the user and confirming `>= 1 m` clear floor space. Always keep `L-Btn Deadman (Real)` enabled and start at low speed (`<= 0.15 m/s`).
2. **Never kill, restart, or toggle `can_yam` while `yam_safe_controller` holds an elevated arm:** always park smoothly to `[0..0]` first (`SAFE PARK [0..0]` or `scripts/hardware/stop_all.sh`).
3. **Always run passive read-only preflight first** after any reboot or wiring change (`bash scripts/hardware/start_dragonbot_mac.sh --check-only`).
4. **Never add instantaneous (0-debounce) overcurrent auto-open loops on Aero Hand:** Feetech HLS3606M servos emit brief 20–40 ms acceleration pulses (`> 850 mA`). Keep sustained-stall debounce (`> 1500 mA` for `0.8 s` or `> 4500 mA` for `0.35 s`), latch open once instead of fighting, publish `/right/joint_control` on-change only (`>= 0.015 rad`, `<= 20 Hz`), and keep `Open` thumb abduction off the `0°` hard stop (`~0.12` slider / `~10°`).
5. **ROS2 bash scripts:** Always use `set -eo pipefail` (never `-u`) before sourcing `/opt/ros/humble/setup.bash` to avoid `AMENT_TRACE_SETUP_FILES: unbound variable`.
6. **Base `/spacemouse/cmd_vel` convention:** `~/tidybot2/gamepad_teleop_spacemouse.py` maps Twist via `[-y, +x, -th] * [1.0, 1.0, 3.14]`; keep `base_cmd_mode:="spacemouse_raw"` in `dragonbot_mac_bridge.py`.
7. **MuJoCo Studio UI (`viewer_plugin.py`):** Maintain clear visual affordances—dim unselected toggle buttons (`0.45` alpha), highlight active toggles (`1.0` alpha + `*` prefix), color-code safety controls, and use `###` stable IDs.

## 4. Knowledge Accumulation Rule
At the end of any meaningful calibration, hardware fix, or manipulation milestone, update:
- [`docs/KNOWLEDGE_BASE.md`](docs/KNOWLEDGE_BASE.md) (verified parameters & status),
- [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md) (dated symptom → root cause → permanent fix), and
- [`docs/devlog/entries.json`](docs/devlog/entries.json) + a dated `docs/devlog/YYYY-MM-DD_<topic>.md` entry so [`docs/dashboard.html`](docs/dashboard.html) stays current.

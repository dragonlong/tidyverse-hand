# Dragonbot Verified Knowledge Base (Fresh-Session Context)

> **Purpose:** Single compact, **verified-only** reference file for starting a fresh AI or human engineering session without re-discovering hardware facts.
> **Last Updated:** `2026-12-05` | **Status:** Stages 0–3 + HTC Vive 3.0 dual-tracker (`0.004–0.008 mm` static, `0.26 mm` baseline err @ `102.9 Hz`) + **Task 1 Closed-Loop TidyBot2 Mobile Base Calibration VERIFIED** (`+0.88%` linear scale, `-0.17%` angular scale, `-0.37 deg/m` settled heading drift, `+0.42°` holonomic loop closure); ready for **`T_base_yam` (Task 2)**, 4 cameras, and real garage manipulation.

---

## 1. Host & Repo Topology
| Role | Host | Workspace Path | Notes |
|---|---|---|---|
| **Control Brain & Sim UI** | macOS MacBook (Apple Silicon) | `/Users/xiaolongli/projects/code/tidyverse-hand` | Runs MuJoCo Studio Digital Twin (`studiod.py`), Cartesian IK, 3D self-collision guard, native SpaceMouse BT HID. |
| **Hardware Drivers Only** | `dragonx@dragonx-MINI-S.local` (Ubuntu + ROS2 Humble) | `/home/dragonx/tetheria/tidyverse-hand` | Lightweight drivers only; synced from MacBook via GitHub (`git push` → `git pull` + `colcon build`). |
| **Legacy Base Code** | `dragonx@dragonx-MINI-S.local` | `/home/dragonx/tidybot2` | Contains `base_controller.py`, `constants.py`, `gamepad_teleop_spacemouse.py`. |
| **MacBook Studio Venv** | macOS MacBook | `/Users/xiaolongli/.gemini/antigravity/brain/1826a0f9-9ae1-419c-97ff-46c0888497cb/scratch/.venv/bin/python` | Python 3.13: `mujoco==4.0.1`, `mujoco-studio`, `mujoco-studio-wasm`, `hidapi==0.15.0`, `bleak==3.1.0`, `numpy`, `scipy`, `trimesh`. |
| **Native `libsurvive` (macOS)** | macOS MacBook (arm64) | `~/.local/libsurvive/lib/libsurvive.dylib` (`~/.local/libsurvive/bin/*`) | Built with `-DUSE_HIDAPI=ON` (native macOS IOKit `hidapi` v0.16.0, zero `sudo`, zero SteamVR). Cache: `~/.config/libsurvive/config.json`. |

---

## 2. Verified Hardware, Bus & Python Environment Map
- **ROS2 Domain & DDS:** `ROS_DOMAIN_ID=15`, default local **FastDDS** across ALL nodes (do **not** source `cyclonedds` unless `USE_CYCLONEDDS=1` everywhere).
- **SSH Bridge:** `127.0.0.1:18765` (MacBook `twin_client.py` ↔ SSH `-L 18765:127.0.0.1:18765` ↔ Robot-PC `dragonbot_mac_bridge.py`).

| Subsystem | Exact Hardware / USB Serial | Linux Device / Bus | Required Python Env | Verified Operating Spec |
|---|---|---|---|---|
| **TidyBot2 Base** | CTR CANivore `DragonDrive` (`29ca:4481`, `A-F831FBCC50374E5320202047132E10FF-DragonDrive`) | `can0` (**CAN-FD**, `bitrate 1000000 dbitrate 2000000 fd on`, **`mtu 72`**) | **Mamba `tidybot2`** (`~/miniforge3/envs/tidybot2/bin/python`) | 8× TalonFX (`12.12 V`, `19–21 °C`), 4× CANcoder (`OK`). Subscribes `/spacemouse/cmd_vel`. Auto-neutrals in `~0.25 s` if cmd stops. **NO hardware E-stop!** |
| **I2RT YAM 6-DOF Arm** | `canable2` `gs_usb` (`1d50:606f`, `004E003C594E501820313332`) | `can_yam` (Classic CAN `1000000`) | **System Python** (`/usr/bin/python3`, strip conda from `PATH`) | 6 motors (`DM4340`×3 + `DM4310`×3, `19–20 °C`). Topics: `/yam/joint_cmd`, `/yam/mode_cmd`, `/yam/joint_states` (`50 Hz`). **HAS hardware E-stop.** |
| **Aero Hand Right** | Espressif USB JTAG (`303a:1001`) | `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_10:20:BA:05:57:6C-if00` (`921600` baud) | **System Python** (`/usr/bin/python3`) | 7 Feetech HLS3606M actuators (`30–33 °C`). Topics: `/right/joint_control` (16 rad), `/right/actuator_states` (`20 Hz`). Normal peak `< 500 mA`, idle `< 250 mA`. |
| **SpaceMouse Wireless BT** | `3Dconnexion SpaceMouse Wireless BT` (`0x256f:0xc63a`, `usage_page=0x1, usage=0x8`) | MacBook native HID (13-byte combined 6-DOF report) | **MacBook Studio venv** (`hidapi`) | Owned exclusively by `studiod.py`. `L-Btn` = Deadman (Real), `R-Btn` = Instant Stop + E-STOP. |
| **HTC Vive Tracker 3.0 (#1)** | `LHR-9DEC1F7D` ↔ Watchman Dongle `9D35D86664` (`28de:2101`) | MacBook native IOKit HID (`libsurvive` `WM0`) | **MacBook Studio venv** (`ctypes` → `libsurvive.dylib`) | **Verified wireless:** `100.7 Hz`, **`0.01 mm` static std-dev**, **`0.009°` yaw std-dev**, `0/414` MPFIT failures. Keep dongle on extension cradle `> 30 cm` from USB 3.0 hub. |
| **HTC Vive Tracker 3.0 (#2)** | `LHR-37E5D7F6` ↔ Watchman Dongle `5E3E282372` (`28de:2101`) | MacBook native IOKit HID (`libsurvive` `WM1`) | **MacBook Studio venv** (`ctypes` → `libsurvive.dylib`) | **Verified wireless (`bat=42%` recovered on 5V wall charger!)** Paired & locked live alongside `#1` (`trace=0.0000215`, `0` errors). *(Note: MacBook USB-C trickle-lockout had misreported `0%`; plain 5V USB-A wall charger recovered battery normally.)* |
| **SteamVR Base Stations 2.0 (3× Active)** | `LHB-1693E1EC` (Ch 1), `LHB-91F14AD2` (Ch 2), `LHB-A904DCFA` (Ch 4) | Optical Lighthouse Gen 2 + BLE (`vive_basestation_ble.py`) | **MacBook Studio venv** (`bleak`) | All 3 healthy (`var ~5e-10..1e-9 rad²`, solved `trace=0.0000089`). **4th unit `LHB-A3C1D160` is UNPLUGGED/QUARANTINED** (cracked front IR glass caused `29°` ghost beam & `2.4 m` jitter). |

---

## 3. Verified Kinematics, Mounting & Calibration Parameters

### Current Baseline Parameters (As of `2026-12-05`)
| Parameter | Current Value | Source File | Calibration Status |
|---|---|---|---|
| **TidyBot2 Kinova Outer Frame** | **`550 mm (L, +X) × 510 mm (W, +Y) × 375 mm (H, deck)`** (`2× 550×230 mm` white top plates, `0.375 m` circumradius → `robot_r = 0.38 m`) | `simulation/dragonbot/dragonbot.xml`, `garage_layout.py` | **Verified** (BOM + photos + sub-mm Vive `68.24 cm` diag & `0.414 m` tracker Z) |
| **YAM Joint Limits (rad)** | Low: `[-2.60, 0.0, 0.0, -1.67, -1.55, -2.07]`<br>High: `[3.12, 3.64, 3.12, 1.55, 1.55, 2.07]` | `collision_guard.py`, `yam_safe_controller.py` | **Verified** (all 6 signs match sim 1-to-1) |
| **YAM Mount Pose (`T_base_yam`)** | `pos="0.06 0 0.325"` (raised +50 mm w/ 375 mm Kinova deck) | `simulation/dragonbot/dragonbot.xml` | **Needs Precision Calib (Task 2)** |
| **Wrist Adapter & Hand Mount** | `wrist_adapter` `35 mm`; `aero_hand_mount pos="0 0 0.046" quat="0 0 0 1"` (dorsal UP, palm DOWN, thumb LEFT `+Y`) | `simulation/dragonbot/dragonbot.xml` | **Verified** 1-to-1 at YAM `[0..0]` |
| **Aero Hand Open Safe Offset** | `thumb_abd = 0.12` slider (`~10°` / `0.18 rad`) | `sim_plugin.py`, `dragonbot_mac_bridge.py` | **Verified** (avoids `-312 mA` hard-stop preload) |
| **TidyBot2 `ENCODER_MAGNET_OFFSETS`** | **`[1706.0/4096, -1027.0/4096, 1848.0/4096, 1437.0/4096]`** (backup `constants.py.bak.orig`) | `~/tidybot2/constants.py:11` | **Verified (Task 1)** — settled straight drift `-0.37 deg/m` (down from `-9.51 deg/m`), `1.45 m` 4-turn holonomic closure `+0.42°` |
| **TidyBot2 Caster Geometry** | `h_x=±0.19015 m`, `h_y=±0.17015 m` (`84.85 mm` edge inset), `b_x=-0.014008`, `b_y=-0.003753`, `r=0.0508 m`, `250 Hz` | `~/tidybot2/constants.py`, `base_controller.py` | **Verified (Task 1)** — linear scale **`+0.88%`** (`< 1%`), angular scale **`-0.17%`** across `±180°/+360°` (`8–22 mm` XY wobble) |
| **SpaceMouse → Base Axis Mapping** | `gamepad_teleop_spacemouse.py` does `[-y, +x, -th] * [1.0, 1.0, 3.14]`; `dragonbot_mac_bridge.py` (`base_cmd_mode="spacemouse_raw"`) applies exact inverse; direct `Vehicle.set_target_velocity(..., frame='local')` matches body `(+vx, +vy, +wz)` 1:1 | `dragonbot_mac_bridge.py`, `spacemouse_base_teleop.py` | **Verified** (`vx`, `vy`, `wz` all match Digital Twin) |
| **4-Camera Extrinsics (`T_base_cam0..3`)** | Not yet calibrated on physical robot | TBD (`config/cameras.yaml` + `dragonbot.xml`) | **Queued (Task 3)** |
| **Garage Center Arena (with BMW 330e)** | BMW 330e G20 (`4.71 m × 1.83 m`, `2.07 m` mirrors, `67.5 cm` door/charge buffer); Opt 0 open center = `2.10 m × 3.40 m` (`7.14 m²`); recorded free calibration box `x ∈ [1.21, 1.77] m, y ∈ [0.10, 1.29] m` | `simulation/garage_digital_twin/` | **Verified in Sim + Live 3D Vive** |
| **HTC Vive 3-Station Ground Truth** | 3× BS 2.0 (`LHB-1693E1EC` Ch1 West `[0.32, 0.73, 1.13]`, `LHB-91F14AD2` Ch2 NE `[1.92, 1.99, 1.36]`, `LHB-A904DCFA` Ch4 SE `[1.85, -0.98, 1.25]`); `0.004–0.008 mm` static std-dev, `0` MPFIT failures; 2× wireless trackers mounted diagonally (`base_mount_a=[+0.250, +0.232, 0.414]` `LHR-37E5D7F6`, `base_mount_b=[-0.250, -0.232, 0.414]` `LHR-9DEC1F7D`, **`68.24 cm` vs `68.21 cm`, `0.26 mm` baseline err**); Garage frame in `config/vive_calibration.json` (`yaw=+87.98°`, `tx=1.542, ty=0.685, tz=0.207`); Studio mirrors 100 Hz telemetry on `UDP :19877` | `scripts/hardware/vive_tracker_reader.py`, `config/vive_calibration.json`, `simulation/garage_digital_twin/sim_plugin.py` | **Metrology-Verified & Aligned 1:1** |

---

## 4. Hard Safety Rules (Carry Into Every Session)
1. **Never kill/restart `yam_safe_controller` while the YAM arm is elevated** — always park to `[0..0]` first (`SAFE PARK [0..0]` or `stop_all.sh`).
2. **Never launch `04_mobile_base.sh` or `--with-base` without confirming `>= 1 m` clear floor space** (no hardware E-stop on base).
3. **Never run `setup_can_by_serial.sh` while `yam_safe_controller` is running** (toggling `can_yam` drops CAN heartbeat).
4. **Always run `start_dragonbot_mac.sh --check-only` (zero torque) before arming** after any reboot or wiring change.
5. **Dual 3D self-collision guard stays enabled** (`15 mm` body margin, `4 mm` 2-hop wrist margin, `25 mm` calib / `5 mm` pickup floor margin).

---

## 5. One-Click Commands Reference
```bash
# Once per Robot-PC boot (on dragonx@dragonx-MINI-S.local):
sudo bash ~/tetheria/tidyverse-hand/scripts/hardware/setup_can_by_serial.sh

# On MacBook:
bash scripts/hardware/start_dragonbot_mac.sh --check-only   # Passive preflight
bash scripts/hardware/start_dragonbot_mac.sh                # Arm + Hand + Studio (Base OFF)
bash scripts/hardware/start_dragonbot_mac.sh --with-base    # Full stack incl. Mobile Base
bash scripts/hardware/start_dragonbot_mac.sh --stop         # Drop-proof park + full stop

# HTC Vive 3D Tracking & Base Station BLE (MacBook Studio venv):
VENV=/Users/xiaolongli/.gemini/antigravity/brain/1826a0f9-9ae1-419c-97ff-46c0888497cb/scratch/.venv/bin/python
$VENV scripts/hardware/vive_basestation_ble.py --scan              # Check Base Station channels
$VENV scripts/hardware/vive_basestation_ble.py --assign-channels   # Assign unique Ch 1..N over BLE
$VENV scripts/hardware/vive_basestation_ble.py --wake / --sleep    # Wake or sleep Base Stations
$VENV scripts/hardware/vive_tracker_reader.py                      # Live CLI 6-DOF + UDP (:19876)
$VENV scripts/hardware/vive_tracker_reader.py --pair               # Pair idle Watchman dongle only

# Closed-Loop TidyBot2 Base Calibration (Robot PC + MacBook Vive UDP :19877):
# On Robot PC (Mamba tidybot2 env):
python ~/tetheria/tidyverse-hand/scripts/hardware/base_calib_server.py --check
python ~/tetheria/tidyverse-hand/scripts/hardware/base_calib_server.py --serve --max-lin 0.15 --max-ang 0.45
# On MacBook (with SSH -L 18770:127.0.0.1:18770 and Garage Studio running):
$VENV scripts/hardware/spacemouse_base_teleop.py --max-xy 0.15 --max-wz 0.45
$VENV scripts/hardware/calibrate_base_vive.py --test fwd --dist 0.80 --speed 0.12
$VENV scripts/hardware/calibrate_base_vive.py --analyze logs/base_calib/<file>.csv
```

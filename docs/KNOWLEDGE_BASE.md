# Dragonbot Verified Knowledge Base (Fresh-Session Context)

> **Purpose:** Single compact, **verified-only** reference file for starting a fresh AI or human engineering session without re-discovering hardware facts.
> **Last Updated:** `2026-12-03` | **Status:** Stages 0–3 verified live on physical Dragonbot; ready for precision calibration (Base drift, `T_base_yam`, 4 cameras, real garage manipulation).

---

## 1. Host & Repo Topology
| Role | Host | Workspace Path | Notes |
|---|---|---|---|
| **Control Brain & Sim UI** | macOS MacBook (Apple Silicon) | `/Users/xiaolongli/projects/code/tidyverse-hand` | Runs MuJoCo Studio Digital Twin (`studiod.py`), Cartesian IK, 3D self-collision guard, native SpaceMouse BT HID. |
| **Hardware Drivers Only** | `dragonx@dragonx-MINI-S.local` (Ubuntu + ROS2 Humble) | `/home/dragonx/tetheria/tidyverse-hand` | Lightweight drivers only; synced from MacBook via GitHub (`git push` → `git pull` + `colcon build`). |
| **Legacy Base Code** | `dragonx@dragonx-MINI-S.local` | `/home/dragonx/tidybot2` | Contains `base_controller.py`, `constants.py`, `gamepad_teleop_spacemouse.py`. |
| **MacBook Studio Venv** | macOS MacBook | `/Users/xiaolongli/.gemini/antigravity/brain/1826a0f9-9ae1-419c-97ff-46c0888497cb/scratch/.venv/bin/python` | Python 3.13: `mujoco==4.0.1`, `mujoco-studio`, `mujoco-studio-wasm`, `hidapi==0.15.0`, `numpy`, `scipy`, `trimesh`. |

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

---

## 3. Verified Kinematics, Mounting & Calibration Parameters

### Current Baseline Parameters (As of `2026-12-03`)
| Parameter | Current Value | Source File | Calibration Status |
|---|---|---|---|
| **YAM Joint Limits (rad)** | Low: `[-2.60, 0.0, 0.0, -1.67, -1.55, -2.07]`<br>High: `[3.12, 3.64, 3.12, 1.55, 1.55, 2.07]` | `collision_guard.py`, `yam_safe_controller.py` | **Verified** (all 6 signs match sim 1-to-1) |
| **YAM Mount Pose (`T_base_yam`)** | `pos="0.06 0 0.275"` (approx from photos) | `simulation/dragonbot/dragonbot.xml` | **Needs Precision Calib (Task 2)** |
| **Wrist Adapter & Hand Mount** | `wrist_adapter` `35 mm`; `aero_hand_mount pos="0 0 0.046" quat="0 0 0 1"` (dorsal UP, palm DOWN, thumb LEFT `+Y`) | `simulation/dragonbot/dragonbot.xml` | **Verified** 1-to-1 at YAM `[0..0]` |
| **Aero Hand Open Safe Offset** | `thumb_abd = 0.12` slider (`~10°` / `0.18 rad`) | `sim_plugin.py`, `dragonbot_mac_bridge.py` | **Verified** (avoids `-312 mA` hard-stop preload) |
| **TidyBot2 `ENCODER_MAGNET_OFFSETS`** | `[1733.0/4096, -986.0/4096, 1860.0/4096, 1443.0/4096]` (`# TODO`) | `~/tidybot2/constants.py:11` | **Needs Re-Zeroing (Task 1 — causes straight-line drift)** |
| **TidyBot2 Caster Geometry** | `b_x=-0.014008`, `b_y=-0.003753`, `r=0.0508 m`, `CONTROL_FREQ=250 Hz` | `~/tidybot2/base_controller.py` | **Needs 1.5 m Drift & Scale Check (Task 1)** |
| **SpaceMouse → Base Axis Mapping** | `gamepad_teleop_spacemouse.py` does `[-y, +x, -th] * [1.0, 1.0, 3.14]`; `dragonbot_mac_bridge.py` (`base_cmd_mode="spacemouse_raw"`) applies exact inverse | `dragonbot_mac_bridge.py` | **Verified** (`vx`, `vy`, `wz` all match Digital Twin) |
| **4-Camera Extrinsics (`T_base_cam0..3`)** | Not yet calibrated on physical robot | TBD (`config/cameras.yaml` + `dragonbot.xml`) | **Queued (Task 3)** |
| **Garage Center Arena (with BMW 330e)** | BMW 330e G20 (`4.71 m × 1.83 m`, `2.07 m` mirrors, `67.5 cm` door/charge buffer); Opt 0 open center = `2.10 m × 3.40 m` (`7.14 m²`) | `simulation/garage_digital_twin/` | **Verified in Sim** |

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
```

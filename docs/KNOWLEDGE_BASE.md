# Dragonbot Verified Knowledge Base (Fresh-Session Context)

> **Purpose:** Single compact, **verified-only** reference file for starting a fresh AI or human engineering session without re-discovering hardware facts.
> **Last Updated:** `2026-12-06` | **Status:** Stages 0–3 + HTC Vive 3.0 dual-tracker (`0.004–0.008 mm` static, `0.26–0.37 mm` baseline err @ `102.9 Hz`) + **Task 1 TidyBot2 Base VERIFIED** (`+0.88%` lin, `-0.17%` ang, `-0.37 deg/m` drift) + **Task 2 `T_base_yam` VERIFIED** (`1.87 mm` RMS / `2.24 mm` LOOCV, `J4=-5.50°` baked) + **Task 3 3-Camera RGB-D Intrinsics & Hand-Eye Extrinsics VERIFIED** (`base_cam` `0.22 px` intr / `0.52 px` bridge; `head_cam` `0.26 px` BA / `0.33 px` LOOCV; `wrist_cam` `1.41 px` BA / `+0.3 mm` D435 depth; `1.79 px` / `6.1 mm` 3-cam loop closure); ready for **Task 4 Real Garage Manipulation**.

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
- **SSH Control Bridge:** `127.0.0.1:18765` (MacBook `twin_client.py` ↔ SSH `-L 18765:127.0.0.1:18765` ↔ Robot-PC `dragonbot_mac_bridge.py`).
- **SSH Camera RGB-D Bridge:** `127.0.0.1:18775` (MacBook `camera_client.py` / browser dashboard ↔ SSH `-L 18775:127.0.0.1:18775` with `aes128-gcm` + `IPQoS=none` ↔ Robot-PC `camera_stream_server.py` in tmux `dragonbot_cams`).

| Subsystem | Exact Hardware / USB Serial | Linux Device / Bus | Required Python Env | Verified Operating Spec |
|---|---|---|---|---|
| **TidyBot2 Base** | CTR CANivore `DragonDrive` (`29ca:4481`, `A-F831FBCC50374E5320202047132E10FF-DragonDrive`) | `can0` (**CAN-FD**, `bitrate 1000000 dbitrate 2000000 fd on`, **`mtu 72`**) | **Mamba `tidybot2`** (`~/miniforge3/envs/tidybot2/bin/python`) | 8× TalonFX (`12.12 V`, `19–21 °C`), 4× CANcoder (`OK`). Subscribes `/spacemouse/cmd_vel`. Auto-neutrals in `~0.25 s` if cmd stops. **NO hardware E-stop!** |
| **I2RT YAM 6-DOF Arm** | `canable2` `gs_usb` (`1d50:606f`, `004E003C594E501820313332`) | `can_yam` (Classic CAN `1000000`) | **System Python** (`/usr/bin/python3`, strip conda from `PATH`) | 6 motors (`DM4340`×3 + `DM4310`×3, `19–20 °C`). Topics: `/yam/joint_cmd`, `/yam/mode_cmd`, `/yam/joint_states` (`50 Hz`). **HAS hardware E-stop.** |
| **Aero Hand Right** | Espressif USB JTAG (`303a:1001`) | `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_10:20:BA:05:57:6C-if00` (`921600` baud) | **System Python** (`/usr/bin/python3`) | 7 Feetech HLS3606M actuators (`30–33 °C`). Topics: `/right/joint_control` (16 rad), `/right/actuator_states` (`20 Hz`). Normal peak `< 500 mA`, idle `< 250 mA`. |
| **Global Head Camera (`head_cam`)** | Intel RealSense D455 (`8086:0b5c`, S/N `318122301218`, FW `5.17.0.10`) | USB **2.1** (direct PC port; USB-C cable is USB 2.0-only — swap cable for HD) | **System Python** (`/usr/bin/python3`, `pyrealsense2`) | Rear mast, `pos=[-0.2259, +0.1486, +1.2582] m`, `rpy=[-111.15°, -0.19°, -93.41°]` (**`0.257 px` BA / `0.328 px` LOOCV**). `640×480@15fps`, `fx=384.41`, `fy=383.82`, `fovy=64.03°`. **OCC+Tare flashed to EEPROM (`2026-12-06`, `health=-0.032 / +0.025`, backup `/home/dragonx/d455_318122301218_calib_backup.bin`):** `84.8%` valid depth, bare floor dead-flat (`+0.10°`, `std=4.4 mm`, `-2.2%` residual scale inside D455 spec). |
| **Wrist Camera (`wrist_cam`)** | Intel RealSense D435 (`8086:0b07`, S/N `332322072836`, FW `5.17.0.10`) | USB **3.2** (`Bus 002`, `video0..5`) | **System Python** (`/usr/bin/python3`, `pyrealsense2`) | Eye-in-hand on `link_6`, `pos=[+0.0851, +0.0886, -0.0183] m`, `rpy=[-7.08°, +0.62°, +154.01°]` (**`1.407 px` BA / `2.022 px` LOOCV**; D435 depth matches Board A to **`+0.3 mm`**). Keep raw unrotated; eased USB-C cable verified rigid (`<= 2 px` fingertip shift, `88–92%` valid depth) across **`J6 ∈ [-73°, +93°]`** (starts light `9 px` pull only past `-85°`). |
| **Mobile Base Camera (`base_cam`)** | Logitech Webcam C930e (`046d:0843`, S/N `881237AE`) | `/dev/v4l/by-id/usb-046d_Logitech_Webcam_C930e_881237AE-video-index0` (`video12`) | **System Python** (`/usr/bin/python3`, `cv2` V4L2) | Front-center under top rail (`base_link`), `pos=[+0.2179, -0.0359, +0.3129] m`, `rpy=[-115.01°, -0.78°, -91.43°]` (**`0.523 px` bridge**). `640×480@15fps` MJPG, `focus=0`, calibrated ChArUco intrinsics (**`0.218 px` RMS**, `fx=507.81`, `fy=507.90`, `fovy=50.58°`). |
| **SpaceMouse Wireless BT** | `3Dconnexion SpaceMouse Wireless BT` (`0x256f:0xc63a`, `usage_page=0x1, usage=0x8`) | MacBook native HID (13-byte combined 6-DOF report) | **MacBook Studio venv** (`hidapi`) | Owned exclusively by `studiod.py`. `L-Btn` = Deadman (Real), `R-Btn` = Instant Stop + E-STOP. |
| **HTC Vive Tracker 3.0 (#1)** | `LHR-9DEC1F7D` ↔ Watchman Dongle `9D35D86664` (`28de:2101`) | MacBook native IOKit HID (`libsurvive` `WM0`) | **MacBook Studio venv** (`ctypes` → `libsurvive.dylib`) | **Verified wireless:** `100.7 Hz`, **`0.01 mm` static std-dev**, **`0.009°` yaw std-dev**, `0/414` MPFIT failures. Keep dongle on extension cradle `> 30 cm` from USB 3.0 hub. |
| **HTC Vive Tracker 3.0 (#2)** | `LHR-37E5D7F6` ↔ Watchman Dongle `5E3E282372` (`28de:2101`) | MacBook native IOKit HID (`libsurvive` `WM1`) | **MacBook Studio venv** (`ctypes` → `libsurvive.dylib`) | **Verified wireless (`bat=42%` recovered on 5V wall charger!)** Paired & locked live alongside `#1` (`trace=0.0000215`, `0` errors). *(Note: MacBook USB-C trickle-lockout had misreported `0%`; plain 5V USB-A wall charger recovered battery normally.)* |
| **SteamVR Base Stations 2.0 (3× Active)** | `LHB-1693E1EC` (Ch 1), `LHB-91F14AD2` (Ch 2), `LHB-A904DCFA` (Ch 4) | Optical Lighthouse Gen 2 + BLE (`vive_basestation_ble.py`) | **MacBook Studio venv** (`bleak`) | All 3 healthy (`var ~5e-10..1e-9 rad²`, solved `trace=0.0000089`). **4th unit `LHB-A3C1D160` is UNPLUGGED/QUARANTINED** (cracked front IR glass caused `29°` ghost beam & `2.4 m` jitter). |

---

## 3. Verified Kinematics, Mounting & Calibration Parameters

### Current Baseline Parameters (As of `2026-12-06`)
| Parameter | Current Value | Source File | Calibration Status |
|---|---|---|---|
| **TidyBot2 Kinova Outer Frame** | **`550 mm (L, +X) × 510 mm (W, +Y) × 378.7 mm (H, acrylic deck top)`** (`2× 550×230 mm` white top plates, `0.375 m` circumradius → `robot_r = 0.38 m`) | `simulation/dragonbot/dragonbot.xml`, `garage_layout.py` | **Verified** (BOM + photos + direct Vive floor-touch `H_deck = 37.87 cm`) |
| **YAM Joint Limits (rad)** | Low: `[-2.60, 0.0, 0.0, -1.67, -1.55, -2.07]`<br>High: `[3.12, 3.64, 3.12, 1.55, 1.55, 2.07]` | `collision_guard.py`, `yam_safe_controller.py` | **Verified** (all 6 signs match sim 1-to-1) |
| **YAM Mount Pose (`T_base_yam`) & `J4` Offset** | `yam_mount pos="0.112393 -0.016004 0.375976" quat="0.999017 -0.000727 -0.000044 -0.044333"` (`roll=-0.08°, pitch=-0.01°, yaw=-5.08°`); `link_4` static `quat="0.998850 0 -0.047952 0"` (`-5.50°` J4 zero offset) | `simulation/dragonbot/dragonbot.xml`, `config/t_base_yam.json` | **Verified (Task 2)** — 17-pose settle-gated Vive sweep + floor touch: **`1.87 mm` RMS, `2.24 mm` LOOCV** (`CollisionGuard` PASS) |
| **Wrist Adapter & Hand Mount** | Home-printed `wrist_adapter` (`41 mm` effective stack); `aero_hand_mount pos="0.009 0.006 0.052" quat="0 0 0 1"` (`+9 mm +X` pinky, `+6 mm +Y` palm, `+6 mm +Z` axial vs nominal `0 0 0.046`; `< 1°` rot err; dorsal UP, palm DOWN, thumb LEFT `+Y`) | `simulation/dragonbot/dragonbot.xml` | **Calibrated (2026-12-06)** — dual-camera (`head_cam` 4 poses + `wrist_cam`) overlay locked to `<= 1 px` on all 4 fingers & thumb |
| **Aero Hand Open Safe Offset** | `thumb_abd = 0.12` slider (`~10°` / `0.18 rad`) | `sim_plugin.py`, `dragonbot_mac_bridge.py` | **Verified** (avoids `-312 mA` hard-stop preload) |
| **TidyBot2 `ENCODER_MAGNET_OFFSETS`** | **`[1706.0/4096, -1027.0/4096, 1848.0/4096, 1437.0/4096]`** (backup `constants.py.bak.orig`) | `~/tidybot2/constants.py:11` | **Verified (Task 1)** — settled straight drift `-0.37 deg/m` (down from `-9.51 deg/m`), `1.45 m` 4-turn holonomic closure `+0.42°` |
| **TidyBot2 Caster Geometry** | `h_x=±0.19015 m`, `h_y=±0.17015 m` (`84.85 mm` edge inset), `b_x=-0.014008`, `b_y=-0.003753`, `r=0.0508 m`, `250 Hz` | `~/tidybot2/constants.py`, `base_controller.py` | **Verified (Task 1)** — linear scale **`+0.88%`** (`< 1%`), angular scale **`-0.17%`** across `±180°/+360°` (`8–22 mm` XY wobble) |
| **SpaceMouse → Base Axis Mapping** | `gamepad_teleop_spacemouse.py` does `[-y, +x, -th] * [1.0, 1.0, 3.14]`; `dragonbot_mac_bridge.py` (`base_cmd_mode="spacemouse_raw"`) applies exact inverse; direct `Vehicle.set_target_velocity(..., frame='local')` matches body `(+vx, +vy, +wz)` 1:1 | `dragonbot_mac_bridge.py`, `spacemouse_base_teleop.py` | **Verified** (`vx`, `vy`, `wz` all match Digital Twin) |
| **3-Camera Intrinsics & Extrinsics** | `head_cam` `[-0.2259,+0.1486,+1.2582] m` (`0.257 px` BA / `0.328 px` LOOCV); `wrist_cam` on `link_6` `[+0.0851,+0.0886,-0.0183] m` (`1.407 px` BA, `+0.3 mm` D435 depth, `wrist_d435_col` box added); `base_cam` `[+0.2179,-0.0359,+0.3129] m` (`0.218 px` intr / `0.523 px` bridge); 3-cam loop closure **`1.79 px` (`6.1 mm` @ `1.32 m`)** | `config/cameras.yaml`, `simulation/dragonbot/dragonbot.xml`, `scripts/calibration/sweep_hand_eye.py` | **Verified (Task 3)** — MuJoCo overlays `1–5 px`, `CollisionGuard` PASS |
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

# Multi-Camera Live RGB-D Streaming (Robot PC :18775 <-> MacBook SSH Tunnel):
bash scripts/hardware/start_cameras_mac.sh --check                           # Passive camera registry check
bash scripts/hardware/start_cameras_mac.sh                                   # Start server + tunnel (http://127.0.0.1:18775/)
bash scripts/hardware/start_cameras_mac.sh --stop                            # Stop camera server + tunnel
/opt/homebrew/bin/python3.12 scripts/hardware/camera_client.py --list        # Show registered cameras & live FPS
/opt/homebrew/bin/python3.12 scripts/hardware/camera_client.py --view        # Live MacBook OpenCV RGB-D grid
/opt/homebrew/bin/python3.12 scripts/hardware/camera_client.py --snapshot logs/cam_snap  # Save RGB + metric Depth (.npy/.png)
/opt/homebrew/bin/python3.12 scripts/hardware/camera_client.py --bench --scale 0.5 --depth-mode inv8 --quality 75

# Task 3 Camera Intrinsics & Hand-Eye Calibration (directly from MacBook via :18775 lossless PNG + :18765 YAM):
PY=/opt/homebrew/bin/python3.12
$PY scripts/calibration/calibrate_hand_eye.py intrinsics --cam base_cam --source server --board board_A
$PY scripts/calibration/calibrate_hand_eye.py capture --cam wrist_cam --board board_A --source server --save-depth --out-dir logs/hand_eye/wrist_cam
$PY scripts/calibration/calibrate_hand_eye.py solve   --cam wrist_cam --mode eye_in_hand --board board_A --session-dir logs/hand_eye/wrist_cam --apply-xml
$PY scripts/calibration/calibrate_hand_eye.py capture --cam head_cam  --board board_B --source server --save-depth --out-dir logs/hand_eye/head_cam
$PY scripts/calibration/calibrate_hand_eye.py solve   --cam head_cam  --mode eye_to_hand --board board_B --session-dir logs/hand_eye/head_cam --apply-xml

# Whole-System Calibration BIST & Real-World Health Check (see docs/CALIBRATION_VERIFICATION_RUNBOOK.md):
$VENV scripts/calibration/verify_system_calibration.py --mode config        # Tier 0 (<1s): XML<->JSON parity + CollisionGuard
$PY   scripts/calibration/verify_system_calibration.py --mode replay        # Offline regression on saved real garage logs
$PY   scripts/calibration/verify_system_calibration.py --mode quick         # Tier 1 (15s, zero motion): 3-cam loop + D455/D435 depth + hand
$PY   scripts/calibration/verify_system_calibration.py --mode arm           # Tier 2 (45s): 3-pose stationarity + J6 flex + droop + dual-depth
$PY   scripts/calibration/verify_system_calibration.py --mode touch-demo    # Visual proof: hover 50mm above Board A seen by head_cam

# Closed-Loop TidyBot2 Base Calibration (Robot PC + MacBook Vive UDP :19877):
# On Robot PC (Mamba tidybot2 env):
python ~/tetheria/tidyverse-hand/scripts/hardware/base_calib_server.py --check
python ~/tetheria/tidyverse-hand/scripts/hardware/base_calib_server.py --serve --max-lin 0.15 --max-ang 0.45
# On MacBook (with SSH -L 18770:127.0.0.1:18770 and Garage Studio running):
$VENV scripts/hardware/spacemouse_base_teleop.py --max-xy 0.15 --max-wz 0.45
$VENV scripts/hardware/calibrate_base_vive.py --test fwd --dist 0.80 --speed 0.12
$VENV scripts/hardware/calibrate_base_vive.py --analyze logs/base_calib/<file>.csv
```

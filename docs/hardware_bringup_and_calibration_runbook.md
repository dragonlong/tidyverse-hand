# Dragonbot Operations, Bring-Up, Safety & Calibration Runbook

> **Architecture:** **MacBook** = primary control brain, MuJoCo Studio Digital Twin UI, Cartesian IK, 3D self-collision guard, and SpaceMouse HID reader. **Robot PC (`dragonx@dragonx-MINI-S.local`)** = lightweight hardware drivers only (`yam_safe_controller`, `aero_hand_node`, TidyBot2 base driver, and `dragonbot_mac_bridge` over an SSH TCP tunnel on `127.0.0.1:18765`).

---

## Table of Contents
1. [Summary of Features & Fixes Added](#1-summary-of-features--fixes-added)
2. [Hardware, Bus & Python Environment Map](#2-hardware-bus--python-environment-map)
3. [One-Click Auto-Start, Preflight & Safe Shutdown](#3-one-click-auto-start-preflight--safe-shutdown)
4. [Safe Operating Procedures & Emergency Stops](#4-safe-operating-procedures--emergency-stops)
5. [Code Update & Git Sync Workflow](#5-code-update--git-sync-workflow)
6. [Verified Basic Bring-Up Calibration (Stages 0–3)](#6-verified-basic-bring-up-calibration-stages-03)
7. [Next-Phase Precision Calibration & Manipulation Roadmap](#7-next-phase-precision-calibration--manipulation-roadmap)

---

## 1. Summary of Features & Fixes Added

All items below were implemented, tested in simulation, and verified live on the physical Dragonbot:

| Area | Feature / Fix | Key Files |
|---|---|---|
| **MacBook Digital Twin & UI** | Interactive MuJoCo Studio control panel (`Sync Twin <- Real`, `ARM / DISARM / SAFE PARK / E-STOP`, Joint Jog `±5°`, Cartesian IK, Aero Hand sliders/presets, SpaceMouse HUD, real-time telemetry overlay). | `simulation/dragonbot_digital_twin/{sim_plugin.py, viewer_plugin.py, twin_client.py, messages.py}` |
| **Dual 3D Self-Collision Guard** | Convex-hull MuJoCo self-collision (`15 mm` body margin, `4 mm` 2-hop wrist margin, configurable `25 mm / 5 mm` floor margin) + swept-path target projection enforced on **both** MacBook and Robot PC. | `simulation/dragonbot_digital_twin/collision_guard.py`, `ros2/src/robot_arms/robot_arms/yam_safe_controller.py` |
| **Drop-Proof YAM Arm Driver** | Replaces naive Gello controller: serial-locked to YAM `can_yam` (refuses CANivore), zero startup jump, hard speed cap (`0.25–0.40 rad/s`), command timeout hold (`0.5 s`), and smooth cosine park to `[0..0]` on `park` / `SIGINT` / `SIGTERM`. | `ros2/src/robot_arms/robot_arms/yam_safe_controller.py`, `scripts/hardware/01_yam_arm.sh` |
| **Aero Hand Smoothness & Current Fix** | Eliminated 30–50 Hz finger vibration & ~8,000 mA back-EMF reversal spikes caused by an instant `850 mA` auto-open fight loop and 50 Hz serial saturation. Now uses `20 Hz` polling, on-change publishing (`>= 0.015 rad`, `<= 20 Hz`), smooth slider slew limiting (`1.1 / s`), sustained-only stall latching (`> 1500 mA` for `0.8 s` or `> 4500 mA` for `0.35 s`), and `Open` thumb abduction offset (`0.12` ≈ 10° off hard stop). | `ros2/src/dragonbot_teleop/dragonbot_teleop/dragonbot_mac_bridge.py`, `scripts/hardware/02_aero_hand.sh`, `simulation/dragonbot_digital_twin/sim_plugin.py` |
| **Deterministic Serial-Locked CAN + CAN-FD** | Locks `can0` (`CANivore DragonDrive`, CAN-FD `1M/2M`, `mtu 72`) and `can_yam` (`canable2`, `1M`) strictly by USB serial + udev rules so arm and base CAN buses can never swap. | `scripts/hardware/setup_can_by_serial.sh`, `scripts/hardware/99-dragonbot-can.rules` |
| **Native MacBook SpaceMouse Base Teleop** | Direct macOS `hidapi` reader for `3Dconnexion SpaceMouse Wireless BT` (`0x256f:0xc63a`) with `L-Btn Deadman`, `R-Btn E-STOP`, speed sliders, and exact axis transform matching `~/tidybot2/gamepad_teleop_spacemouse.py`. | `simulation/dragonbot_digital_twin/spacemouse_hid.py`, `scripts/hardware/04_mobile_base.sh` |
| **Physical Hand Mounting Synced to Sim** | Updated `dragonbot.xml` `yam_mount`, `wrist_adapter` (`35 mm`), and `aero_hand_mount` (`quat="0 0 0 1"`, dorsal UP, palm DOWN, thumb LEFT `+Y`) to match real Dragonbot 1-to-1. | `simulation/dragonbot/dragonbot.xml` |
| **Garage Digital Twin & Mobile Shoe-Tidy Sim** | Modeled real garage with BMW 330e (G20) + open center debugging arena (`2.10 m × 3.40 m`, Opt 0) and upgraded mobile shoe-tidying controller to `HolonomicBaseController`. | `simulation/garage_digital_twin/`, `simulation/dragonbot_shoe_tidy/` |
| **One-Click Launch, Preflight & Safe Stop** | Added one-click MacBook + Robot-PC launchers, `--check-only` passive hardware preflight, and drop-proof `stop_all.sh`. | `scripts/hardware/{start_dragonbot_mac.sh, launch_all.sh, stop_all.sh, 04_mobile_base.sh}` |

---

## 2. Hardware, Bus & Python Environment Map

All ROS2 nodes use **`ROS_DOMAIN_ID=15`** and default local **FastDDS** (do **not** source `cyclonedds` unless `USE_CYCLONEDDS=1` is set across every node).

| Subsystem | Device / USB Serial | Linux Interface / Port | Robot-PC Python Env | ROS2 Topics | Driver Script |
|---|---|---|---|---|---|
| **TidyBot2 Mobile Base** | CTR CANivore `DragonDrive` (`29ca:4481`, `A-F831FBCC50374E5320202047132E10FF-DragonDrive`) | `can0` (**CAN-FD** `1M / 2M`, `mtu 72`) | **Mamba `tidybot2`** (`phoenix6`, `ruckig`, `rclpy`) | Sub: `/spacemouse/cmd_vel` (`Twist`) | `scripts/hardware/04_mobile_base.sh` (`~/tidybot2/gamepad_teleop_spacemouse.py`) |
| **I2RT YAM 6-DOF Arm** | `canable2` `gs_usb` (`1d50:606f`, `004E003C594E501820313332`) | `can_yam` (Classic CAN `1M`) | **System Python** (`/usr/bin/python3` + ROS2 Humble) | Sub: `/yam/joint_cmd`, `/yam/mode_cmd`<br>Pub: `/yam/joint_states` (`50 Hz`) | `scripts/hardware/01_yam_arm.sh` (`yam_safe_controller`) |
| **Aero Hand Right (16-DOF / 7 actuators)** | Espressif USB JTAG (`303a:1001`) | `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_10:20:BA:05:57:6C-if00` (`921600` baud) | **System Python** (`/usr/bin/python3` + ROS2 Humble) | Sub: `/right/joint_control` (16 rad)<br>Pub: `/right/actuator_states` (`20 Hz`) | `scripts/hardware/02_aero_hand.sh` (`aero_hand_node`) |
| **MacBook TCP Bridge** | Loopback TCP over SSH tunnel | `127.0.0.1:18765` | **System Python** (`/usr/bin/python3` + ROS2 Humble) | Bridges all topics above @ `30 Hz` telemetry | `scripts/hardware/03_mac_bridge.sh` (`dragonbot_mac_bridge`) |
| **SpaceMouse Wireless BT** | `3Dconnexion SpaceMouse Wireless BT` (`0x256f:0xc63a`) | MacBook native HID (owned by `studiod`) | **MacBook Studio venv** (`hidapi`, `mujoco-studio`) | Streams via `twin_client.py` → `/spacemouse/cmd_vel` | `simulation/dragonbot_digital_twin/spacemouse_hid.py` |

---

## 3. One-Click Auto-Start, Preflight & Safe Shutdown

### Step 0 — Physical Pre-Power Checklist
1. Place the **YAM arm E-stop** in immediate reach.
2. Confirm **>= 1.0 m clear floor space** around the mobile base (there is **no hardware E-stop on the base**).
3. Gently fold the YAM arm near zero-joint home **`[0, 0, 0, 0, 0, 0]`** with no taut hand/camera cables.
4. Power on Robot PC, YAM arm (24 V), Aero Hand, and TidyBot2 base (`>= 11.5 V` battery).

### Step 1 — Post-Reboot CAN Bus Activation (Once per Robot PC Boot)
On `dragonx@dragonx-MINI-S.local`, activate both CAN buses with deterministic serial mapping (`can0` in **CAN-FD `mtu 72`** and `can_yam` at `1 Mbps`):

```bash
sudo bash ~/tetheria/tidyverse-hand/scripts/hardware/setup_can_by_serial.sh
```

*(Wait until `can0` shows `UP` with `CAN-FD 1M/2M` and `can_yam` shows `UP` at `1 Mbps`. Never run `setup_can_by_serial.sh` while `yam_safe_controller` is actively holding an elevated arm!)*

### Step 2 — One-Click Passive Preflight Check (Zero Torque / Zero Motion)
Run from your **MacBook** repo root before every session to verify SSH, CAN serials, `can0` CAN-FD `mtu 72`, all 6 YAM encoders + temperatures, Aero Hand serial, and all 8 TalonFX (`V`, `°C`) + 4 CANcoders:

```bash
bash scripts/hardware/start_dragonbot_mac.sh --check-only
```

### Step 3 — One-Click Auto-Start (From MacBook)
Starts the Robot-PC `tmux` session (`dragonbot_hw`), opens the SSH tunnel (`127.0.0.1:18765`), and launches MuJoCo Studio Digital Twin (`http://127.0.0.1:8080`) in **DISARMED Preview** mode:

```bash
# Safe default — Arm + Hand + Digital Twin (Mobile Base stays OFF):
bash scripts/hardware/start_dragonbot_mac.sh

# Full whole-body stack (Arm + Hand + Mobile Base + Digital Twin — clear 1m floor first!):
bash scripts/hardware/start_dragonbot_mac.sh --with-base

# Optional faster arm speed once calibrated (default is conservative 0.25 rad/s):
MAX_JOINT_VEL=0.40 bash scripts/hardware/start_dragonbot_mac.sh --with-base
```

<details>
<summary><b>Manual / Staged Robot-PC Startup (for debugging individual drivers)</b></summary>

```bash
# On Robot PC (dragonx@dragonx-MINI-S.local):
bash scripts/hardware/01_yam_arm.sh       # Terminal 1: YAM arm (holds current pose, zero jump)
bash scripts/hardware/02_aero_hand.sh     # Terminal 2: Aero Hand (20 Hz feedback)
bash scripts/hardware/03_mac_bridge.sh    # Terminal 3: MacBook TCP bridge (:18765)
bash scripts/hardware/04_mobile_base.sh   # Terminal 4: TidyBot2 base (ONLY when floor is clear)

# Or all at once on Robot PC:
bash scripts/hardware/launch_all.sh --with-base
```

</details>

### Step 4 — Safe Exit & Power-Off Procedure (NEVER Skip!)
1. In **MuJoCo Studio**:
   - Click **`Open`** (Aero Hand).
   - Click **`SAFE PARK [0..0]`** and wait until the physical YAM arm finishes gliding to `[0, 0, 0, 0, 0, 0]`.
   - Click **`DISARM (Preview)`**.
2. Run the **one-click drop-proof shutdown** from your **MacBook**:
   ```bash
   bash scripts/hardware/start_dragonbot_mac.sh --stop
   ```
   *(This calls `scripts/hardware/stop_all.sh` on the Robot PC: stops `base` → `bridge` → `hand` → sends `SIGINT` to `yam_safe_controller` and waits for its built-in smooth `[0..0]` park before closing `tmux`, then closes the SSH tunnel.)*
3. Only after `stop_all.sh` prints `[OK] Dragonbot safely parked and shut down`, power off the arm and base supplies.

---

## 4. Safe Operating Procedures & Emergency Stops

### Emergency Stop Matrix

| Subsystem | Hardware E-Stop | Software / Instant Stop | Automatic Fail-Safe |
|---|---|---|---|
| **YAM 6-DOF Arm** | **YES** — physical arm power E-stop (keep in hand during arm tests) | Studio **`E-STOP / HOLD`** or SpaceMouse **`R-Btn`** (freezes arm in place without dropping under gravity) | Holds pose if MacBook heartbeat drops `> 0.6 s`; cosine-parks to `[0..0]` on `SIGINT`/`SIGTERM`. |
| **TidyBot2 Base** | **NO** — software + clearance discipline required! | Release SpaceMouse **`L-Btn Deadman`** OR tap **`R-Btn`** OR click Studio **`DISARM` / `E-STOP`** | `base_controller.py` sets all 8 TalonFX motors to **`NeutralOut()` within `~0.25 s`** if commands stop arriving. |
| **Aero Hand** | Power disconnect | Studio **`Open`** or **`DISARM`** | Bridge latches hand **`OPEN`** if sustained current exceeds `1500 mA` for `0.8 s` or `4500 mA` for `0.35 s`. |

### Built-In Software Safety Limits
- **Zero-Jump Arming Interlock:** Bridge refuses `ARM REAL ROBOT` if YAM feedback is stale (`> 1.0 s`) or Twin/Real mismatch exceeds `0.12 rad` (`~6.9°`). Always click **`Sync Twin <- Real`** first.
- **Arm Velocity Caps:** `0.25 rad/s` calibration default (up to `0.40 rad/s` normal, `0.75 rad/s` hard ceiling in `yam_safe_controller.py`).
- **Base Velocity Caps:** Bridge hard-caps `/spacemouse/cmd_vel` to `[0.20 m/s, 0.20 m/s, 0.60 rad/s]`; start tests with Studio sliders at `SM Max XY = 0.12 m/s`, `SM Max Yaw = 0.40 rad/s`, and **`L-Btn Deadman (Real)` checked**.
- **Dual 3D Self-Collision Guard:** Active in both MacBook `sim_plugin.py` and Robot-PC `yam_safe_controller.py` (`15 mm` self-collision margin, `25 mm` calibration floor margin / `5 mm` pickup floor margin).

---

## 5. Code Update & Git Sync Workflow

Always edit, test, and commit on the **MacBook**, then pull and rebuild only changed ROS2 packages on the **Robot PC**:

```bash
# 1) On MacBook: verify syntax & Digital Twin suite, commit, and push
<studio-venv>/bin/python simulation/dragonbot_digital_twin/test_digital_twin.py
git status
git add <changed-files>
git commit -m "<clear description>"
git push

# 2) On Robot PC (stop dragonbot_hw first with stop_all.sh if drivers are running):
cd ~/tetheria/tidyverse-hand
git pull
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v -E 'miniforge3|anaconda|miniconda' | tr '\n' ':' | sed 's/:$//')
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_EXE CONDA_PYTHON_EXE CONDA_SHLVL 2>/dev/null || true
source /opt/ros/humble/setup.bash
cd ros2 && colcon build --packages-select robot_arms dragonbot_teleop aero_hand_open
```

---

## 6. Verified Basic Bring-Up Calibration (Stages 0–3)

*(Completed and verified on physical Dragonbot; re-run whenever hardware wiring or firmware changes.)*

- [x] **Stage 0 — Passive Read-Only Check:** `can_yam` (6 motors @ `19–20 °C`, near `[0..0]`), `can0` CAN-FD `mtu 72` (8 TalonFX @ `12.12 V`, 4 CANcoders `OK`), Aero Hand `/dev/ttyACM1` (`30–32 °C`).
- [x] **Stage 1 — Aero Hand Basic Test:** Smooth linear tracking across `Open`, `Pre-Grasp`, `Pinch`, `Index`, `Thumb Abd` (`< 500 mA` peak, settled `< 250 mA`, zero serial errors).
- [x] **Stage 2 — YAM 6-DOF Arm Basic Test:** All 6 joint signs (`J6 → J5 → J4 → J2 → J3 → J1`) and wrist/hand orientation verified 1-to-1 against `simulation/dragonbot/dragonbot.xml`.
- [x] **Stage 3 — TidyBot2 Mobile Base Basic Test:** Holonomic `vx`, `vy`, `wz` verified via MacBook `SpaceMouse Wireless BT` with `L-Btn Deadman` and `R-Btn` instant stop.

---

## 7. Next-Phase Precision Calibration & Manipulation Roadmap

This roadmap captures the exact parameters and experiments queued for the next session so we can start fresh without rediscovering any setup details.

### Task 1 — TidyBot2 Mobile Base Straight-Line Drift & Parameter Calibration
**Observed symptom:** Commanding pure straight-line motion (`vx` or `vy` only) produces a slight but obvious lateral/yaw drift.

**Primary root causes to check & calibrate in order:**
1. **`ENCODER_MAGNET_OFFSETS` (`~/tidybot2/constants.py:11` — currently still marked `# TODO`!):**
   - Even a `2°–5°` steer-zero error on one or more of the 4 powered casters introduces a persistent cross-coupling yaw/lateral drift whenever driving straight!
   - **Procedure:**
     1. Place Dragonbot on flat garage floor (or elevate casters on blocks), use a straightedge/alignment jig to point all 4 wheels **precisely along `+X` (forward)**.
     2. Run `python -c "from base_controller import Vehicle; v = Vehicle(); v.get_encoder_offsets()"` in Mamba `tidybot2` env (check passive read first so nothing moves).
     3. Update `ENCODER_MAGNET_OFFSETS` in `~/tidybot2/constants.py` and verify all 4 `get_steer_position()` values read `0.000 ± 0.005 rad` when aligned forward.
2. **Straight-Line & Closed-Loop Odometry Verification (`1.5 m` tape test):**
   - Lay a `1.5 m` painter's tape line on the garage floor.
   - Command pure `vx = 0.15 m/s` for `10 s` (`1.5 m`), measure lateral drift `Δy` (cm), heading error `Δθ` (deg), and distance error `Δx` (cm) vs. `vehicle.x` odometry. Repeat for pure `vy` strafe and `360°` in-place rotation.
3. **Kinematic & Dynamic Parameter Fine-Tuning (`~/tidybot2/base_controller.py` & `constants.py`):**
   - Verify exact caster geometry (`h_x`, `h_y` half-wheelbase/track, caster trail `b_x = -0.014008`, `b_y = -0.003753`, wheel radius `r = 0.0508 m` under full YAM + Aero Hand payload compression).
   - Check steer motor `k_p / k_d` and wheel drive tracking consistency across all 4 casters (log `dq` vs `dq_d` during straight drive to spot any single lagging wheel or high-friction caster).
   - Sync final calibrated base kinematics & speed/accel limits into `simulation/dragonbot_shoe_tidy/` and `simulation/dragonbot/dragonbot.xml`.

### Task 2 — YAM Arm Base-to-Mobile-Base Extrinsics (`T_base_yam`)
**Goal:** Replace visual estimate (`yam_mount pos="0.06 0 0.275"`) with millimeter-accurate transformation from TidyBot2 base center/floor frame to YAM `joint1` base frame.

1. **Physical Tape/Caliper Measurement (Baseline):**
   - Measure `(x, y, z)` from mobile base geometric center (`0, 0, 0` on floor) to YAM base mounting flange center + floor height `z_floor` under loaded tire compression.
   - Measure any pitch/roll/yaw mounting tilt of the YAM pedestal plate with a digital level/inclinometer.
2. **Kinematic Touch-Probe / AprilTag Refinement:**
   - Place a calibration board (AprilTag/ChArUco) at known coordinates relative to the TidyBot2 chassis edge (or touch 3–4 marked floor/chassis landmarks with the fingertip at slow speed).
   - Solve least-squares `(x, y, z, roll, pitch, yaw)` for `T_base_yam` and update `yam_mount` in `simulation/dragonbot/dragonbot.xml` (and verify `collision_guard.py` floor clearance `z` matches reality within `<= 3 mm`).

### Task 3 — 4-Camera Intrinsics & Extrinsics (`T_base_cam0..3`) Calibration
**Goal:** Calibrate exact intrinsics `(K, D)` and rigid transforms `T_base_cam_i` (for fixed base/head/mast cameras) and `T_ee_cam_wrist` (for eye-in-hand wrist camera) for all **4 cameras**.

1. **Deterministic Camera Discovery & Naming:**
   - Lock all 4 cameras by USB serial / `/dev/v4l/by-id/` (or RealSense/ZED serials) in a single config file (`config/cameras.yaml`) so camera indices never shuffle across reboots.
2. **Intrinsic Calibration:**
   - Capture 20–30 ChArUco board views per camera; save `(fx, fy, cx, cy, dist_coeffs)` with reprojection RMS `< 0.5 px`.
3. **Extrinsic Calibration (`T_base_cam_i` & Wrist Hand-Eye `T_ee_cam`):**
   - **Wrist camera:** Move YAM arm through 12–15 collision-free poses viewing a fixed ChArUco board on the floor/table (`AX = XB` eye-in-hand solver).
   - **3 fixed robot-mounted cameras:** View a ChArUco/AprilTag board held by the YAM arm (known `T_base_ee` from calibrated Task 2!) or placed at measured base-frame floor coordinates to solve `T_base_cam_i`.
4. **Sim-to-Real Reprojection Verification:**
   - Update all 4 `<camera>` definitions in `simulation/dragonbot/dragonbot.xml`.
   - Overlay MuJoCo rendered robot/arm edges onto live camera RGB frames across multiple YAM poses and confirm visual alignment within `<= 3–5 px`.

### Task 4 — Real Manipulation Tasks (Garage Sim → Real Garage)
Once Tasks 1–3 are locked into `simulation/dragonbot/dragonbot.xml` and `config/cameras.yaml`:

1. **Garage Digital Twin Alignment (`simulation/garage_digital_twin/`):**
   - Use **Opt 0 (Max Open Center Arena, `2.10 m × 3.40 m`)** next to the BMW 330e with full East shoe-shelf clearance.
   - Verify calibrated whole-body shoe-tidying trajectories (`simulation/dragonbot_shoe_tidy/`) pass with zero collisions under realistic base odometry noise & camera localization tolerances.
2. **Staged Real-World Manipulation Rollout (Using `iteration` & `pick-and-place` Protocol):**
   - **Stage A:** Static tabletop/floor single-object perception (`rgb-object-localization`) → eye-in-hand visual servoing → Aero Hand grasp & place (base stationary).
   - **Stage B:** Whole-body mobile approach (`HolonomicBaseController` with calibrated straight-line base) → visual refinement → shoe pick, transport, and alignment onto the garage shoe rack.
   - **Stage C:** Multi-object sequential shoe arrangement in the real garage with full logging & safety guardrails active.

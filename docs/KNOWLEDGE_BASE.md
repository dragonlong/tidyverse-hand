# Dragonbot Verified Knowledge Base (Fresh-Session Context)

> **Purpose:** Single compact, **verified-only** reference file for starting a fresh AI or human engineering session without re-discovering hardware facts.
> **Last Updated:** `2026-12-09` | **Status:** Stages 0–3 + HTC Vive 3.0 dual-tracker (`0.004–0.008 mm` static, `0.26–0.37 mm` baseline err @ `102.9 Hz`) + **Task 1 TidyBot2 Base VERIFIED** (`+0.88%` lin, `-0.17%` ang, `-0.37 deg/m` drift) + **Task 2 `T_base_yam` VERIFIED** (`1.87 mm` RMS / `2.24 mm` LOOCV, `J4=-5.50°` baked) + **Task 3 3-Camera RGB-D Intrinsics & Hand-Eye Extrinsics VERIFIED** (`base_cam` `0.22 px` intr / `0.52 px` bridge; `head_cam` `0.26 px` BA / `0.33 px` LOOCV + OCC/Tare EEPROM `0.10°` flat; `wrist_cam` `1.41 px` BA / `+0.3 mm` D435 depth; `1.79 px` / `6.1 mm` 3-cam loop closure) + **Tier 0 Real-Hardware Grasp Characterization COMPLETE** + **Task 4A Contact-Rich 2×2 Policy VERIFIED** (`297/400 = 74.3%`, `bare_1500` `0% → 75%`, latches `169 → 1`) + **Task 4B 6-CAD-Shoe Dexterous Policy VERIFIED** (`dexterous_code` `50.0%` PASS / `69.2%` LIFT / `0` latches across 720-ep H2H, `5/5` upright lift on `460 g` tall boot on `bare_1500`; default `--policy dexterous`) + **DragonBot V0.3 CAD, BOM, Floor Assembly Guide & MJCF VERIFIED** (`dragonbot_v03.xml`, DragonCrane v2.1 zero-cut 2020 H-frame + 2-DOF pan-tilt + split-clamp wrist D435, 3 watertight Bambu plates, `BOM.md`, `floor_assembly_blueprint.png`, interactive Floor Assembly Studio mode) + **V0.3 Closed-Loop Agentic Pipeline & 3-Layer Shelf Pair VERIFIED** (`manipulation/agentic/`, `0` collisions / `0` latches across all 79 agentic eps; Adversarial `52.9%` PASS / `88.2%` LIFT vs `35.3%` / `47.1%`; Shelf Pair `4/7` `active` `mean_yaw=9.2°` / `3/7` `fixed_down`).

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

### Current Baseline Parameters (As of `2026-12-09`)
| Parameter | Current Value | Source File | Calibration Status |
|---|---|---|---|
| **TidyBot2 Kinova Outer Frame** | **`550 mm (L, +X) × 510 mm (W, +Y) × 378.7 mm (H, acrylic deck top)`** (`2× 550×230 mm` white top plates, `0.375 m` circumradius → `robot_r = 0.38 m`) | `simulation/dragonbot/dragonbot.xml`, `garage_layout.py` | **Verified** (BOM + photos + direct Vive floor-touch `H_deck = 37.87 cm`) |
| **YAM Joint Limits (rad)** | Low: `[-2.60, 0.0, 0.0, -1.67, -1.55, -2.07]`<br>High: `[3.12, 3.64, 3.12, 1.55, 1.55, 2.07]` | `collision_guard.py`, `yam_safe_controller.py` | **Verified** (all 6 signs match sim 1-to-1) |
| **YAM Mount Pose (`T_base_yam`) & `J4` Offset** | `yam_mount pos="0.112393 -0.016004 0.375976" quat="0.999017 -0.000727 -0.000044 -0.044333"` (`roll=-0.08°, pitch=-0.01°, yaw=-5.08°`); `link_4` static `quat="0.998850 0 -0.047952 0"` (`-5.50°` J4 zero offset) | `simulation/dragonbot/dragonbot.xml`, `config/t_base_yam.json` | **Verified (Task 2)** — 17-pose settle-gated Vive sweep + floor touch: **`1.87 mm` RMS, `2.24 mm` LOOCV** (`CollisionGuard` PASS) |
| **Wrist Adapter & Hand Mount** | Home-printed `wrist_adapter` (`41 mm` effective stack); `aero_hand_mount pos="0.009 0.006 0.052" quat="0 0 0 1"` (`+9 mm +X` pinky, `+6 mm +Y` palm, `+6 mm +Z` axial vs nominal `0 0 0.046`; `< 1°` rot err; dorsal UP, palm DOWN, thumb LEFT `+Y`) | `simulation/dragonbot/dragonbot.xml` | **Calibrated (2026-12-06)** — dual-camera (`head_cam` 4 poses + `wrist_cam`) overlay locked to `<= 1 px` on all 4 fingers & thumb |
| **Aero Hand Open Safe Offset & Telemetry Map** | `thumb_abd = 0.12` slider (`~10°` / `0.18 rad`); 7-actuator order `[0:thumb_abd (0..100°), 1:thumb_cmc (0..104.1°), 2:thumb_mcp_ip (-15.3..247.2°), 3:index (0..288.2°), 4:middle (0..288.2°), 5:ring (0..288.2°), 6:pinky (0..288.2°)]`. **Cap `thumb_abd <= 74°` & `thumb_cmc_flex <= 15°`** (`JointsToActuationsModel` couples `thumb_abd` into `act[1]`, which hits a hard physical stop at `~40°`). Empty return-spring load (`empty_v2`): `0%` `<=81 mA`; `30%` `314–438 mA`; `55%` `388–572 mA`; `75%` `580–899 mA`; `90%` `651–1069 mA` (`T <= 29–32 °C`). | `sim_plugin.py`, `dragonbot_mac_bridge.py`, `logs/tier0/hand_calib/hand_sweep_empty_v2.json` | **Verified (`2026-12-07`)** — springs eat `60–80%` of current `1500 mA` bridge latch at `75–90%` curl |
| **Calibrated 3D Operating Range & Floor Sweet Spot** | Shoulder `[+0.1353, +0.0162, +0.4894] m`, max radius **`0.837 m`**, front bumper `x = +0.275 m`. Forward safe `x` (`|y| <= 0.15 m`, `15 mm` floor/self margin): **floor shoe (`z=4–10 cm`) `x ∈ [0.469, 0.740] m`** (**sweet spot `x ∈ [0.54, 0.70] m, |y| <= 0.14 m`**), bottle (`z=12–20 cm`) `[0.331, 0.838] m`, low shelf (`z=35–45 cm`) `[0.278, 0.888] m`, desk (`z=65–75 cm`) `[0.005, 0.873] m`, high (`z=90–105 cm`) `[0.005, 0.751] m`. Mandatory transit `unfold = [0.0, 0.80, 0.85, 0.0, 0.0, 0.0]` between `home [0..0]` and any elevated/ready pose (`wrist_d435_col` clearance). | `simulation/dragonbot_workspace/workspace_cache.json`, `scripts/manipulation/tier0_characterize.py` | **Verified (`2026-12-07`)** — 10k-pose CollisionGuard map + interactive Studio Explorer |
| **Sim2Real Grasp Benchmark & 2×2 Hardware Matrix** | Unified `DragonbotManipEnv`/`GraspPolicy` API (`manipulation/api.py`, `real_env.py`, `sim_env.py`). Centered top-down scan `q_scan=[0.18, 1.95, 1.65, -0.85, 0, 0]` (`100/100` state classification + `20/20` lying-bottle neck detection). Contact-rich `ResidualGraspPolicy` (proportional current-admittance + anti-windup relief, `34°→22°→16°` 5-digit diagonal bottle cage, chirality-selective floating-neck form closure, right-hand negative-diagonal far-edge chirality, `10.5 KB` multi-regime Ridge-RBF residual trained on disjoint seeds `10..19`): **`297/400 (74.3%)` across all 4 regimes** on held-out seeds `0..9` (`bare_1500` **`75%`** [`10/10` on `520 g` upright PET, `0` collisions, `1` latch], `silicone_1500` **`72%`** [`0` latches, `0` collisions], `bare_2300` **`76%`** [`10/10` on `520 g` upright, `0` latches], `silicone_2300` **`74%`** [`95%` lift, `0` latches]; total latches cut `169 → 1`). Bridge upgraded with optional `MAX_HAND_CURRENT_MA` override (`1500` default / `2300` grasp mode), `48 °C` thermal latch, and soft torque-limit compliance. | `manipulation/`, `simulation/dragonbot_grasp_bench/`, `logs/grasp_bench/scoreboard_2x2_residual.json`, `ros2/src/dragonbot_teleop/dragonbot_teleop/dragonbot_mac_bridge.py` | **Verified in Close-to-Real Sim (`2026-12-07`)** — offline contract tests PASS; ready for physical test even on unmodified `bare_1500`! |
| **Multi-Shoe 6-CAD Dexterous Grasp Policy (`dexterous_code`)** | 6 sculpted multi-convex-hull CAD shoes (`180–460 g`, `54–145 mm` tall, `76–106 mm` wide, `μ=0.41–0.63`) × 4 poses × 5 held-out seeds (`720` eps head-to-head): **`dexterous_code`** (3-wall human-style **thumb-in-cavity + 4-finger exterior wrap** + CoM ortho wrap + 12-slice adaptive waist wrap + live camera re-scan recovery) beat both `residual` baseline (`41.7%` → **`50.0%` PASS**, `59.2%` → **`69.2%` LIFT**, `0` latches; **`78.3%` LIFT on `silicone_2300`**, **`5/5 (100%)` upright lift on `460 g` `cad_boot_high`** on unmodified `bare_1500`) and `10.7 KB` `dexterous_learned` (`43.8%` PASS / `67.9%` LIFT). Zero regression on original 10-cell bottles/boxes (`70%` `bare_1500` / `74%` `silicone_2300`, `90%` lift, `0` latches). | `manipulation/policies/dexterous_shoe_policy.py`, `simulation/dragonbot_grasp_bench/cad_shoes.py`, `scripts/manipulation/run_cad_shoe_benchmark.py` | **Verified in Close-to-Real Sim (`2026-12-08`)** — default `--policy dexterous` in `run_grasp_policy.py`; ready for merge & real-world test! |
| **DragonBot V0.3 Sim Asset & 3D-Printable CAD (`DragonCrane v2.1` + Split-Clamp Wrist D435)** | Standalone `dragonbot_v03.xml` & `scene_v03.xml` (`nq=27, nu=18`; `qpos[0:25]` 1:1 with V0.2, `qpos[25:27]` = `joint_head_pan ∈ [-90°, +90°]` & `joint_head_tilt ∈ [-15°, +68°]`, nominal `+50°`; `ctrl[9:11]` = `act_head_pan/tilt`, `ctrl[11:18]` = 7 hand actuators). Zero-cut rear 2020 H-frame (`2× 1220 mm` + `4× 500 mm`) + SO-101 2-DOF `STS3215` Pan-Tilt (`12.4%` Pan / `3.7%` Tilt stall peak, `0/520` head collisions, flat rear `95 mm` M4 D455 yoke). Compact 2-piece `M5 × 10 mm` + `2020 M5` T-nut split-clamp wrist D435 (`Ø 67.2 mm` bore + `1.0`/`1.8 mm` shims covering `Ø 62.2–68.0 mm`; bar `[+8, +55.5, +26] mm`, `0°` roll, `-2°` pitch, `+11°` inward yaw → `+25°` pinky-bias RGB lens capturing full 5-digit contact at `12.1–12.2 cm`; direct `home → ready` `CollisionGuard` PASS!). Ready-to-print Bambu `256×256` plates (`PLATE_1`..`3`), verified `BOM.md` (`62× M5 × 10 mm` + `62× 2020 M5` T-nuts, zero `M6`, `304 mm` post pitch, `355 mm` xbar spacing, `294 mm` buttress offset), `floor_assembly_blueprint.png`, and interactive Studio `Floor Assembly (Flat)` ↔ `Mounted` viewer (`simulation/dragonbot_head_gantry/`). | `simulation/dragonbot/dragonbot_v03.xml`, `simulation/dragonbot/scene_v03.xml`, `hardware/cad/dragon_crane_v2/`, `simulation/dragonbot_head_gantry/` | **Verified (`2026-12-09`)** — `CollisionGuard` PASS all poses + direct `home→ready`; BOM, floor blueprint & Studio assembly viewer ready for build |
| **V0.3 Closed-Loop Agentic Pipeline & 3-Layer Shelf Pair Arrangement (`--policy agentic`)** | Backward-compatible V0.3 wiring (`robot_version="v03"`, dynamic hand actuator lookup `11..17`, `head_mode="fixed_down"` `[0°, +65°]` or `"active"` pan-tilt) + 10 time-bounded atomic skills + `<= 143 tokens/gate` multimodal perception (`PerceptionAgent` with full arm+hand link exclusion & closed-loop in-hand shoe yaw estimation) + 5-Gate Closed-Loop Orchestrator (`AgenticGraspPolicy`) + 3-layer wooden shoe-rack pair arrangement (`shelf_assets.py`, zero-oracle Layer 2 partner localization). Verified across **144 V0.3 episodes**: **`0` collisions & `0` latches across all 79 agentic eps** (vs `12` collisions for open-loop `dexterous`); **Standard V0.3**: `56.3%` PASS / **`85.4%` LIFT** (`silicone_2300` **`58.3%` vs `50.0%`**); **Adversarial Sim2Real Suite**: **`52.9%` PASS / `88.2%` LIFT vs `35.3%` / `47.1%`** (`A1 bias`: `20%→100%` lift; `A2 80–90% dropout`: `75%` PASS / `100%` LIFT / `0` col vs `7` col; `A4 clutter`: `0%→75%` lift); **3-Layer Shelf Pair**: **`4/7 (57.1%)` PASS (`4/4` lifted placed, `mean_yaw=9.2°`, `dy=1.74 cm`)** with `active` pan-tilt and **`3/7 (42.9%)` PASS (`mean_yaw=15.4°`, `dy=1.72 cm`)** with `fixed_down` neck! | `manipulation/agentic/`, `simulation/dragonbot_grasp_bench/shelf_assets.py`, `scripts/manipulation/run_agentic_benchmark.py`, `logs/agentic/scoreboard_v03_agentic.json` | **Verified in Sim (`2026-12-08`)** — `test_sim2real_contracts.py` ALL PASS on V0.2 & V0.3; ship-ready API awaiting physical V0.3 extrinsics |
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

# DragonBot V0.3 Floor Assembly & 2-DOF Head Studio Viewer (Flat on 2x 1220mm Rails <-> Mounted):
$VENV /Users/xiaolongli/.gemini/config/plugins/robotics/skills/mujoco-studio-sidecar/scripts/studiod.py --workspace_dir=simulation/dragonbot_head_gantry

# Tier 0 Characterization & Interactive 3D Workspace Explorer (Base OFF):
$VENV simulation/dragonbot_workspace/workspace_map.py                                        # Rebuild 10k-pose workspace_cache.json
$VENV /Users/xiaolongli/.gemini/config/plugins/robotics/skills/mujoco-studio-sidecar/scripts/studiod.py --workspace_dir=simulation/dragonbot_workspace
$VENV scripts/manipulation/tier0_characterize.py --mode hand-sweep --tag empty_v2            # Safe Aero Hand return-spring sweep
$VENV scripts/manipulation/tier0_characterize.py --mode grasp --grasp-type side_bottle --xyz 0.657 -0.063 0.0 --tag bottle_test

# Close-to-Real Grasp Benchmark & Plug-and-Play Sim/Real Policy Runner (Base OFF):
$VENV scripts/manipulation/test_sim2real_contracts.py                                               # Offline safety contract suite
$VENV scripts/manipulation/run_full_2x2_benchmark.py --policy residual --seeds 10 --workers 5      # Full 400-ep 2x2 matrix
$VENV scripts/manipulation/run_cad_shoe_benchmark.py --policy dexterous_code --seeds 5 --workers 6  # 240-ep 6-CAD-shoe benchmark
$VENV scripts/manipulation/run_grasp_policy.py --env sim --policy dexterous --regime bare_1500 --object cad_boot_high --state upright --video logs/grasp_bench/boot_demo.mp4
$VENV scripts/manipulation/run_grasp_policy.py --env sim --robot v03 --head-mode fixed_down --policy agentic --regime bare_1500 --object bottle_520g --state upright --video logs/agentic/videos/demo_bottle.mp4
$VENV scripts/manipulation/run_grasp_policy.py --env sim --robot v03 --head-mode fixed_down --policy agentic --shelf-pair --regime bare_1500 --object shoe_280g --state upright --video logs/agentic/videos/demo_shelf_pair.mp4
$VENV scripts/manipulation/run_agentic_benchmark.py --seeds 2 --workers 6 --out-dir logs/agentic       # 144-ep V0.3 std+adv+shelf suite
$VENV scripts/manipulation/run_grasp_policy.py --env real --policy dexterous --dry-run              # Offline real-env dry-run
# Physical deployment (after Robot PC `git pull && colcon build`, silicone pads fitted, and `MAX_HAND_CURRENT_MA=2300.0 bash scripts/hardware/start_dragonbot_mac.sh` + `start_cameras_mac.sh`, or unmodified `bare_1500` first):
$VENV scripts/manipulation/run_grasp_policy.py --env real --policy dexterous --max-vel 0.18
```

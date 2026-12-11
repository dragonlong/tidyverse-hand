# Dragonbot (`tidyverse-hand`) Workspace Rules & Learned Hardware Context

Always consult [`docs/KNOWLEDGE_BASE.md`](docs/KNOWLEDGE_BASE.md) and [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md) for detailed hardware measurements, calibration state, and past root causes.

## 1. Control Architecture & Workflow
- **MacBook (this workspace):** Primary control brain, MuJoCo Studio Digital Twin (`simulation/dragonbot_digital_twin/`), Cartesian IK, 3D self-collision guard (`collision_guard.py`), and native SpaceMouse Wireless BT HID (`spacemouse_hid.py`).
- **Robot MJCF Assets:**
  - **DragonBot V0.2 (calibrated physical baseline):** `simulation/dragonbot/dragonbot.xml` (`nq=25, nu=16`, fixed rear mast + legacy wrist mount; calibrated `T_base_yam` `1.87 mm` RMS, `aero_hand_mount=(0.009, 0.006, 0.052)`, 3-camera hand-eye `0.26–1.41 px`).
  - **DragonBot V0.3 (ACTIVE calibrated physical + sim platform):** `simulation/dragonbot/dragonbot_v03.xml` & `scene_v03.xml` (`nq=27, nu=18`, DragonCrane v2.1 zero-cut rear 2020 H-frame with currently fixed `53.43°` boom-tip `head_cam` D455 [`0.264 px` BA / `0.328 px` LOOCV, baked at `q_head=[0,0]` preserving 2-DOF STS3215 pan-tilt structure] + compact split-clamp `08a+08b` `wrist_cam` D435 [`178.5°` inverted roll, `2.86 px` BA / `1–3 px` fingertip lock / `2.79 mm` depth] + zero-marker 5-digit unilateral Aero Hand tendon/spring calibration `config/aero_hand_calib.json` [`2.25–3.30°` 4-finger RMS, `6.8°` thumb_flex]; `qpos[0:25]` matches V0.2 1:1, `qpos[25:27]` = `joint_head_pan`/`joint_head_tilt`; printable Bambu Plates 1–3, verified `BOM.md`, and `floor_assembly_blueprint.png` in `hardware/cad/dragon_crane_v2/`). Use V0.3 (`--robot v03 --head-mode fixed_down`) as the default physical & sim platform.
- **Canonical Manipulation, Real2Sim & Teleop Stack (USE THIS — NOT legacy `simulation/dragonbot_shoe_tidy/`):**
  - Unified Sim/Real API (`manipulation/api.py`, `manipulation/real_env.py`, `simulation/dragonbot_grasp_bench/sim_env.py`), spec (`docs/SIM2REAL_BENCHMARK_SPEC.md`), 6-CAD-shoe + bottle/box + Real2Sim (`real_sand_shoe`, `real_olive_shoe`, real 4-tier `17 cm` bay rack) benchmarks (`simulation/dragonbot_grasp_bench/`, `scripts/manipulation/run_real2sim_benchmark.py`), contact-rich 5-finger policy (`manipulation/policies/dexterous_shoe_policy.py`), closed-loop V0.3 agentic + holonomic mobile pipeline (`manipulation/agentic/`, `base_skills.py` — `--policy agentic`, `--allow-base` default `False`), CLI (`scripts/manipulation/run_grasp_policy.py`, `scripts/manipulation/test_sim2real_contracts.py`), and headless Quest 3 Multimodal Teleop + Digital Twin (`simulation/dragonbot_digital_twin/`, `scripts/teleop/quest3_webxr_adb.sh`).
  - **Do NOT use `simulation/dragonbot_shoe_tidy/`** for policy evaluation or sim2real claims (legacy unrealistic `90 g` shoe, `μ=1.25`, oracle poses, no spring currents).
- **Robot PC (`dragonx@dragonx-MINI-S.local`, repo `/home/dragonx/tetheria/tidyverse-hand`):** Lightweight hardware drivers only, connected to MacBook over SSH tunnel `127.0.0.1:18765` (`dragonbot_mac_bridge.py`).
- **Code sync flow:** Edit & test on MacBook → `git push` → `git pull` + `colcon build` on Robot PC. *(Note: Dec 10 `0d857ec` updated `ros2/` + `scripts/hardware/01_yam_arm.sh` with two-tier floor scoop guard, reactive `0.50–1.50 rad/s` real arm cap, and quick hand reset; verify Robot PC is pulled & rebuilt before real-world Quest 3 teleop.)*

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
4. **Never add instantaneous (0-debounce) overcurrent auto-open loops on Aero Hand:** Feetech HLS3606M servos emit brief 20–40 ms acceleration pulses (`> 850 mA`). Keep sustained-stall debounce (`MAX_HAND_CURRENT_MA=2300.0` verified default for `0.8 s`, `> 4500 mA` for `0.35 s`, plus `48 °C` thermal latch), latch open once instead of fighting, publish `/right/joint_control` on-change only (`>= 0.015 rad`, `<= 20 Hz`), keep `Open` thumb abduction off the `0°` hard stop (`0.105` canonical V0.3 / `~10.5°`), and **enforce coupled `act[1] = (2.5·abd + 12.4931·cmc)/9 <= 34°`** (hard mechanical stop is at `~40°`: either `thumb_abd <= 74° & thumb_cmc_flex <= 15°` in legacy autonomous policies, OR `thumb_abd <= 92°` dynamically paired with `thumb_cmc_flex <= 6.08°` + full `170°` `act[2]` bend in the `38bb40a` 2-DOF Parallel Claw).
5. **Mandatory V0.2 `unfold` transit, V0.3 `q_head=[0,0]` & ROS2/MuJoCo hand joint order:** Always transit via `unfold = [0.0, 0.80, 0.85, 0.0, 0.0, 0.0]` on V0.2 between `home [0..0]` and elevated/ready/grasp poses (direct interpolation clips `wrist_d435_col <-> yam_link2_col`; V0.3 calibrated `53.43°` head tilt is baked at `q_head=[0,0]`, and `allow_base=False` remains the default everywhere), and always convert ROS2 `/right/joint_control` `[th, idx..pnk]` order via `hand_q16_real_to_mj()` before `DragonbotCollisionGuard`.
6. **ROS2 bash scripts:** Always use `set -eo pipefail` (never `-u`) before sourcing `/opt/ros/humble/setup.bash` to avoid `AMENT_TRACE_SETUP_FILES: unbound variable`.
7. **Base `/spacemouse/cmd_vel` convention:** `~/tidybot2/gamepad_teleop_spacemouse.py` maps Twist via `[-y, +x, -th] * [1.0, 1.0, 3.14]`; keep `base_cmd_mode:="spacemouse_raw"` in `dragonbot_mac_bridge.py`.
8. **MuJoCo Studio UI (`viewer_plugin.py`):** Maintain clear visual affordances—dim unselected toggle buttons (`0.45` alpha), highlight active toggles (`1.0` alpha + `*` prefix), color-code safety controls, and use `###` stable IDs.

## 4. Knowledge Accumulation Rule
At the end of any meaningful calibration, hardware fix, or manipulation milestone, update:
- [`docs/KNOWLEDGE_BASE.md`](docs/KNOWLEDGE_BASE.md) (verified parameters & status),
- [`docs/LESSONS_LEARNED.md`](docs/LESSONS_LEARNED.md) (dated symptom → root cause → permanent fix), and
- [`docs/devlog/entries.json`](docs/devlog/entries.json) (`daily_reviews`, `blockers`, `roadmap`, `devlog`, `lessons`, `conversations`) + a dated `docs/devlog/YYYY-MM-DD_<topic>.md` entry, then run `python3 scripts/utils/sync_dashboard.py` so the permanent offline/online [`docs/dashboard.html`](docs/dashboard.html) stays synced with zero drift.

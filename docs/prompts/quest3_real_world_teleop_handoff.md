# Continuation Prompt & Staged Runbook: Real-World DragonBot V0.3 YAM Arm + Aero Hand Teleoperation (Meta Quest 3 Multimodal)

> **Purpose:** Copy-paste the prompt in Section 1 into a fresh Antigravity session once the physical Robot PC (`dragonx@dragonx-MINI-S.local`) is free. Everything needed for Stage 0 → Stage 2 (Real Aero Hand) → Stage 3 (Real YAM Arm + Aero Hand) + Ego Demo Collection is verified in SIM and ready to deploy safely step-by-step.

---

## 1. Ready-to-Paste Continuation Prompt

```text
We finished building and verifying our wear-free (neck-mounted) Meta Quest 3 Multimodal Teleoperation cockpit in MuJoCo Studio SIM PREVIEW for DragonBot V0.3 (`simulation/dragonbot_digital_twin/`), and now the physical Robot PC (`dragonx@dragonx-MINI-S.local`) is free. Let's continue to staged real-world YAM 6-DOF Arm + Aero Hand teleoperation carefully, step by step!

### What Already Works & Is Committed
- **Quest 3 Headless WebXR Multimodal (`scripts/teleop/quest3_webxr_adb.sh` + `simulation/dragonbot_digital_twin/quest3_webxr_bridge.py`):**
  - USB ADB reverse tunnel (`localhost:8766 -> MacBook:8766`), `prox_close`, `guardian_pause=1`, `stayon`, `tracked-sources` + `hand-tracking` simultaneous streaming at 90–91 Hz while hanging Quest 3 around my neck.
  - Physical **Left Quest 3 Touch Plus Controller** (with real vibration haptics + 3D Studio model + glowing buttons):
    - `GRIP` (Hold): Relative 6-DOF YAM Arm EE movement (pure SO(3) 360° IK, default `1.5x` in SIM — **MUST use `0.50x–0.75x` Fine/Normal scale & `Heavy/Balanced` 1€ filter on real hardware!**)
    - `TRIGGER` (Hold w/ Grip): Instant Fine `0.40x` precision mode
    - `X` (Tap): Enter / Exit Right Bare Hand tele-op (`STANDBY <-> LIVE`, safe `STANDBY` on boot with 0.4 s smooth blend-in)
    - `Y` (Tap): One-tap Reset Arm -> natural `ready` hover pose (`[0.10, 1.65, 1.35, -0.35, 0.18, 0.0]`)
    - `Joystick Click`: Start / Stop Ego `.jsonl` recording (`logs/ego_demos/`)
  - Bare **Right Hand**: 21-joint WebXR retargeting into calibrated V0.3 Aero Hand (`config/aero_hand_calib.json`, `thumb_abd in [0.105, 0.740]`).
- **MuJoCo Studio Digital Twin (`simulation/dragonbot_digital_twin/`):**
  - Calibrated DragonBot V0.3 (`dragonbot_v03.xml`, V0.3 `DragonbotCollisionGuard`, floating draggable/resizable calibrated `wrist_cam` + `base_cam` + optional `head_cam` feeds, macOS audio SFX).
  - Non-blocking TCP bridge client (`twin_client.py`) connecting to Robot PC over SSH tunnel `127.0.0.1:18765`, enforcing `0.40 rad/s` arm cap, `1.1/s` hand slider slew, and `DragonbotCollisionGuard` before every physical command.

### Mandatory Safety Rules & Hardware Constraints (Follow Strictly!)
1. **Base OFF (`--with-base` MUST NOT be used)** for Stage 0–3 arm+hand teleop; keep TidyBot2 mobile base completely unpowered/disarmed.
2. **Keep physical YAM E-Stop within reach** AND connect MacBook SpaceMouse BT (`R-Btn` = instant bridge E-STOP).
3. **Always run passive read-only preflight first** (`bash scripts/hardware/start_dragonbot_mac.sh --check-only`) and verify Robot PC has the latest `git pull` + `colcon build` (including V0.3 `robot_xml` support in `yam_safe_controller.py`, `48 °C` thermal latch, and `MAX_HAND_CURRENT_MA=2300.0` if desired).
4. **Never kill or toggle `can_yam` while YAM is elevated** — always smooth-park to `[0..0]` via `SAFE PARK [0..0]` or `scripts/hardware/stop_all.sh`.
5. **Mandatory V0.2/V0.3 safety checks:** Verify `Sync Twin <- Real` matches within `< 2°` BEFORE clicking `ARM REAL ROBOT`; verify Aero Hand joint order conversion (`hand_q16_real_to_mj()` / ROS2 `[th, idx..pnk]`), `thumb_abd <= 74°`, `thumb_cmc_flex <= 15°`, live currents `< 1500 mA` (or `< 2300 mA` grasp mode), and servo temps `< 45 °C`.

### Staged Real-World Plan (Guide Me One Stage at a Time — Wait for My Confirmation Before Each Motion Stage!)
1. **Stage 0 — Robot-PC Sync & Passive Preflight (Zero Motion):**
   - Check Robot PC `git status` / `git pull` / `colcon build` if needed, confirm `yam_safe_controller` uses `dragonbot_v03.xml` (if V0.3 hardware is installed) and `ROS_DOMAIN_ID=15`.
   - Run `bash scripts/hardware/start_dragonbot_mac.sh --check-only` and verify `can_yam` (6 YAM motors), Aero Hand UART (`FEEDBACK_HZ=20.0`), and live camera server (`start_cameras_mac.sh --check`).
   - Launch `studiod.py --workspace_dir=simulation/dragonbot_digital_twin` + `bash scripts/teleop/quest3_webxr_adb.sh --start`, click `Connect/Retry` + `Sync Twin <- Real`, and confirm live telemetry matches physical poses with `ARM` still OFF.
2. **Stage 2 — Real Aero Hand Tele-Op ONLY (YAM Arm Locked at Home `[0..0]`):**
   - Add or verify a **Hand-Only Real Sync** gate (so YAM arm stays locked/parked at `[0..0]` while only `/right/joint_control` streams to the physical Aero Hand — or disable `Arm IK` before arming!).
   - Start with `Anti-Jitter: Heavy` (or `Balanced`), tap Left Controller `[X]` to enter `Right Hand LIVE`, test slow open/close/pinch/thumb-abduction while watching real `max mA` and `max °C` in Studio HUD.
   - Verify zero oscillation, smooth return to `Open` (`thumb_abd ~10.5°`), and instant freeze on tapping `[X]` back to `STANDBY`.
3. **Stage 3 — Real YAM 6-DOF Arm + Aero Hand Tele-Op (Capped Slow Speed):**
   - Before arming YAM: set **Arm Gain = `Fine 0.5x`** (never `1.5x` on first physical test!), **Anti-Jitter = `Heavy`**, verify `0.25–0.40 rad/s` joint velocity cap in `sim_plugin.py` AND `yam_safe_controller.py`, and confirm `Floor Margin = 25 mm` initially (drop to `8 mm` only for tabletop/floor pickup tests).
   - First test `Sync Twin <- Real` → `ARM REAL ROBOT` → click `Reset Arm -> Ready` (or tap `[Y]`) to verify smooth safe unfold to hover pose.
   - Then hold Left `[GRIP]` for small `5–10 cm` relative moves in X/Y/Z and small wrist rotations; verify instant clean stop on releasing `[GRIP]`, and verify `[R-Btn]` SpaceMouse / `E-STOP` button halts motion immediately.
   - Next, switch to real RGB-D camera stream (or optionally pipe real `wrist_cam` + `base_cam` MJPEG/PNG from `http://127.0.0.1:18775/` into the floating `Calibrated Robot Cameras` Studio window!) and attempt a gentle physical shoe pick-and-place while recording an Ego `.jsonl` demonstration (`Joystick Click`).
4. **Stage 4 — Teardown & Knowledge Accumulation:**
   - Smoothly park via `SAFE PARK [0..0]` → `DISARM` → `scripts/hardware/start_dragonbot_mac.sh --stop` → `bash scripts/teleop/quest3_webxr_adb.sh --stop`.
   - Log real currents, latencies, and any real-world tuning lessons in `docs/KNOWLEDGE_BASE.md`, `docs/LESSONS_LEARNED.md`, and `docs/devlog/entries.json` + `sync_dashboard.py`.

Let's start with **Stage 0 (Passive Preflight & Bridge Check)** — please check the Robot PC connection and tell me what physical checks to confirm first!
```

---

## 2. Quick Reference Commands (MacBook & Quest 3)

```bash
VENV=/Users/xiaolongli/.gemini/antigravity/brain/1826a0f9-9ae1-419c-97ff-46c0888497cb/scratch/.venv/bin/python

# 1. Start DragonBot V0.3 Digital Twin Studio (includes WebXR server :8766 + UDP :9000 + Floating Calibrated Cameras):
$VENV /Users/xiaolongli/.gemini/config/plugins/robotics/skills/mujoco-studio-sidecar/scripts/studiod.py \
  --workspace_dir=simulation/dragonbot_digital_twin

# 2. Launch Wear-Free Quest 3 Multimodal WebXR Browser over USB ADB:
bash scripts/teleop/quest3_webxr_adb.sh --start     # Setup tunnel + prox_close + guardian_pause + open v2 page
curl -s http://127.0.0.1:8766/debug                 # Verify tracked-sources + hand-tracking live at 90 Hz
bash scripts/teleop/quest3_webxr_adb.sh --stop      # Restore normal Quest 3 wear/sleep/Guardian when done

# 3. Physical Robot-PC Bringup (Base OFF — run --check-only FIRST!):
bash scripts/hardware/start_dragonbot_mac.sh --check-only
bash scripts/hardware/start_dragonbot_mac.sh        # YAM Arm + Aero Hand + :18765 Bridge (Base OFF)
bash scripts/hardware/start_cameras_mac.sh          # Optional: Real 3-camera RGB-D server (:18775)
bash scripts/hardware/start_dragonbot_mac.sh --stop # Drop-proof park [0..0] + clean shutdown

# 4. Offline Regression Test Suite (run after any teleop edit):
$VENV simulation/dragonbot_digital_twin/test_digital_twin.py
```

## 3. Recommended Code Improvements to Consider During Stage 2 / Stage 3
1. **Real-Hardware Hand-Only Arming Toggle:** Add a checkbox `Send Arm Cmd (Real)` (default OFF during Stage 2) in `sim_plugin.py` / `viewer_plugin.py` so Stage 2 can stream **only** `/right/joint_control` to the real Aero Hand while holding the real YAM arm firmly at `[0..0]`.
2. **Real Camera Feed Toggle in Floating Window:** Add a `Sim / Real (:18775)` toggle inside `Calibrated Robot Cameras (V0.3)` (`camera_feeds.py` + `viewer_plugin.py`) to view live physical `wrist_cam` + `base_cam` streams from `start_cameras_mac.sh` directly inside the same floating Studio window during real-world teleop.
3. **WebXR Ego Recording Integration:** Verify `on_post_step` in `sim_plugin.py` logs full WebXR `left_ctrl` + `right_hand` + real `yam_q` + real `hand_currents_ma` when pressing `[Joystick Click]` during live physical demos.

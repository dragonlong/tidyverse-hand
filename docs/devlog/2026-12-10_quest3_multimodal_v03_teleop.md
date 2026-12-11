# 2026-12-10 — Headless Meta Quest 3 Multimodal Teleop & DragonBot V0.3 Digital Twin Cockpit

## Summary
Built and verified a complete **wear-free (neck-mounted) Meta Quest 3 Multimodal Teleoperation** stack for **DragonBot V0.3** (`dragonbot_v03.xml`, `nq=27, nu=18`) inside MuJoCo Studio (`simulation/dragonbot_digital_twin/`), enabling a solo operator to control the **YAM 6-DOF Arm** with the physical **Left Quest 3 Touch Plus Controller** (with real hardware vibration haptics + agile 360° `SO(3)` IK) and the calibrated **16-DOF Aero Hand** simultaneously with their bare **Right Hand** at **90–91 Hz**, alongside floating draggable/resizable calibrated **`wrist_cam` + `base_cam` (+ optional `head_cam`)** live camera feeds and Egocentric (`.jsonl`) cross-embodiment trajectory recording.

## Key Engineering Milestones
1. **Headless Quest 3 Operation Without Wearing the Headset (`scripts/teleop/`):**
   - [`scripts/teleop/quest3_webxr_adb.sh`](../../scripts/teleop/quest3_webxr_adb.sh) & [`scripts/teleop/quest3_headless_adb.sh`](../../scripts/teleop/quest3_headless_adb.sh): Automate `com.oculus.vrpowermanager.prox_close`, `debug.oculus.guardian_pause=1`, `svc power stayon true`, `screen_off_timeout=2147483647`, USB `adb reverse tcp:8766 tcp:8766`, stale browser teardown (`am force-stop com.oculus.browser`), and cache-busted Quest Browser launch (`http://localhost:8766/?v=<ts>`).
   - Verified on physical Meta Quest 3 (`2G97C5ZHC7019T`, Horizon OS Browser v149): streams continuously at `90–91 Hz` while hanging comfortably around the operator's neck looking down at their hands.
2. **Simultaneous Multimodal WebXR Bridge (`quest3_webxr_bridge.py`):**
   - Single-port HTTP + WebSocket server (`0.0.0.0:8766`) with `/health` and `/debug` telemetry endpoints and zero SSL certificate friction over USB `adb reverse`.
   - Requests Meta Quest Browser's `"tracked-sources"` + `"hand-tracking"` features and reads **both** `xrSession.inputSources` and `xrSession.trackedSources` simultaneously (`enabled_features: ["local", "viewer", "tracked-sources", "hand-tracking", "webxr", "local-floor"]`), solving the single-modality drop between Touch Plus controllers and bare hands.
   - Bi-directional vibration haptics (`send_haptic`) pushed back to the physical Left Touch Plus Controller on clutch engage/release, `[X]` hand arm/standby, `[Y]` ready reset, shoe tactile contact/grasp lock, and collision boundary hits.
   - Dedicated snappy IMU-grade 1-Euro controller filter (`6.0 Hz` pos / `6.5 Hz` rot, `0.5 mm` deadband) paired with bare-hand adaptive 1-Euro anti-jitter (`9.21 → 2.29 mm` RMS) + anatomical skeleton sanity + occlusion teleport guard + 4-frame smooth re-acquire ramp (`quest3_hand.py`).
3. **DragonBot V0.3 Digital Twin, Agile 360° SO(3) IK & Safe Solo Ergonomics (`sim_plugin.py`, `scene_builder.py`, `viewer_plugin.py`, `audio_feedback.py`):**
   - Upgraded Digital Twin from V0.2 to calibrated **DragonBot V0.3** (`dragonbot_v03.xml`, `config/aero_hand_calib.json`, `thumb_abd ∈ [0.105, 0.740]`, V0.3 2-DOF pan-tilt head, Digital-Twin-only MCP return-spring polish so open MCP returns to `0.016 rad`).
   - Added realistic `285 g` floor practice shoe (`cad_runner_asics` at `(0.56, -0.02)`) + side drop shelf pedestal (`(0.45, 0.35, 0.36)`) with live tactile fingertip contact + grasp-lock detection and macOS `afplay` audio cues (`audio_feedback.py`).
   - Replaced Euler-clipped IK with **pure `SO(3)` 90 Hz singularity-safe SVD IK** (`w_rot=0.55`, seeded from `q_target`, `5.5 rad/s` low-lag SIM tracking while preserving the strict `0.40 rad/s` real-hardware cap when ARMED) + default **`Agile 1.5x`** gain (presets `0.5x / 1.0x / 1.5x / 2.0x`, `TRIGGER` hold = `0.40x` fine precision).
   - **Safe Solo-Operator Left Controller Map** (visualized live in 3D beside the robot with color-coded glowing buttons):
     - **`[GRIP]` (Hold, Green):** Relative 6-DOF EE control (`360° SO(3)`), release to hold & rest left hand.
     - **`[TRIGGER]` (Hold w/ Grip, Amber):** Instant Fine `0.40×` precision near shoe/shelf.
     - **`[X]` (Tap, Cyan):** Enter / Exit Right Bare Hand tele-op (`STANDBY ↔ LIVE`, safe `STANDBY` on boot with `0.40 s` smooth finger blend-in).
     - **`[Y]` (Tap, Red):** One-tap Reset Arm → natural high-manipulability `ready` hover pose (`[0.10, 1.65, 1.35, -0.35, 0.18, 0.0]`, `s_min=0.125`, `51 cm` above floor shoe ready to go down).
     - **`[Joystick Click]` (Gold):** Start / Stop Ego Demo `.jsonl` recording (`logs/ego_demos/`), 2× click = Reset Floor Shoe.
4. **Floating Draggable/Resizable Calibrated Camera Feeds (`camera_feeds.py`):**
   - Dedicated background thread renders calibrated **`wrist_cam`** (`42.98° fovy`, V0.3 `+26°` D435), **`base_cam`** (`50.58° fovy`, C930e), and optional **`head_cam`** (`64.03° fovy`, V0.3 D455) at `320×240` (`15 Hz`, `ee_target_marker` & frustums hidden) via `WebViewer.upload_image` into a free-floating, draggable, resizable Dear ImGui window preserving exact `4:3` aspect ratio.

## Verification
- `test_digital_twin.py`: **6/6 PASS** (ROS2 syntax, V0.3 `CollisionGuard`, V0.3 scene compile + Aero Hand close/reopen `open_mcp=0.016 rad`, bridge loopback, Quest 3 UDP + Ego record/replay, 1-Euro anti-jitter `9.21→2.29 mm` + occlusion spike rejection).
- Live physical Meta Quest 3 (`2G97C5ZHC7019T`) end-to-end verified in MuJoCo Studio: `tracked-sources` + `hand-tracking` active simultaneously at `90–91 Hz`, 3D controller + glowing buttons live, agile 360° arm following + `[Y]` Ready reset + `[X]` Right Hand gate + floating calibrated Wrist/Base camera feeds confirmed working by operator.

## Next Step
Continue to staged physical deployment (Stage 0 passive preflight → Stage 2 Real Aero Hand only → Stage 3 Real YAM Arm + Aero Hand) using [`docs/prompts/quest3_real_world_teleop_handoff.md`](../prompts/quest3_real_world_teleop_handoff.md) once the physical Robot PC is free.

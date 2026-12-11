# Human-in-the-Loop Hybrid Agentic + Quest 3 Real-World Teleop Handoff (DragonBot V0.3)

> **Updated:** `2026-12-10` (post-`38bb40a` + `2300 mA` default grasp current).  
> Ready-to-paste prompt for testing the latest V0.3 autonomous agentic pipeline with the 2-DOF Parallel Claw strategy and seamlessly invoking **Human-in-the-Loop Quest 3 Tele-Op Demonstrations (`.mcap`)** at critical near-object moments to improve code-as-policy primitives or train a tiny VLA/VA skill.

---

## Ready-to-Paste Prompt (Complete with Verified Real-World Tele-Op Tips)

```text
Based on the recent fully agentic exploration for our real-world shoe grasping experiments, we can foresee that the robot has quite a hard time using the real Aero Hand to grasp the shoe on the ground reliably—no matter using DragonBot V0.3 or V0.2, both open-loop and closed-loop autonomous policies struggle at fine contact. We foresee the main bottleneck comes from complex hand contact:
1. Any small error in 3D location or angle can easily cause the fingers (especially the fingertips/thumb) to collide with the shoe heel edges.
2. The real-world dexterous hand hardware is much more complex to operate than a parallel gripper, and previously the default 1500 mA current cap left the hand quite weak above its return-spring load.

In our latest session (`05_Teleop_Quest3 real-world & claw_V0.3`, commit `38bb40a`), we built and physically verified a Quest 3 Multimodal tele-op mode so a human can chime in at tricky contact moments to demonstrate the exact right motion. We also simplified the Aero Hand into a **2-DOF Parallel-Gripper Claw** (`pinch_2dof`) with **3 canonical Stick-Axis fixed-orientation modes** (`+X Forward`, `±Y Lateral`, `+Z Vertical`) where closing is simply a normalized scalar `u ∈ [0, 1]`, with full `92°` coupled thumb opposition (`act[1] <= 34°`) and `170°` direct `act[2]` bend.

Now for the same shoe grasping (and later placing onto the shoe shelf) task:
1. First, sync/rebuild Robot PC with the latest code (including `MAX_HAND_CURRENT_MA=2300.0` default, Escape-Only CollisionGuard in `yam_safe_controller.py`, and Two-Tier Floor Scoop Guard) and run **1–3 physical trials** of our latest agentic pipeline using the **parallel-gripper claw strategy** (adjusting the floor collision guard for low shoe pickup and leveraging the static left-side Logitech C930e camera `--local-side-cam "Logitech Webcam C930e"`).
2. If the autonomous pipeline still fails to grasp and lift the shoe cleanly, **design and implement a Human-in-the-Loop (HITL) Intervention Framework**:
   - Let the autonomous agentic pipeline handle coarse perception + approach until the gripper is positioned right above/near the shoe (critical contact window).
   - Hand off seamlessly to the human via **Quest 3 Multimodal Tele-Op** (without resetting or dropping the arm!), record the full human demonstration cleanly into **`.mcap`** (`logs/teleop_demos/*.mcap` via `mcap_recorder.py`, synced with all 3 Robot-PC cameras + side C930e + YAM joints + Aero Hand 7-ch currents + `u ∈ [0,1]` claw actions + phase/done markers).
   - Use the recorded `.mcap` demonstrations to either:
     (a) **Distill better code-as-policy**: extract exact relative approach offsets, wrist roll/pitch/yaw, jaw-closure profiles `u(t)`, tactile current signatures, and motion primitives directly from the human demos; OR
     (b) **Train/fine-tune a tiny visual-action / VLA residual policy** (predicting local 3-axis ΔEE + claw `u ∈ [0,1]` + `done` bit from `wrist_cam` + `base_cam` + proprioception) that returns `done=True` to hand control back to the autonomous lift & shelf-placement stages.
   - Core goal: build a repeatable flywheel where brief human interventions at the hardest 5–10 s contact window systematically upgrade autonomy toward the full floor-shoe → shelf arrangement demo.

Now the shoe is put right in front of you. Here are the verified real-world setup, safety rules, and tele-op tips if we invoke real-world Quest 3 tele-op:

### Verified Hardware & Real-World Tele-Op Tips (DragonBot V0.3, Base OFF)
1. **Robot-PC Sync & Rebuild FIRST (Mandatory before physical motion):**
   - Pull & rebuild on `dragonx@dragonx-MINI-S.local`: `git pull && colcon build --packages-select robot_arms dragonbot_teleop` so Robot PC has Escape-Only CollisionGuard (`yam_safe_controller.py`), `dragonbot_v03.xml`, `MAX_HAND_CURRENT_MA=2300.0` default (verified safe across 14+ physical trials at `<= 35 °C`, with `48 °C` thermal latch & `4500 mA` instant spike guard), and `04_mobile_base.sh` fixes.
   - Keep **Mobile Base OFF** (do NOT pass `--with-base` — TidyBot2 base has no hardware E-stop, and its battery was at `11.28 V < 11.5 V` cutoff unless recharged to `>= 12.8 V`).
   - Run passive read-only preflight first: `bash scripts/hardware/start_dragonbot_mac.sh --check-only` and `bash scripts/hardware/start_cameras_mac.sh --check`.
   - Start hardware + real 3-cam server (`:18775`) + Digital Twin Studio:
     `bash scripts/hardware/start_dragonbot_mac.sh` (now defaults to `MAX_HAND_CURRENT_MA=2300.0`; pass `MAX_JOINT_VEL=0.50` for reactive teleop or `0.18` for autonomous runs) and `bash scripts/hardware/start_cameras_mac.sh`.
2. **Wear-Free (Neck-Mounted) Quest 3 Multimodal Launch:**
   - Connect Quest 3 via USB-C and run `bash scripts/teleop/quest3_webxr_adb.sh --start` (sets `prox_close`, `guardian_pause=1`, `stayon`, force-restarts stale browser tabs, sets up `adb reverse tcp:8766`, and opens the `v2` WebXR Multimodal page).
   - Peek into Quest 3 once → tap **`START MULTIMODAL TELEOP (AR)`** → hang Quest 3 around your neck looking down at your hands. Verify `curl -s http://127.0.0.1:8766/debug` shows `tracked-sources` + `hand-tracking` live at `90–91 Hz`.
3. **2-DOF Parallel-Gripper Claw & Coupled Thumb Physics (Commit `38bb40a`):**
   - Default hand mode is **`pinch_2dof`** (normalized `u ∈ [0, 1]`): tapping **`[X]`** captures your current right-hand Thumb–Index span as `u = 0.0` (`claw_open`) and pinching together (`-> 28 mm`) drives `u = 1.0` (`claw_clamp`), auto-clearing any soft hand latch if servos `< 44 °C`.
   - **Coupled Thumb Safety:** Uses **`thumb_abd = 92°`** (`PARALLEL_THUMB_ABD_SLIDER = 0.92`) dynamically paired with **`thumb_cmc_flex <= 6.08°`** so TetherIA's coupled `act[1] <= 34°` (safely below the `~40°` mechanical stop), while `act[2]` (`thumb_mcp + thumb_ip`) drives the full **`170°` direct bend** (`231.1° / 94%` stroke).
   - **Per-Jaw Soft-Clamp (`sim_plugin.py`):** Automatically scales from the bridge's `max_hand_current_ma` (`2300 mA` default → much firmer clamping force than `1500 mA`!) and regulates **Thumb (`act[0..2]`)** and **4-Finger (`act[3..6]`)** independently so 4-finger contact never freezes thumb closure prematurely.
   - **3 Canonical Stick-Axis Parallel Modes (`claw_soft3d`):** Tap Left **`[Y]`** to cycle `+X Forward (Shoe)` (`R=+10°, P=+28°, Y=-64°`, coplanar 5-tip), `±Y Lateral (Base)` (`R=-5°, P=+36°, Y=0°`), and `+Z Vertical (Bottle)` (`R=-75°, P=+45°, Y=-35°`) — with `1:1` yaw + `0.35×` damped continuous roll/pitch micro-tuning.
4. **Left Quest 3 Controller Quick Map & Safety Gates:**
   - **`[GRIP]` (Hold, Green):** Move YAM Arm EE relatively (`Release = instant hold & rest`). Start with **Arm Gain `Fine 0.5x`** and `Anti-Jitter: Balanced/Heavy` on real hardware!
   - **`[TRIGGER]` (Hold w/ Grip, Amber):** Instant Fine `0.40×` precision near the shoe/floor.
   - **`[X]` (Tap, Cyan):** Enter / Exit Right Hand `pinch_2dof` LIVE (`STANDBY <-> LIVE`, `0.4 s` smooth ramp-in).
   - **`[Y]` (Tap, Red):** Cycle Stick-Axis Parallel-Gripper Pick-Ready mode (with voice cue).
   - **`[Joystick Click]` (Gold):** Start / Stop native 6-topic **`.mcap`** recording (`logs/teleop_demos/*.mcap`).
   - **Two-Tier Floor Scoop Guard + Escape-Only Recovery:** Rigid wrist/D435/palm stay `>= 18–20 mm` above floor while compliant spring-backed fingertips can descend to `-5 mm` for floor picking; if a limit is grazed, Escape-Only Guard always lets you pull upward/away cleanly.
   - **Studio Per-Subsystem Gates & Emergency Stops:** Always click `Sync Twin <- Real` (`< 2°` parity) before `ARM REAL ROBOT`; use `Send Hand Cmd (Real)` / `Send Arm Cmd (Real)` toggles to stage safely; keep the floating `Calibrated Robot Cameras (V0.3)` window switched to **`Real (:18775)`** (`240×180 @ 5fps`); keep physical YAM E-Stop + SpaceMouse `R-Btn` E-STOP within reach at all times.
5. **Drop-Proof Teardown (Never Kill `can_yam` Elevated!):**
   - Always smooth-park via `SAFE PARK [0..0]` → `DISARM` → `bash scripts/hardware/start_dragonbot_mac.sh --stop` → `bash scripts/hardware/start_cameras_mac.sh --stop` → `bash scripts/teleop/quest3_webxr_adb.sh --stop`.
```

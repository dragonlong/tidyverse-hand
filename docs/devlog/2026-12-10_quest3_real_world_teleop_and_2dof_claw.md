# Real-World Quest 3 Multimodal Teleop, 3-Axis 2-DOF Parallel Claw (`92°` Coupled Thumb) & Escape-Only Guard (V0.3)

**Date:** `2026-12-10`  
**Platform:** Physical DragonBot V0.3 (`YAM 6-DOF Arm` + `Aero Hand Right` + `head/wrist/base` cameras @ `15 fps`, Base OFF) + Neck-Mounted Meta Quest 3 WebXR (`90–91 Hz`) + MuJoCo Studio Digital Twin (`simulation/dragonbot_digital_twin/`)

---

## 1. Staged Real-World Verification Summary
- **Stage 0 (Passive Preflight — Zero Motion, Base OFF):** Verified Robot PC synced & rebuilt (`ROS_DOMAIN_ID=15`, `dragonbot_v03.xml`, `FEEDBACK_HZ=20.0`, `48 °C` thermal latch), `can_yam` (`004E003C594E501820313332`), Aero Hand UART (`20.004 Hz`), all 3 real cameras (`:18775`), Quest 3 WebXR `tracked-sources + hand-tracking` (`90–91 Hz`), and `< 2°` Twin↔Real parity DISARMED.
- **Stage 2 (Real Aero Hand Teleop Only — YAM Locked at `[0..0]`):** Added per-subsystem real output gates (`Send Hand Cmd (Real)` ON, `Send Arm Cmd (Real)` OFF by default). Verified gentle open/close/pinch/abduction with `0` latches, `273 mA` active draw, and `31–33 °C` servo temps.
- **Stage 3 (Full Real YAM + Aero Hand Teleop & Iterative UX Upgrades):**
  - Completed full physical arm + hand teleoperation (`ego_v03_20261210_185724.jsonl`: `2,676` frames, `92.2 s @ 29.0 Hz`, `0` latches, `31–33 °C`), then iteratively solved every real-world ergonomic & grasping bottleneck discovered on hardware:
    1. **ImGui Segfault Fix (`camera_feeds.py`, `viewer_plugin.py`):** Lowered camera strip from `320×240 @ 15fps` to `240×180 @ 5fps` (`3/5/8 fps` toggles), pinned last 4 RGBA upload buffers (`_cam_pinned_bytes`) against Python GC, and added `Sim / Real (:18775)` toggle.
    2. **Two-Tier Floor Scoop Guard (`0d857ec`) + Reactive Arm Cap:** Rigid wrist/D435/palm remain `>= 18–20 mm` above floor while compliant spring-backed fingertips descend to `-5 mm` for floor picking; bumped Robot-PC `MAX_JOINT_VEL=0.50`, Studio cap `0.40 rad/s`, and added native 6-topic `.mcap` recorder (`mcap_recorder.py`).
    3. **3 Canonical Stick-Axis Parallel-Gripper Soft-3D Modes:** `+X Forward (Shoe)` (`R=+10°, P=+28°, Y=-64°`, coplanar 5-tip `dz = -2.3/-0.5 mm`, `4/4 = 100%` sim shoe lifts), `±Y Lateral (Base)` (`R=-5°, P=+36°, Y=0°`), `+Z Vertical (Bottle)` (`R=-75°, P=+45°, Y=-35°`), cycled via 1× tap Left `[Y]` with macOS voice confirmation + `1:1 Yaw` + `0.35×` damped continuous roll/pitch micro-tuning.
    4. **Reduced 2-DOF Parallel-Gripper Pinch Control (`pinch_2dof`, DEFAULT):** Captures live right-hand Thumb–Index span on `[X]` entry as `u = 0.0` open and pinching (`d -> 28 mm`) as `u = 1.0` firm clamp, with auto-clear soft hand latch on `[X]` (`< 44 °C`).
    5. **Full Thumb Opposition (`170°` Direct TX + `92°` Coupled `act[1] <= 34°` Safety + Per-Jaw Soft-Clamp):**
       - Replaced under-bent MuJoCo tendon-spring TX (`46.5°` at 50% / `112.5°` at 100%) with direct calibrated `170°` `thumb_mcp+ip` (`act[2] = 231.1° / 94%`).
       - Unlocked `thumb_abd = 92.0°` (`+18°` truer parallel opposition across the palm) while dynamically capping `thumb_cmc_flex <= 6.08°` so TetherIA's coupled `act[1] = (2.5·abd + 12.4931·cmc)/9 <= 34.0°` (`6°+` safer than the `~40°` mechanical stop!).
       - Split Soft-Clamp into independent **Per-Jaw Advance-Freeze** (Thumb `act[0..2]` vs 4-Finger `act[3..6]`) so 4-finger contact never freezes the thumb prematurely.
       - Added top-bar **`Dry-Run 0->1->0`** (`Hold: 2s | 5s | 10s | 20s` + manual `u [0..1]` slider + live `Th / 4F mA` readout).
    6. **Escape-Only Recovery in CollisionGuard (`collision_guard.py`, `yam_safe_controller.py`):** Fixed the boundary-trap failure seen when the arm reached `J2 = 3.134 rad` near the floor and a hot-reload reset `finger_floor_clearance_mm` to `25 mm` — `project_safe_target` and `yam_safe_controller` now always permit strictly clearance-increasing escape moves while strictly blocking deeper penetration (`test_digital_twin.py` `8/8` PASS).
    7. **TidyBot2 Mobile Base Preflight:** Passive zero-torque CAN-FD check confirmed all 8 TalonFX + 4 CANcoders online (`can0 mtu=72`, `StatusCode.OK`), fixed `04_mobile_base.sh` to source `/opt/ros/humble/setup.bash`, and respected `base_controller.py`'s `11.28 V < 11.5 V` low-voltage cutoff (**recharge TidyBot2 base battery before powered base teleop!**).
- **Stage 4 (Drop-Proof Teardown):** Verified physical YAM smoothly parked to `[+0.009, +0.014, +0.029, +0.004, +0.013, -0.004]` (`< 1.7°` from `[0..0]`), Aero Hand open (`10.5°`, `< 125 mA`), and stopped `dragonbot_hw`, `dragonbot_cams`, SSH tunnels (`:18765`, `:18775`), Studio daemon, and Quest 3 WebXR (`quest3_webxr_adb.sh --stop` restoring normal wear detection).

---

## 2. Next Actions for Next Physical Session
1. **Charge TidyBot2 base battery** (`11.28 V → >= 12.8 V`) before testing powered SpaceMouse base rotation.
2. **Pull & rebuild Robot PC** (`git pull && colcon build --packages-select robot_arms dragonbot_teleop`) to pick up Escape-Only Recovery in `yam_safe_controller.py` and the `04_mobile_base.sh` ROS2 Humble source fix.
3. Optional: launch Pane 2 (`03_mac_bridge.sh`) with `MAX_HAND_CURRENT_MA=2300.0` grasp mode for `~3×` firmer clamping force on heavier shoes/bottles, and collect real `.mcap` pick-and-place demonstrations!

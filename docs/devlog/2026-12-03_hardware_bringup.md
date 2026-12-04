# Devlog — `2026-12-03` — Dragonbot Full-Stack Hardware Bring-Up & Calibration (Stages 0–3)

- **Date:** `2026-12-03`
- **Hardware:** Dragonbot v0.2 (TidyBot2 holonomic base + I2RT YAM 6-DOF arm + TetherIA Aero Hand Right)
- **Control Setup:** MacBook MuJoCo Studio Digital Twin + `3Dconnexion SpaceMouse Wireless BT` → SSH TCP Bridge (`127.0.0.1:18765`) → `dragonx@dragonx-MINI-S.local` (ROS2 Humble, `ROS_DOMAIN_ID=15`)

---

## Goals Completed Today
1. **Synced Physical Hand Mounting to MuJoCo Digital Twin:** Updated `simulation/dragonbot/dragonbot.xml` (`yam_mount`, `35 mm` wrist adapter, `aero_hand_mount quat="0 0 0 1"`) from real robot photos (`IMG_8140–8142`).
2. **Garage Digital Twin + Mobile Shoe-Tidy Sim:** Modeled BMW 330e (G20) garage layout with `2.10 m × 3.40 m` open center arena (`Opt 0`) and verified `HolonomicBaseController` shoe-tidying rollout (`0` contacts, `xy_err = 2.60 cm`).
3. **Deterministic Hardware Bring-Up:** Deployed serial-locked CAN (`can0` CAN-FD `mtu 72`, `can_yam` `1M`), drop-proof `yam_safe_controller.py`, dual 3D self-collision guard, and `dragonbot_mac_bridge.py`.
4. **Stage 1 (Aero Hand) Diagnosed & Fixed:** Resolved 30–50 Hz overcurrent auto-open fight loop (~8,000 mA spikes + finger vibration) and ESP32 serial saturation. Verified smooth linear glide (`peak 494 mA`, `settled [247, 19, 71, 19, 13, 13, 26] mA`, `0` serial errors).
5. **Stage 2 (YAM 6-DOF Arm) Verified:** All 6 joint signs (`J6 → J1`) and wrist/hand orientation verified 1-to-1 with Digital Twin at `0.25 rad/s` + smooth drop-proof park.
6. **Stage 3 (TidyBot2 Mobile Base) Verified:** Switched `can0` to CAN-FD (`mtu 72`), confirmed all 8 TalonFX (`12.10–12.12 V`, `19–21 °C`) + 4 CANcoders `OK`, and drove holonomic `vx / vy / wz` cleanly from MacBook SpaceMouse (`L-Btn Deadman` + `R-Btn E-STOP`).
7. **Studio UI Polish & One-Click Scripts:** Added active-button opacity/color highlights + click flash in `viewer_plugin.py`, plus `start_dragonbot_mac.sh`, `launch_all.sh`, `stop_all.sh`, `04_mobile_base.sh`, and structured docs/knowledge base.

---

## Measured Hardware Snapshot (`2026-12-03`)
- **YAM Arm (`can_yam`):** All 6 motors online, `19–20 °C`, parked home `[+0.005, +0.017, +0.025, +0.007, -0.012, -0.001]` rad.
- **Aero Hand (`/dev/ttyACM1`):** `30–33 °C`, settled idle currents `[247, 19, 71, 19, 13, 13, 26]` mA, smooth motion peak `494 mA`, `0` UART errors @ `20 Hz`.
- **TidyBot2 Base (`can0` CAN-FD `mtu 72`):** `FX1–FX8` = `12.10–12.12 V`, `19–21 °C`, `status=OK`; `CC1–CC4` = `[-0.1228, -0.1238, +0.0103, +0.0215]` rot (`status=OK`).

---

## Open Issues & Next Session Queue
1. **Task 1 — Base Straight-Line Drift:** Slight obvious drift during straight driving; re-zero `ENCODER_MAGNET_OFFSETS` (still `# TODO` in `~/tidybot2/constants.py`) + `1.5 m` tape drift/scale test.
2. **Task 2 — `T_base_yam` Extrinsics:** Measure/calibrate exact YAM pedestal offset & floor height relative to TidyBot2 center and update `dragonbot.xml`.
3. **Task 3 — 4-Camera Calibration:** Lock 4 cameras by serial, calibrate intrinsics + `T_base_cam0..3` / wrist hand-eye `AX = XB`, verify MuJoCo overlay.
4. **Task 4 — Sim-to-Real Manipulation:** Execute calibrated shoe-tidying manipulation in both garage Digital Twin and real garage.

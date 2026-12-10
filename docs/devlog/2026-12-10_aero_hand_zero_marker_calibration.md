# 2026-12-10 — Zero-Marker Multi-View Aero Hand Tendon/Spring & Hysteresis Calibration

## Summary
Built and ran a full closed-loop, zero-marker multi-view Render-and-Compare calibration pipeline (`scripts/calibration/calibrate_aero_hand.py`) using DragonBot V0.3's calibrated 3 cameras (`base_cam`, `head_cam`, `wrist_cam`) and MuJoCo CAD kinematics (`dragonbot_v03.xml` + `right_hand_wrist.xml`), cutting 4-finger curl RMS error by **8–10×** (`21–24°` → `2.25–3.30°`) and `thumb_flex` RMS error by **3×** (`20.64°` → `6.77°`, pixel-locked across `45/65/85%`) — with **zero tape or markers** — and applied the verified tendon strokes, unilateral tendon physics, spring stiffnesses, and directional empty-hand hysteresis directly to MuJoCo and `manipulation/api.py`.

## Physical Capture (`logs/aero_hand_calib/session_v03/`)
- **Safety:** Base OFF, `max_vel <= 0.20 rad/s`, dual V0.2+V0.3 `DragonbotCollisionGuard` (`8.4 / 8.7 mm` clearance), mandatory `unfold = [0, 0.80, 0.85, 0, 0, 0]` transit, `46 °C` thermal cutoff, hand stayed `34–36 °C`, zero overcurrent latches, cleanly parked to `[0..0]`.
- **71 synchronized multi-view RGB-D + 7-actuator telemetry frames** across 4 stationary poses:
  - `pose_1_fingers` (`[0.02, 2.55, 1.55, -0.35, 0.0, +0.75]`): 29 steps — single-finger closing (`25/45/65/85%`) & opening (`50/0%`) + held-out coupled wraps/pinches.
  - `pose_2_thumb` (`J6 = -0.75`): 16 steps — `thumb_abd` (`25/45/60/74%`) sweep.
  - `pose_3_head` (`[0.0, 1.65, 1.15, +0.85, 0.0, +0.65]`): 17 steps — `head_cam` (`0.264 px`) + `wrist_cam` cross-check.
  - `pose_4_thumb_profile` (`J6 = +0.75`): 9 steps — pure open-air 2D side-profile `thumb_flex` sweep (`0/25/45/65/85%` + `open_45/00`) solving the `pose_2_thumb` end-on foreshortening without needing colored tape.

## Key Physical Findings & Fitted Parameters (`config/aero_hand_calib.json`)
1. **Real 4-finger curl vs MuJoCo default (`21–24°` error → `2.25–3.30°` RMS):**
   - On real hardware, `MCP` reaches `90°` first while `PIP/DIP` stays nearly straight (`~38–50°` at `85%` slider vs default MuJoCo `80–85°`).
   - All 5 tendon actuators had `dL_closed ≈ +8.6 to +11.1 mm` less pull than nominal `HAND_CLOSED_CTRL_MJ`, `middle/ring/pinky` carry `+3.4–4.2 mm` extra open slack, and the real `distal_spring / mcp_spring` ratio is ~100× stiffer than XML default:
     - `index`: `22.97° → 2.25°` (`k_mcp = 6.94 N/m`, `k_distal = 9531.46 N/m`, `L_open = 0.107470`, `L_closed = 0.066636`)
     - `middle`: `24.03° → 2.63°` (`k_mcp = 5.45 N/m`, `k_distal = 10148.37 N/m`, `L_open = 0.112386`, `L_closed = 0.067067`)
     - `ring`: `20.97° → 3.30°` (`k_mcp = 13.95 N/m`, `k_distal = 8975.22 N/m`, `L_open = 0.110820`, `L_closed = 0.064546`)
     - `pinky`: `23.02° → 2.82°` (`k_mcp = 5.31 N/m`, `k_distal = 9294.59 N/m`, `L_open = 0.113282`, `L_closed = 0.065556`)
     - `thumb_flex` (`th2_A_tendon`): `20.64° → 6.77°` (`L_open = 0.111858`, `L_closed = 0.086062`, pixel-locked `45% → 28.5°`, `65% → 45.9°`, `85% → 62.5°` in `verify_overlays/thumb_flex_before_after_zoom.png`).
2. **Unilateral Tendon Physics (`forcerange="-115 0"`):**
   - Setting calibrated `L_open > 0.110 m` exposed a bilateral MuJoCo actuator artifact (`+41 N` pushing force at `0%` slider). Switching all 6 tendon actuators in `right_hand_wrist.xml` & `hand_physics.py` to unilateral pull-only `forcelimited="true" forcerange="-115 0"` + widening `ctrlrange` upper bound to `0.116000` eliminates spurious push forces (`0.0 N` at open) while preserving exact return-spring opening.
3. **3.5–6.8× Closing-vs-Opening Tendon Friction Hysteresis:**
   - Opening currents drop dramatically at identical actuator angles (`index 0.285×`, `middle 0.216×`, `ring 0.146×`, `pinky 0.178×`, `thumb_mcp_ip 0.003×`). Added optional `direction="close"|"open"` hysteresis baseline to `EmptyCurrentModel` in `manipulation/api.py` (100% backward compatible).

## Verification
- Visual BEFORE vs AFTER overlays (`logs/aero_hand_calib/session_v03/verify_overlays/`): pixel-locked on single-finger curls, held-out `coupled_wrap_80` / `coupled_wrap_75`, and `thumb_flex_before_after_zoom.png` (`45/65/85%`).
- Re-probed `_MJ_EMPTY_FORCE_KNOTS_X/_Y` in `hand_physics.py` on calibrated unilateral springs: `AeroHandSimModel` verified `latched=False` and near-zero empty-air net contact current on `open`, `wrap_50`, and `wrap_85`.
- `scripts/manipulation/test_sim2real_contracts.py`: **ALL PASS**.

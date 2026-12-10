# 2026-12-09 — DragonBot V0.3 Closed-Loop Agentic Pipeline: Gemini Subagent Grounding, Gate-4 Empty-Fist Fix & Calibrated Static-Neck Shelf Alignment

## Summary
Upgraded and verified DragonBot V0.3's closed-loop agentic manipulation stack (`manipulation/agentic/`) against the newly calibrated `2026-12-09` physical V0.3 MJCF (`simulation/dragonbot/dragonbot_v03.xml`, where `q_head = [0, 0]` encodes the fixed `53.43°` pitch-down `head_cam` pose):

1. **Subagent-First Multimodal Gemini Grounding (`manipulation/agentic/gemini_grounder.py`):**
   - Added `GeminiExecutorGrounder` supporting Gate 1 clutter selection (`select_target_cluster`), Gate 1 native 2D spatial pointing (`ground_target_2d`, `[y, x]` in `0..1000` — no SAM/GroundingDINO required), Gate 2 optional `wrist_cam` sanity check, Gate 4 3-view before/after micro-lift check (`verify_lift_visually`), and Gate 5 Layer-2 shelf partner & open-slot selection (`select_shelf_partner`).
   - Added zero-API-key subagent transports (`make_file_bridge_transport` for `--vlm subagent` inside Antigravity sessions, `make_antigravity_sdk_transport` for `--vlm antigravity` via `google-antigravity` Python SDK) alongside `--vlm gemini` (`google-genai` or stdlib REST).
   - **Live Blind `flash` Subagent Evaluation: `6 / 6` PASS (zero API key):**
     - Gate 4 empty-fist rejection on failed `cad_loafer_low` (`885 mA` fake palm-stop current): `lifted=false` (`0.99` conf).
     - Gate 4 real-lift confirmation on `shoe_280g`: `lifted=true` (`0.88` conf).
     - Gate 1 clutter selection (`shoe` vs `bottle` + flipped prompt): `2 / 2` correct (`0.99` conf).
     - Gate 1 raw unannotated 2D pointing on `640×480` `wrist_cam`: **`10.6 px` (~6 mm)** on sneaker, **`3.6 px` (~2 mm)** on bottle (`0.92` conf).
     - Gate 5 Layer-2 shelf partner & open slot: `partner_visible=true, open_side="right"` (`0.98` conf).
   - **End-to-End Live Closed-Loop `--vlm subagent` MuJoCo Episode (`cad_loafer_low`, `silicone_2300`, `fixed_down`):** Live `flash` subagent autonomously drove Gate 4 (`lifted=true, 0.92`) and Gate 5 (`partner_id=0, slot_side="right", 0.90`) over the file bridge (`0` collisions, `0.0 cm` partner bump, `final_z=38.0 cm` upright on Layer 2).

2. **Gate-4 Empty-Fist Bug Fix (`manipulation/agentic/perception_agent.py`):**
   - Root cause: When slick low-profile shoes (`cad_loafer_low`) popped out during the +4.5 cm micro-lift, all 4 fingers snapped into the palm (`239°–244°`, `empty_fingers=4`), creating `885 mA` of fake palm-stop current, while raised forearm points outside the `65 mm` hand filter inflated `head_cam` `z_shift_mm` to `17.2 mm`, blocking `visual_strong_fail`.
   - Fix: Widened self-hand point filtering to `88 mm` and explicitly rejected `empty_fingers >= 4` whenever `base_cam` shows the object flat on the floor (`rgb_shift_px < 4 px` & `floor_cleared < 12%`) or `not lifted_visual`, plus expanded VLM tie-breaker trigger to cover `empty_fingers >= 3` with optional `after_wrist_rgb`.
   - Impact on calibrated `dragonbot_v03.xml` (`80 s` shelf retry budget in `run_grasp_policy.py`):
     - **`cad_loafer_low` (`silicone_2300`) flipped from FAIL (`0.4 cm` lift) → PASS in BOTH `fixed_down` (`16.9°` yaw, `0.0 cm` bump, `retries=1`) and `active` (`12.9°` yaw, `0.0 cm` bump, `retries=1`)!**
     - **3-Layer Shelf Pair Suite (7 configs × 2 head modes):** Lift jumped **`4/7 (57.1%)` → `6/7 (85.7%)`**, and static `fixed_down` (`53.4°` calibrated neck — matching real physical V0.3 hardware) jumped **`3/7 (42.9%)` → `4/7 (57.1%)` PASS**, tying `active` pan-tilt (`4/7 = 57.1%`) with **`0` collisions and `0` latches**!

## Verification & Artifacts
- `scripts/manipulation/test_sim2real_contracts.py`: **ALL PASS** (V0.2 + V0.3 kinematics, `HEAD_FIXED_DOWN_RAD=[0,0]`, `GeminiExecutorGrounder` mock + file-bridge transport + CLI `--vlm gemini`/`subagent` dry-runs).
- Tracked scoreboard JSON: `docs/devlog/v03_agentic_scoreboard.json`
- Self-contained Interactive Explorer HTML (all 31 real 4-camera MuJoCo frames base64-inlined): `docs/v03_agentic_pipeline_explorer.html`

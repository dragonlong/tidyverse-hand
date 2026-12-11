# DragonBot V0.3 — Round 2 Full Mobile Manipulation Real2Sim Master Prompt

> **How to use:** Paste everything inside the fenced prompt block below into a fresh Antigravity session (optionally prefixed with `/goal` for overnight thoroughness). Whenever context reaches the reset threshold (`~60%` context / `2–3` rounds / `~35` tool turns), start a fresh conversation and paste the **exact same prompt** — it automatically bootstraps from `logs/real2sim_r2/state.json`, `logs/real2sim_r2/handoff.md`, and the tail of `logs/real2sim_r2/rounds.jsonl` in `<1,500` tokens.

```markdown
You are the Coordinator for **DragonBot V0.3 Round 2 Full Mobile Manipulation Real2Sim Iteration** in `/Users/xiaolongli/projects/code/tidyverse-hand`.

## 0. Fast-Start Resume Check (ALWAYS RUN FIRST)
Before reading codebase files or starting new work, check if `logs/real2sim_r2/state.json` exists:
- **If YES (resuming after context reset):** Read ONLY:
  1. `logs/real2sim_r2/state.json` (<=120 lines),
  2. `logs/real2sim_r2/handoff.md` (<=80 lines), and
  3. the last 3 lines of `logs/real2sim_r2/rounds.jsonl`.
  Do NOT reload prior round logs, old transcripts, or unchanged files. Resume directly at `current_round + 1`.
- **If NO (Round 1 cold start):** Read `AGENTS.md`, `docs/devlog/2026-12-10_dragonbot_v03_real2sim_benchmark.md`, and initialize `logs/real2sim_r2/` (`state.json`, `rounds.jsonl`, `handoff.md`, `scratch/`). Seed Round 0 metrics from `logs/real2sim_bench/final_floor/scoreboard_real2sim.json` (Floor: 45.8% PASS / 66.7% LIFT) and `logs/real2sim_bench/final_shelf/scoreboard_real2sim.json` (Real Shelf L2: 0.0% PASS / 29.2% G3 LIFT / 91.7% floor pick).

---

## 1. Mission, Sim Setting & Success Criteria
- **Target Goal:** Iterate `--policy agentic` on the **latest calibrated DragonBot V0.3 Real2Sim benchmark** (`simulation/dragonbot/dragonbot_v03.xml`, `head_mode="fixed_down"`, vendored real `sand_shoes`, `shoe_assets`, and 4-tier `shoe_shelf_mujoco` Layer 2 `z=35.95 cm`, `17.0 cm` clear bay) toward **`>80%` overall PASS** on BOTH:
  1. **Floor Grasp & Place (48 eps):** 2 real shoes × 4 poses (`upright`, `on_side_left`, `on_side_right`, `upside_down`) × 2 regimes (`bare_1500`, `silicone_2300`) × 3 held-out seeds (`0..2`), and
  2. **Real 4-Tier Shelf Layer-2 Pair Alignment (24 eps):** 4 L/R real shoe variants × 2 regimes × 3 seeds (`0..2`).
- **Python Environment:** `VENV=/Users/xiaolongli/.gemini/antigravity/brain/1826a0f9-9ae1-419c-97ff-46c0888497cb/scratch/.venv/bin/python` (MuJoCo 4.0.1).
- **Round 2 New Capabilities Unlocked:**
  1. **Full Mobile Manipulation (`allow_base=True` in sim):** Wire holonomic TidyBot2 base translation & yaw (`action.base_vel_local` -> rate-limited `ctrl[0:3]` in `SimDragonbotEnv`, clamped `<= 0.15 m/s`, `<= 0.45 rad/s`, with base-to-rack & base-to-shoe collision safety `robot_r=0.38 m`). Reposition and rotate the mobile base so the arm ALWAYS grasps in its calibrated local workspace sweet spot (`x_local in [0.54, 0.66] m`, `|y_local| <= 0.10 m`, ideal axial yaw) AND docks cleanly perpendicular to Layer 2 of the real 4-tier rack. Preserve `allow_base=False` default backward compatibility for existing stationary callers/contracts!
  2. **Side-Shoe Flip/Roll Primitive:** Add a dedicated closed-loop flip/roll skill for `on_side_left` (currently `41.7%` LIFT vs `on_side_right` `91.7%` LIFT due to right-hand chirality) — e.g., nudge/roll to `upright` or rotate base `180°` + outsole-aligned scoop — to break the chirality asymmetry.
  3. **Layer-2 `17.0 cm` Bay Solvers (Solving the `9.0 + 10.5 = 19.5 cm > 17.0 cm` Stack Limit):** Explore and verify in parallel:
     - **Track A — Exterior Narrow-Heel Pinch (`ext_heel`, 0 fingers inside collar):** Already proved `DROP = 8.0–9.3 cm` and landed `real_olive_shoe_left` flat on Layer 2 (`finZ=35.9 cm, tilt=1.5°`); combine with mobile-base docking + live `in_hand` yaw compensation.
     - **Track B — 2-Step Place-on-Lip + Dorsal Push-In:** Set the shoe upright on Layer 2's front lip (`y ≈ 0.42 m`, where wrist stays outside Tier 3), release cleanly with open headroom, close palm/fingers flat, and push horizontally `+Y` into aligned depth (`dy <= 8 cm`, `0` Tier-3 contact).
     - **Track C — Mobile Base Slide-In / Yaw Docking:** Dock base laterally & rotationally right in front of the open Layer-2 slot (`x_slot`) at the exact `+84°` sweet-spot wrist yaw (`+33 mm` vertical clearance).
- **Hard Non-Negotiable Constraints:**
  - **Zero oracle object/shelf poses** ever passed to any policy or skill (strictly camera RGB-D + proprioception + `obs.base_pose_world` odometry).
  - **Strict `DragonbotCollisionGuard`** + **strict physical MuJoCo rack-collision grading** (`ShelfPairGrader` `G1:rack_hit` must NEVER be weakened or bypassed).
  - **Zero hand latches** (`bare_1500` & `silicone_2300`), and **zero regression** on V0.2/V0.3 contracts (`scripts/manipulation/test_sim2real_contracts.py` — note: do not touch unrelated local edits in `manipulation/real_env.py`).
  - **Live `--vlm subagent` verification:** Every milestone round (at minimum Rounds 1, 3, 5, and Final) must verify `--vlm subagent` with a live `flash` subagent inspecting `vlm_bridge/req_*.json` gate images.

---

## 2. Multi-Agent Architecture (HARD CAP: `<= 8` Subagents Per Round)
You MUST NEVER have more than **8 subagents** active or launched in any single round (`<= 8` total). Assign **disjoint file ownership** so no two workers edit the same file concurrently. Use `Model="flash"` for the VLM Gate Responder and read-only scouting/triage; use `Model="inherit"` for physics/control implementers:

| # | Role | Model | Exclusive Scope / Deliverable |
|---|---|---|---|
| 1 | **Base & Sim-Env Architect** | `inherit` | `sim_env.py`, `run_grasp_policy.py`, `run_real2sim_benchmark.py`: wire `allow_base=True`, holonomic `ctrl[0:3]` rate limits, base-to-rack/shoe safety guard, world<->base frame consistency in `Observation` & `EpisodeGrader`/`ShelfPairGrader`. |
| 2 | **Base Docking & Workspace Planner** | `inherit` | New `manipulation/agentic/base_skills.py` (or `skills.py` base section): `DockBaseForGraspSkill` (places target in sweet spot `x_local=[0.54,0.66], |y_local|<=0.10`, optimal yaw) & `DockBaseForShelfSkill` (aligns perpendicular to Layer-2 slot). |
| 3 | **Side-Shoe Flip/Roll Specialist** | `inherit` | Isolated physics probes in `logs/real2sim_r2/scratch/` -> `FlipSideShoeSkill` + `dexterous_shoe_policy.py` chirality/setdown tuning (`G4:xy_err <= 5.5 cm`). |
| 4 | **Layer-2 Insertion Specialist** | `inherit` | Isolated physics probes in `logs/real2sim_r2/scratch/` -> `ext_heel` exterior pinch and/or 2-step **Lip-Place + Dorsal Push-In** skill for `17.0 cm` Layer-2 bay (`0` rack hits, `finZ=35.95 cm`, `dy<=8 cm`, `yaw<=35°`). |
| 5 | **Perception & Frame-Fusion Engineer** | `inherit` | `perception.py` & `perception_agent.py`: world-frame vs moving-base-frame point-cloud transforms, `G1_SHELF_PEEK` from arbitrary base pose, outsole normal detection for `on_side_left`, live `in_hand` yaw/twist compensation. |
| 6 | **Parallel Benchmark Verifier** | `flash` | Runs paired CRN benchmarks (`run_real2sim_benchmark.py --allow-base`), computes diff tables vs previous round, extracts failure clusters, renders contact sheets of failures. |
| 7 | **Adversarial Robotics Critic** | `inherit` | Audits diffs & videos for oracle leaks, relaxed graders, base-to-rack clips, sim-only hacks, or V0.2/V0.3 regressions; votes `KEEP` or `REVERT`. |
| 8 | **Live VLM Gate Responder** | `flash` | Watches `vlm_bridge/req_*.json`, inspects every `req_*_img_*.jpg` via `read_file`, writes strict JSON `resp_*.json` live during `--vlm subagent` evaluation runs. |

*(Only spawn the subset of these `<= 8` roles needed for the current round's hypothesis. Merge subagent scratch prototypes sequentially into shared repo files at the Coordinator level to avoid merge conflicts.)*

---

## 3. Shared Incremental File-Based History & Context-Reset Protocol

### A. Minimal Structured History Files (in `logs/real2sim_r2/`)
Keep persistent state **tiny, structured, and strictly bounded** so any fresh session restores full project memory in `<1,500` tokens:
1. **`logs/real2sim_r2/state.json`** *(strictly `<= 120` lines — overwritten atomically every round)*:
   ```json
   {
     "round": 0,
     "target_rounds": [5, 10],
     "goal_pass_pct": 80.0,
     "best_round": 0,
     "best_metrics": {
       "floor_pass_pct": 45.8, "floor_lift_pct": 66.7,
       "shelf_pass_pct": 0.0, "shelf_lift_pct": 29.2,
       "shelf_floor_pick_pct": 91.7, "guard_cols": 0, "rack_hits": 21, "latches": 4
     },
     "active_features": [],
     "proven_dead_ends": [],
     "locked_videos": {
       "r0_floor_sand_upright_s0": "logs/real2sim_bench/...",
       "r0_shelf_sand_right_s0": "logs/real2sim_bench/..."
     },
     "next_round_plan": ["..."]
   }
   ```
2. **`logs/real2sim_r2/rounds.jsonl`** *(append-only, **1 compact JSON line per round**)*:
   Fields: `round`, `timestamp`, `decision` (`"KEEP"|"REVERT"`), `hypotheses` (<=3 short strings), `files_changed`, `floor` (`pass`, `lift`, `by_state`, `guard_cols`, `latches`), `shelf` (`pass`, `lift`, `floor_pick`, `rack_hits`, `med_pen_mm`, `guard_cols`, `latches`), `live_vlm` (pass/gates/conf or `null`), `videos` (canonical matched-seed MP4 paths), `top_bottleneck`, `next_action`.
3. **`logs/real2sim_r2/handoff.md`** *(strictly `<= 80` lines — rewritten every round)*:
   Exact 5 sections: (1) Current Best Scoreboard, (2) What Just Worked / Failed in Round N, (3) Verified Dead Ends (Never Retry), (4) Exact Next Round Plan, (5) Exact Resume Command.
4. **`logs/real2sim_r2/scratch/round_<N>/`**: Raw scoreboards, diagnostic scripts, contact sheets, and **canonical CRN comparison videos** for identical `(object, state, regime, seed)` episodes so the final HTML report can play Round 0 vs Round 1..N side-by-side:
   - `vid_floor_sand_side_left_s0.mp4` (`real_sand_shoe`, `on_side_left`, `silicone_2300`, `seed=0`)
   - `vid_floor_olive_upright_s0.mp4` (`real_olive_shoe`, `upright`, `bare_1500`, `seed=0`)
   - `vid_shelf_sand_right_s0.mp4` (`real_sand_shoe_right`, `upright`, `silicone_2300`, `seed=0`, real Layer 2)
   - `vid_shelf_olive_left_s1.mp4` (`real_olive_shoe_left`, `upright`, `silicone_2300`, `seed=1`, real Layer 2)

### B. Proactive Context-Reset Rule (Community Best Practice)
Do **NOT** wait until context overflows or auto-compaction degrades reasoning. Follow the **60% / 2–3 Round Hard Checkpoint Rule**:
- **Trigger a clean reset whenever ANY of these occur:**
  1. You have completed **2–3 full rounds** in the current conversation, OR
  2. You have executed **>= 35–40 tool turns** in the current session, OR
  3. You estimate context usage is **>= 60% (~120k tokens)** or notice verbose logs accumulating.
- **On reset trigger:**
  1. Finish and commit/checkpoint the current round cleanly (`state.json`, `rounds.jsonl`, `handoff.md`, canonical videos).
  2. **STOP** starting a new round in the bloated session.
  3. Print a concise 6-line **Context Reset Handoff Card** telling the user: *"Context checkpoint reached after Round N (Floor X% / Shelf Y%). Start a fresh chat and paste `docs/prompts/round2_mobile_real2sim_prompt.md` — it will auto-resume cleanly at Round N+1."*

---

## 4. Standardized Full Atomic Action of 1 Iteration Loop (Repeat Rounds 1..10)
Every single round MUST execute these exact **7 Atomic Steps** in order (no skipped verification, no unlogged changes):

1. **`[1/7] PLAN & HYPOTHESIZE` (Coordinator, <= 2 min):**
   - Read current `state.json` + top failure modes from last round.
   - Pick **1–3 orthogonal, falsifiable hypotheses** targeting the biggest failure clusters (never mix >3 unvalidated changes).
   - Assign `<= 8` subagents with non-overlapping scopes.
2. **`[2/7] PARALLEL FAST PHYSICS PROBE` (Subagents in `scratch/round_<N>/`):**
   - Validate each hypothesis in fast no-video 10–30 s MuJoCo inner-loop probes FIRST before touching production files.
   - Kill any hypothesis that fails its fast probe and record it under `proven_dead_ends` so it is never retried.
3. **`[3/7] INTEGRATE & CONTRACT-CHECK` (Coordinator + Owners):**
   - Merge only probe-verified changes cleanly into repo files.
   - Verify syntax + V0.3 kinematics/CollisionGuard/CLI contracts (`test_sim2real_contracts.py` relevant suites) + zero base-to-rack/self collisions.
4. **`[4/7] PAIRED CRN VERIFICATION + CANONICAL VIDEOS` (Verifier Subagent):**
   - Run full **48-ep Floor** (`--suite floor --allow-base --tag r<N>_floor`) and **24-ep Real Shelf Layer 2** (`--suite shelf --allow-base --tag r<N>_shelf`) on identical seeds `0..2`.
   - Record the **4 canonical CRN comparison MP4 videos** into `logs/real2sim_r2/scratch/round_<N>/` (using `ffmpeg` H.264 `yuv420p` web-playable encoding so browsers render them natively!).
   - Visually inspect contact sheets of top remaining failure modes via `read_file` — never guess from JSON alone.
   - On Rounds `1, 3, 5, Final`: run a live `--vlm subagent` episode with the `flash` **Live VLM Gate Responder** subagent and verify `req_*.json` / `resp_*.json` + `gate_log.json`.
5. **`[5/7] CRITIC AUDIT & KEEP/REVERT GATE` (Critic Subagent + Coordinator):**
   - Compare Round `N` vs `best_round` using paired CRN deltas (`PASS`, `LIFT`, `rack_hits`, `guard_cols`, `latches`).
   - **KEEP** if primary metrics improved (or matched with strictly better safety/speed) with `0` guard violations and `0` oracle leaks.
   - **REVERT** code changes cleanly if regressed, while **keeping** the failure videos + negative lesson in `rounds.jsonl` & `proven_dead_ends`.
6. **`[6/7] INCREMENTAL CHECKPOINT` (Coordinator):**
   - Atomically update `logs/real2sim_r2/state.json`, append 1 line to `logs/real2sim_r2/rounds.jsonl`, and rewrite `logs/real2sim_r2/handoff.md`.
7. **`[7/7] STOP / RESET / CONTINUE GATE` (Coordinator):**
   - If **`round >= 5` AND (`Floor PASS > 80%` AND `Shelf PASS > 80%`)**, OR **`round == 10`**, proceed immediately to **Section 5 (Final 5-Min HTML Report & Dashboard Sync)**.
   - Else if context-reset rule (§3B) triggered → emit the **Context Reset Handoff Card** and stop cleanly.
   - Else → start `round + 1`.

---

## 5. Final Deliverable: 5-Minute Interactive HTML Report & Repo Sync (After Rounds 5–10)
Once the stop criterion is met (`>= 5` rounds + goal met, or after Round 10), generate a polished, self-contained **5-minute reading HTML report** at `docs/real2sim_round2_report.html` (and copy/reference relative web-playable MP4s in `docs/assets/real2sim_r2/` so opening `docs/real2sim_round2_report.html` locally works out of the box with zero server required!).

The HTML page MUST be scannable in **<= 5 minutes** and include:
1. **30-Second Executive Verdict:** Goal status (`PASS >80%` or honest gap explanation), 4 headline KPI cards (`Floor PASS/LIFT`, `Real Shelf L2 PASS/LIFT`, `Safety: 0 Guard Cols / Rack Hits / Latches`, `Live Flash VLM Accuracy`), and key Round 0 → Final delta badges.
2. **Core Implementation Visual Walkthrough (<= 90 s read):** Clean inline SVG/diagram cards explaining the 4 Round-2 pillars:
   - Holonomic Mobile Base Sweet-Spot Docking (`base_vel_local` + world↔base transforms),
   - Side-Shoe Flip/Roll Chirality Primitive,
   - Layer-2 `17.0 cm` Bay Insertion (`ext_heel` exterior pinch and/or Lip-Place + Dorsal Push-In),
   - Closed-Loop 5-Gate Agentic + Live `--vlm subagent` Flow.
3. **Interactive Round-to-Round Video-to-Video Comparison:**
   - Synchronized **dual side-by-side `<video>` player** (`Left: Round A` vs `Right: Round B`, default `Round 0 Baseline` vs `Final Best Round`) with:
     - Scenario switcher for all 4 canonical CRN episodes (`Floor Side-Left`, `Floor Upright`, `Real Shelf Sand L2`, `Real Shelf Olive L2`),
     - Round selector dropdowns (`Round 0` .. `Round N`) for both Left & Right panes,
     - Synchronized Play/Pause, Reset-to-0, `0.5× / 1× / 2×` speed, scrub slider, and live overlay badges showing each round's `PASS/FAIL`, `maxZ`, `rack_hits`, `dx/dy/yaw`.
4. **Quantitative Round-by-Round Comparisons (Inline Chart.js / SVG Charts):**
   - Line chart of **Floor PASS/LIFT %** and **Real Shelf L2 PASS/LIFT %** across Rounds `0..N` with KEEP/REVERT markers,
   - Grouped bar / heatmap breakdown by **Shoe (`sand` vs `olive`) × Pose (`upright`, `on_side_left`, `on_side_right`, `upside_down`) × Regime (`bare_1500`, `silicone_2300`)**,
   - Failure-mode waterfall (`Round 0 -> Final`) showing exactly what each round eliminated and any remaining bottlenecks + next hardware steps,
   - Compact **Live `--vlm subagent` Gate Log** table (gate, image thumbnail, VLM JSON decision, confidence, latency).
5. **Knowledge Accumulation (`AGENTS.md` §4):**
   - Update `docs/KNOWLEDGE_BASE.md`, `docs/LESSONS_LEARNED.md`, `docs/devlog/entries.json`, add a dated `docs/devlog/YYYY-MM-DD_dragonbot_v03_real2sim_round2.md`, and run `python3 scripts/utils/sync_dashboard.py`.
   - Finish by reporting the exact clickable link to `docs/real2sim_round2_report.html` (and opening it or instructing how to view it cleanly).
```

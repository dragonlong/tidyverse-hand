# 2026-12-10 — DragonBot V0.3 Real-World Auto-Research (Rounds 3–7)

**Scope:** Physical Base-OFF DragonBot V0.3 (`--env real --robot v03 --head-mode fixed_down --policy agentic --vlm subagent --record --local-side-cam "Logitech Webcam C930e"`, `--max-vel 0.16`, `MAX_HAND_CURRENT_MA=2300.0`, bare PLA fingertips) across **13 recorded 4-camera trials** (`ar_r3_t1` through `ar_r7_t1`) audited end-to-end by adversarial `robotics_critic` subagents and logged to `logs/agentic/autoresearch_ledger.jsonl`.

## Session Scorecard (13 Physical Trials, 4-Cam Recorded & Critic-Audited)

| Metric | Before (End of Round 2) | After (End of Round 7) | Notes |
|---|---|---|---|
| **False Passes (Empty-Hand G5 `succeeded`)** | Possible (`round2_shoe_01` G5 drop) | **0 / 13 (0%)** | G4 det corroboration + slip-crawl guard + `loaded_digits == 0` + G5 `1.2 s` shadow-immune mid-hold check (`ar_r5_t1` & `ar_r5_t2` caught real G5 drops cleanly!) |
| **CollisionGuard Violations** | `0` | **0 / 13 (0%)** | `min_clear_mm >= 8.3 mm` across all ~13k recorded ticks |
| **Overcurrent Latches (Last 8 Trials)** | Intermittent (`ar_r4_t2`, `ar_r4_t4`) | **0 / 8 consecutive** | Eliminated by Global Advance-Freeze (`> 1950 mA`), 2-tick backoff refractory, and G5 empty-hand freeze |
| **Servo Max Temperature** | `32 °C` | **`34–35 °C`** | Safe thermal headroom (`< 48 °C` latch) across 13 continuous trials |
| **2-Attempt Cycle Time (Wall Clock)** | `~100–110 s` (VLM timeout) | **`60.2–65.2 s`** | `0` wasted VLM pauses via `prior_center_xy` + single-object cluster gate & `loaded_digits == 0` fast-fail |
| **Rescan Peak Current (`G4_RECOVER_RESCAN`)** | `4186–4316 mA` (`thA` snap-open) | **`565–591 mA`** | Keeping `thA = 0.72` (`hand_pre`) across retry rescans eliminated coupled-thumb spikes |
| **Offline `bare_2300` Sim Regression** | `real_olive_shoe:upright` PASS (`1.17 cm`) | **PASS (`0.37 cm` err)** | `maxZ = 25.0 cm`, `5.9 s` hold, `0` collisions, `0` latches; `test_sim2real_contracts.py` ALL PASS |

## Round-by-Round Engineering Progression

1. **Round 3 (`KEEP`, commit `b256300`, `ar_r3_t1`):**
   - Added G4 deterministic corroboration (`det_corrob`, `delta_max_net_ma`, retained-load guard) and G5 `1.2 s` shadow-immune mid-hold drop check (`check_g5_mid_hold` using `_shadow_immune_counts` chroma + luminance + edge clearing + `max_net_ma >= 300 mA`).
   - Verified on real hardware (`ar_r3_t1`, `ar_r5_t1`, `ar_r5_t2`): **0% false passes** across every trial; caught real G5 mid-hold drops cleanly and aborted directly to `RETREAT_UNFOLD` without descending onto dropped footwear.
2. **Round 4 (`KEEP`, commit `4412dce`, `ar_r4_t1..t5`):**
   - Decoupled `thumb_in_cav_front` yaw chirality (`yd_off > 0`, forbid `< 0°`), discovered deep-thumb opposition kinematics (lowering `pitch_deg` drops thumb `-30 mm` deeper inside the collar while leveling all 4 fingers across the vamp), made `G4` micro-lift pure vertical (`r_s = r_g`), skipped dead blocking G4 VLM pauses when `visual_checked and not det_corrob`, and invented **Global Advance-Freeze (`global_peak_ma > 1950 mA`)** + 2-tick backoff refractory to eliminate multi-finger baton-passing overcurrent relay races (`ar_r4_t4` → `ar_r4_t5` `0` latches).
3. **Round 5 (`KEEP`, commit `1057e01`, `ar_r5_t1..t4`):**
   - Lowered G2 hover micro-nudge threshold `11 → 6 mm`, added per-strategy retry diversity (`_attempted_strategies`), added opposed-thumb `G3_CLOSE` exit gate, blocked G4 `chroma_diff` false passes when geometric lift is zero (`rgb_shift_px < 2.5` & `floor_cleared < 0.08` & `z_shift < 8 mm`) + `slip_crawl_deg >= 22°` rejection, froze G5 empty-hand re-tightening (`empty_f >= 2`, `act[1]` guard), debounced `_ever_contact` (`>= 3` ticks at `deg >= 58°`) past Feetech motor-startup acceleration pulses, added proportional max-norm `_q_lift_ref` cursor in `LiftHoldPlaceSkill.LIFT`, and gated `select_target_cluster` VLM on `prior_center_xy is None and n_real_objs > 1` (cutting wall-clock time `110 s → 60.2 s` with `0` pauses).
   - `ar_r5_t2` Attempt 1 (`thumb_in_cav_left` via strategy-diversity retry) genuinely lifted the `300 g` olive sneaker `+5.4 cm` (`z_shift = +54.2 mm`) on bare PLA before dropping at G5 entry prior to the `_q_lift_ref` cursor fix.
4. **Rounds 6–7 (`KEEP` software architecture, `ar_r6_t1..t3`, `ar_r7_t1` on chunky cream EVA slide slipper):**
   - Added `loaded_digits = count(net_ma[2:7] >= 250 mA)` anti-under-clamp exit (`loaded_digits >= 3` for 3 ticks) and honest `loaded_digits == 0` G4 rejection (zero wasted G4 VLM waits).
   - Bounded `real_2300` admittance backoff (`<= 0.014`) + halved post-400 mA approach step (`+0.009`), added wide-open `HAND_OPEN_SLIDERS` + `2.2 cm` backward peel anti-lace-snag release (`LiftHoldPlaceSkill`), kept `thA = 0.72` across `lift_clear_and_rescan` (`4186 → 565–591 mA`), and added open-heel slide slipper arch-tunnel + left/right sidewall detection (`perception_agent.py`) with 4-state-safe deep poses `(26°, 52 mm) / (24°, 54 mm)` (`min_cl = 6.4–8.0 mm`, thumb `-20 mm` deeper).
   - Added two-sided major/minor `good_dim` G2 hover guard (`orchestrator.py`: `[0.78, 1.15]` major, `[0.75, 1.25]` minor) rejecting FOV-clipped or fingertip-bloated hover clouds (`ar_r6_t2` `271×108 → 326×233 mm` `+50.7 mm` corruption eliminated in `ar_r6_t3`).
   - `ar_r7_t1` cleanly executed `thumb_in_cav_front → thumb_in_cav_left` (`65.2 s`, `0` VLM pauses, `0` collisions, `0` latches, `591 mA` rescan peak, balanced 4–5 digit contact on the left EVA sidewall `thF = 847 mA`), isolating the **bare-PLA friction ceiling (`μ ≈ 0.25–0.35 < tan θ`)** on smooth convex beveled EVA foam.

## Next High-Leverage Hardware Step
- **Fit thin textured silicone fingertip pads/sleeves (`μ >= 0.85+`)** onto the Aero Hand fingertips & thumb pad, and **enable hardware `/right/torque_limit` on Robot PC** (`aero_hand_open` + `dragonbot_mac_bridge.py` soft compliance) so the verified V0.3 agentic stack transfers directly to smooth EVA slippers, heavy shoes, and multi-orientation sweeps without bare-PLA friction slip or stiff-servo contact transients.

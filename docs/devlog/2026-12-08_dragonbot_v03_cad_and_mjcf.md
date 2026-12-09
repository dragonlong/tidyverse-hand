# 2026-12-08 — DragonBot V0.3: Zero-Cut 2-DOF Pan-Tilt Head (`DragonCrane v2.1`), Split-Clamp Wrist D435 & Verified MuJoCo MJCF Asset

## Summary
Designed, dynamically verified in MuJoCo, exported to ready-to-slice `256 × 256 mm` Bambu Lab print plates, and packaged as the official **`DragonBot V0.3`** MuJoCo simulation asset (`simulation/dragonbot/dragonbot_v03.xml` & `scene_v03.xml`) for sim-first agentic robotics & active-perception experiments prior to hardware assembly and calibration.

## Key Engineering Results
1. **Zero-Cut Rear-Only 2020 H-Frame (`DragonCrane v2.1`):**
   - Uses `2× 1220 mm` rear posts (`y = ±152 mm`, `77.8 mm` clear of Vive Tracker B) + `4× 500 mm` bars (top crossbar, mid crossbar, forward boom, `45°` uncut knee brace) + all-90° metal brackets — zero aluminum cuts and avoids the overhanging white acrylic side deck.
   - **2-DOF SO-101 Pan-Tilt Head (`2× Feetech STS3215`):** `Pan ∈ [-90°, +90°]` (`12.4%` stall peak), `Tilt ∈ [-15°, +68°]` (`3.7%` stall peak, nominal `+50°`), `0 / 520` self-collisions, `< 0.21 mm` mast flex under smooth ramping (`Reg 41 = 30–50`), flat `5.5 mm` rear D455 M4 yoke (`95.0 mm` pitch, bottom-right USB-C 100% open).
2. **Compact `M5 × 10 mm` + `2020 M5` T-Nut Split-Clamp Slide-In Wrist D435 (`360°` Occlusion Sweep):**
   - Exhaustive `360°` MuJoCo sweep around the Aero Hand wrist proved dorsal (`180°`, `80–90%` occluded) and side (`±90°`, `50–75%` occluded) mounts are blocked by the `95 × 53 mm` 7-servo housing & thumb; only palm-side mounting captures unobstructed 5-digit contact.
   - Placing the D435 bar at `[+8.0, +55.5, +26.0] mm` (`0°` level roll, `-2.0°` pitch, `+11.0°` inward yaw toward thumb) puts the internal `+17.5 mm` RGB lens at `+25°` pinky-bias — capturing **all 4 fingertips + full opposable thumb pad** at `12.1–12.2 cm` (safely above D435 `11.0 cm` MinZ) while sitting `40 mm` tighter to the wrist (`0` floor hits, direct `home → ready` `CollisionGuard` PASS!).
   - Engineered 2-piece split clamp (`08a` + `08b`) for exact home `2× M5 × 10 mm` button-head screws + `2× 2020 M5` T-nuts (`7.5 mm` un-tightened stack → `2.5–4.3 mm` steel M5 thread engagement) plus drop-in `1.0 mm` & `1.8 mm` curved shims covering `Ø 62.2 – 68.0 mm` without a digital caliper.
3. **Official `DragonBot V0.3` MuJoCo Asset & Bambu Print Plates:**
   - `simulation/dragonbot/dragonbot_v03.xml` & `scene_v03.xml` (`nq = 27, nu = 18`; `qpos[0:25]` 1:1 with V0.2, `qpos[25:27]` = `joint_head_pan`/`joint_head_tilt`; `DragonbotCollisionGuard` updated to monitor `head_pan_link`/`head_tilt_link` and passes all poses + direct `home → ready`).
   - Watertight STLs & auto-packed Bambu plates in `hardware/cad/dragon_crane_v2/`: `PLATE_1_ZERO_SUPPORT_256x256.stl` (6 flat parts), `PLATE_2_TREE_SUPPORT_256x256.stl` (3 head-gantry parts), and `PLATE_3_WRIST_D435_CLAMP.stl` (6 wrist split-clamp + shim parts).

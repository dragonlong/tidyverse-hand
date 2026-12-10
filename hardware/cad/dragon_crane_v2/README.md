# DragonCrane v2.1 — 3D Printable CAD Parts (Zero-Cut Rear H-Frame + 2-DOF SO-101 Pan-Tilt Head)

Ready-to-slice watertight `.stl` files for the **DragonBot V0.3** upgrade (mounted on the V0.2 TidyBot2 base) sized for a **Bambu Lab `256 × 256 × 256 mm`** printer (`0.4 mm` nozzle, **PETG** or **PLA-CF / ABS**, `0.20 mm` layer height, **4–5 walls**, **35–40% Gyroid infill**). See [`BOM.md`](BOM.md) for verified fastener counts (`62× M5 × 10 mm` + `62× 2020 M5` T-nuts, zero `M6` bolts) and step-by-step floor assembly dimensions.

## Quick-Start: Drop These Pre-Grouped Plates Directly Into Bambu Studio
No manual arranging needed — all plates stay clear of the Bambu front-left cutter exclusion zone and front purge strip even after Bambu Studio auto-centers:

1. **`PLATE_1_ZERO_SUPPORT_256x256.stl`** — **Supports: OFF** (`6` flat parts, `11.2 mm` min gap)
   - `2× 01_rear_deck_buttress` (nested)
   - `1× 02a_knee_socket_upper_boom`
   - `1× 04_pan_base_so101`
   - `1× 05_pan_tilt_turret_so101`
   - `1× 07_static_50deg_wedge_backup` *(optional zero-wiring backup)*
2. **`PLATE_2_TREE_SUPPORT_256x256.stl`** — **Supports: Tree (auto), On build plate only** (`3` parts, `43.4 mm` min gap — completes **100% of DragonCrane v2.1 head gantry + 2-DOF pan-tilt head**)
   - `1× 02b_knee_socket_lower_xbar`
   - `1× 03_t_boom_reinforcer`
   - `1× 06_d455_tilt_yoke_so101` *(flat face-down, needs zero supports)*
3. **`PLATE_3_WRIST_D435_CLAMP.stl`** — **Supports: Tree (auto), On build plate only** (`6` parts, `17.7 mm` min gap, `86.2 cm³` — **uses ONLY `2× M5 × 10 mm` screws + `2× 2020 M5 T-nuts`, tolerance-proof Ø 62.2–68.0 mm!**)
   - `1× 08a_wrist_d435_clamp_body` (lower `180°` clamp half + `3.5 mm` stiffened `M5 × 10 mm` ears + `+26°` pinky-bias level slide-in D435 sleeve `[+8, +55.5, +26] mm`, `0°` roll, `-2°` pitch, `+11°` inward yaw toward thumb)
   - `1× 08b_wrist_d435_clamp_cap` (upper `180°` clamp cap with open-top captive `2020 M5` T-nut anti-spin pockets — zero supports)
   - `2× 08c_wrist_shim_1p0mm` (`1.0 mm` drop-in curved liners — locks `Ø 63.8–66.0 mm`)
   - `2× 08d_wrist_shim_1p8mm` (`1.8 mm` drop-in curved liners — locks `Ø 62.2–64.4 mm`)
   - *Assembly tip:* Drop 2× `2020 M5` T-nuts straight into the top pockets of `08b`, add 1 wrap of electrical tape around the black adapter, test bare clamp first (`Ø 65.8–68.0 mm`) or drop in the `1.0 mm` / `1.8 mm` shim pair, and tighten `2× M5 × 10 mm` screws from below!

## Individual STL Files (For Single-Part Reprints)
- `01_rear_deck_buttress.stl` (`×2`) — Rear `1220 mm` post → white acrylic deck stiffener (`5.0 mm` flanges for `M5 × 10 mm`)
- `02a_knee_socket_upper_boom.stl` (`×1`) — Upper `45°` 2020 socket (`X`-aligned for underside of `500 mm` center boom)
- `02b_knee_socket_lower_xbar.stl` (`×1`) — Lower `45°` 2020 socket (`Y`-aligned T-foot for `500 mm` mid rear crossbar)
- `03_t_boom_reinforcer.stl` (`×1`) — Anti-twist T-saddle locking `500 mm` center boom onto top `500 mm` rear crossbar
- `04_pan_base_so101.stl` (`×1`) — Front boom end-cap + upright Feetech `STS3215 #1` Pan pocket (`+Z` shaft)
- `05_pan_tilt_turret_so101.stl` (`×1`) — Pan 25T metal horn plate + `42 mm` riser + horizontal `STS3215 #2` Tilt cradle
- `06_d455_tilt_yoke_so101.stl` (`×1`) — SO-101 dual-horn U-yoke (active + idle wheel) + flat `5.5 mm` rear D455 M4 mounting plate (`95.0 mm` pitch — reuses your existing 2× black M4 screws; leaves curved body & bottom-right USB-C plug 100% open; prints flat with zero supports!)
- `07_static_50deg_wedge_backup.stl` (`×1`, optional) — Zero-wiring static `50°` adapter for existing white D455 clevis
- `08a_wrist_d435_clamp_body.stl` & `08b_wrist_d435_clamp_cap.stl` (`×1` each) — 2-piece split-clamp collar (**`2× M5 × 10 mm` screws + `2× 2020 M5` captive T-nuts**, `1.8 mm` pinch gap, zero drilling / zero hand unbolting; leaves rear `17 mm` YAM Torx J6 pockets 100% open) + slide-in RealSense D435 sleeve (`[+8.0, +55.5, +26.0] mm`, `0°` roll, `-2°` pitch, `+11°` inward yaw → `+25°` pinky-bias RGB lens capturing all 4 fingertips + full opposable thumb pad at `12.1–12.2 cm`)
- `08c_wrist_shim_1p0mm.stl` (`×2`) & `08d_wrist_shim_1p8mm.stl` (`×2`) — Zero-support curved drop-in clamp liners covering `Ø 62.2–68.0 mm` wrist adapters without needing a digital caliper

## Verified Bolt Hole Clearances (Tuned for Bambu `0.4 mm` Nozzle)
- **Standard 2020 T-slot (`M5 × 10 mm` / `M5 × 12 mm`):** `Ø 5.4 mm` holes through **`5.0 mm`** flanges (`20.5 × 20.5 mm` extrusion pockets)
- **RealSense D455 rear mount (`M4`):** `Ø 4.4 mm` holes at exact `95.0 mm` pitch
- **SO-101 horns, YAM `link_6`, Aero Hand, D435 rear lock (`M3`):** `Ø 3.3 mm` holes (`Ø 6.6 mm` center M3 socket access)
- **Feetech `STS3215` body & `16 mm` horn ring (`M2 × 6 mm`):** `Ø 2.4 mm` holes

## Parametric Source, BOM & Verification Media
- `BOM.md` — Complete verified DragonBot V0.3 fastener BOM (`62× M5 × 10 mm`, `62× 2020 M5` T-nuts, zero `M6`) & step-by-step floor assembly dimensions
- `floor_assembly_blueprint.png` — 4-panel floor assembly visual guide (`304 mm` post pitch, `355 mm` xbar spacing, `294 mm` buttress offset, boom tip & frame joints; also interactive in `simulation/dragonbot_head_gantry/`)
- `generate_stls.py` — Parametric generator for DragonCrane v2.1 (`01`..`07` + Plates 1–2; edit `TOL_SLIP = 0.25` mm for slip-fit tuning)
- `generate_wrist_d435_stl.py` — Parametric generator for the `M5 × 10 mm` T-nut split-clamp wrist D435 & drop-in shims (`08a`..`08d` + Plate 3)
- `bambu_plates_preview.png` — Top-down & 3/4 build-plate clearance check
- `dynamics_animation.mp4` *(gitignored local media)* — 30 fps MuJoCo 2-DOF Pan-Tilt dynamics & `head_cam` animation (set `STS3215` hardware acceleration `Reg 41 = 30–50` and tilt cap `+68°`)

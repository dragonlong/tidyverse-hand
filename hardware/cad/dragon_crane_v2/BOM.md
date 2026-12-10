# DragonBot V0.3 — Complete Bill of Materials (BOM) & Floor Assembly Guide

Covers **100% of the new V0.3 hardware**:
- **DragonCrane v2.1** (Zero-Cut Rear 2020 H-Frame + Active 2-DOF SO-101 Pan-Tilt Head)
- **Compact Split-Clamp Slide-In Wrist D435 Mount** (`08a` + `08b` + drop-in shims)

> **Fastener rule:** You do **NOT** need any `M6` bolts. Everything on the 2020 aluminum frame AND the wrist D435 clamp uses **`M5 × 10 mm`** + **`2020 M5` slide-in/roll-in T-nuts** (your exact `BHSS.M5X10-100` box + T-nut bag!).

---

## 1. Fastener Summary Table (Exact Counts Verified From STL Source)

| Fastener Size | Qty Needed | Recommended On-Hand | Where Used |
|---|---:|---:|---|
| **`M5 × 10 mm`** button-head screws | **62** *(up to 74 if doubling brackets)* | **80** *(1× 100-pack covers all!)* | All 2020 printed parts (`01`..`04`), all `90°` metal 2020 corner brackets, and Wrist D435 split clamp (`08a`/`08b`) |
| **`2020 M5` Roll-In / Slide-In T-Nuts** | **62** *(up to 70 if doubling brackets)* | **75** | Every `M5 × 10 mm` 2020 extrusion joint + **`2×` dropped into `08b` wrist clamp pockets** |
| **`M5 × 16–20 mm` + M5 nut + washer** *(optional)* | **4** | **4** | Only if through-bolting `01_rear_deck_buttress` (`×2`) through the white acrylic deck (if clamping into an underlying 2020 rail, use `M5 × 10 mm` + T-nuts instead) |
| **`M4 × 10 mm`** *(max `12 mm`)* | **2** | **2** | **Head RealSense D455** rear mounting holes (`95.0 mm` pitch) through `5.5 mm` plate `06` — **reuse your existing 2× black D455 screws!** |
| **`M3 × 6 mm`** *(optional, max `8 mm` w/ washer)* | **2** *(optional)* | **2** | Optional rear lock screws into **Wrist RealSense D435** (`45.0 mm` pitch) through `3.2 mm` back wall of `08a` (not required — snap-detents + zip tie already lock D435!) |
| **`M3 × 8–10 mm`** | **6–10** *(or 18 if using M3 horn holes)* | **16** | `2×` STS3215 center shaft horn screws (in servo box), `4–8×` Tilt servo casing ears in `05`, `1×` Tilt coaxial idle-wheel hub *(optional `12×` on 14 mm BCD horn rings)* |
| **`M2 × 6–8 mm`** | **16** | **20** | `4×` Pan servo bottom holes in `04`, `4×` Pan 25T metal horn (`16 mm` BCD) in `05`, `8×` Tilt active horn + idle wheel (`16 mm` BCD) in `06` *(usually included in STS3215 / SO-101 horn kits)* |
| **Small Nylon Zip Ties** (`2.5 mm` wide) | **3–4** | **6** | Wrist D435 `-X` retention & USB-C strain-relief loop + head D455 USB-C / STS3215 daisy-chain wire routing |
| **Electrical Tape** *(or thin rubber grip tape)* | **1 strip** | **1 roll** | 1 wrap around the black `~Ø 66 mm` wrist adapter before clamping `08a`/`08b` for zero-slip friction |

---

## 2. Per-Part Fastener Breakdown

### A. 2020 Frame & Printed Parts (`M5 × 10 mm` + `2020 M5` T-Nuts)
| Component | Qty | `M5 × 10 mm` | `2020 M5` T-Nuts | Notes |
|---|---:|---:|---:|---|
| `01_rear_deck_buttress.stl` *(Plate 1)* | 2 | 6 (+4 deck) | 6 (+4 optional) | `3` into each `1220 mm` vertical post; `2` into deck/rail |
| `02a_knee_socket_upper_boom.stl` *(Plate 1)* | 1 | 6 | 6 | `2` into `500 mm` boom bottom + `4` into `45°` knee brace |
| `02b_knee_socket_lower_xbar.stl` *(Plate 2)* | 1 | 6 | 6 | `2` into `500 mm` mid crossbar + `4` into `45°` knee brace |
| `03_t_boom_reinforcer.stl` *(Plate 2)* | 1 | 14 *(min 8)* | 14 *(min 8)* | `8` on top crossbar + `6` on center boom (all 14 = zero twist!) |
| `04_pan_base_so101.stl` *(Plate 1)* | 1 | 4 | 4 | `2` top + `1` left + `1` right on front tip of `500 mm` boom |
| `08a` + `08b` Wrist D435 Split Clamp *(Plate 3)* | 1 set | 2 | 2 | Drop `2× 2020 M5` T-nuts into `08b` top pockets; tighten `2× M5×10` from below |
| **`90°` Metal 2020 Corner Brackets** | **12–16** | **24–32** | **24–32** | `4` bottom posts→TidyBot2 rear rails (`8` if doubled), `2–4` top crossbar, `4` mid crossbar, `2` optional under boom |

### B. Aluminum Stock, Servos & Cameras
| Item | Qty | Spec |
|---|---:|---|
| Black European Standard **2020 Extrusion — `1220 mm`** | **2** | Uncut vertical rear posts (laid flat on ground during assembly) |
| Black European Standard **2020 Extrusion — `500 mm`** | **4** | Uncut: `1×` top crossbar, `1×` mid crossbar, `1×` center boom, `1×` `45°` knee brace |
| `90°` Cast Aluminum **2020 Corner Brackets** | **12–16** | Standard `20 × 20 mm` 2-hole 90° L-brackets |
| **Feetech `STS3215`** Smart Bus Servos (`7.4V` / `12V`) | **2** | `#1` Pan (upright in `04`), `#2` Tilt (horizontal in `05`) + `2×` 25T round metal horns + `1×` SO-101 coaxial idle wheel + `2×` 3-pin JST cables |
| **Intel RealSense D455** *(Head)* | **1** | Bolts flat onto `06` via `2× M4 × 10 mm` (`95.0 mm` pitch), USB-C exiting straight down on robot RIGHT (`-Y`) |
| **Intel RealSense D435** *(Wrist)* | **1** | Slides into `08a` from thumb (`-X`) side; curved `R=12.7 mm` cradle + `0.45 mm` snap-detents + zip tie (or `2× M3 × 6 mm`) |

---

## 3. Floor Assembly Quick Dimensions (Two `1220 mm` Rails Laid Flat on the Ground)
Open **MuJoCo Studio** (`Floor Assembly (Flat)` default view) or `floor_assembly_blueprint.png` alongside your parts:
1. Lay the **two `1220 mm` rails** parallel on the floor, **`304 mm` center-to-center** (`284 mm` inner gap between them).
2. Bolt the **top `500 mm` crossbar** flush across the **top ends** of both `1220 mm` rails (centered: `98 mm` overhang left & right) using `2–4× 90°` metal brackets.
3. Bolt the **mid `500 mm` crossbar** on the **TOP face** (pointing up off the floor) of both `1220 mm` rails at **`355 mm` below the top crossbar** (`865 mm` up from the bottom ends of the `1220 mm` rails) using `4× 90°` metal brackets.
4. Slide **`03_t_boom_reinforcer`** onto the center of the top crossbar and lock the **`500 mm` center boom** pointing **straight UP** off the floor (flush at the rear edge of the top crossbar).
5. Mount **`02b`** at the center of the mid crossbar and **`02a`** on the underside of the upright `500 mm` boom (`~390 mm` up from the top crossbar back face), and drop the uncut **`500 mm` `45°` knee brace** straight into both sockets!
6. Mount the **`2× 01_rear_deck_buttress`** triangles pointing UP on both `1220 mm` rails with their flat bottom foot at **`294 mm` from the bottom ends** of the `1220 mm` rails (this seats squarely on TidyBot2's `379 mm` acrylic deck once lifted upright!).
7. Slide **`04_pan_base_so101`** onto the top tip of the `500 mm` boom, install **`STS3215 #1` (Pan)**, bolt **`05_pan_tilt_turret_so101`** onto the Pan 25T horn, install **`STS3215 #2` (Tilt)** + horn + idle wheel, attach **`06_d455_tilt_yoke_so101`**, and bolt your **RealSense D455** with your **`2×` black `M4 × 10 mm` screws** (USB-C pointing down on robot RIGHT)!
8. **Before powering servos:** set Feetech `STS3215` acceleration limit `Reg 41 = 30–50`, zero both servos at `Pan = 0°, Tilt = 0°` (horizontal), and enforce software tilt range `[-15°, +68°]`.

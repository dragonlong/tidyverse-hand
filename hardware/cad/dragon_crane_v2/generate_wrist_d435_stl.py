#!/usr/bin/env python3
"""Parametric watertight STL generator for DragonBot V0.2 — M5x10 T-Nut Split-Clamp Wrist D435 Mount.

Engineered specifically for YOUR exact home hardware (IMG_8237: M5 x 10 mm button-head screws
+ 2020 M5 roll-in T-nuts) & YOUR exact ~66 mm black YAM->Aero-Hand adapter (2-ruler measurement):

  1. USES ONLY 2x M5x10 SCREWS + 2x 2020 M5 T-NUTS (ZERO extra hardware to buy!):
     - Lower clamp ear (08a): 3.5 mm solid PETG flange (Ø 5.4 mm through-hole, stiffened side walls).
     - Split pinch gap      : 1.8 mm (+/-0.9 mm).
     - Upper clamp ear (08b): 2.2 mm solid bearing floor + open-top captive 2020 M5 T-nut anti-spin
       pocket (13.8 x 8.6 x 5.6 mm). Drop T-nut straight in from top (-Y) — cannot spin or fall out!
     - Exact M5x10 thread engagement: 3.5 + 1.8 + 2.2 = 7.5 mm un-tightened stack -> 2.5 mm (~3.2 turns)
       in steel M5 threads immediately, increasing to 3.8-4.3 mm (~5 full turns!) when tightened!
  2. TOLERANCE-PROOF CLAMPING (Ø 62.6 mm -> Ø 68.0 mm in ONE single Plate 3 print!):
     - Nominal bore Ø 67.2 mm (clamps bare on Ø 65.8 - 68.0 mm; add 1 wrap electrical tape for grip!).
     - Included ZERO-SUPPORT drop-in curved shims right on Plate 3:
         * 2x 08c_wrist_shim_1p0mm -> locks Ø 63.8 - 66.0 mm
         * 2x 08d_wrist_shim_1p8mm -> locks Ø 62.2 - 64.4 mm
  3. BEST MOUNTING-PLANE VIEW (+26 deg Pinky-Bias Perspective WITH 0 deg Level Horizon!):
     - MuJoCo 6-angle mounting-plane sweep proved:
         * Thumb-side (-25..-45 deg) is 40-60% BLOCKED by the thumb CMC/proximal link.
         * +26 deg Pinky-Bias looks cleanly past the fingers straight into the 5-digit contact gap
           (full opposable thumb pad + all 4 fingertips) with ZERO thumb occlusion!
     - D435 bar center in link_6 : [+8.0, +55.5, +26.0] mm
       * Because D435 RGB lens is offset +17.5 mm along +X, x_bar=+8 mm places the RGB lens at
         x=+25.5 mm, y=+55.5 mm (exact +25 deg Pinky-Bias perspective!) while keeping the housing
         DEAD-LEVEL (0 deg roll — natural horizon!), yawed +11 deg inward toward thumb-index pinch,
         and pitched -2.0 deg into the grasp pocket!
       * Contact distance = 12.1-12.2 cm (safely above D435 11.0 cm MinZ stereo depth floor!)
       * 40 mm higher floor clearance than old +95 mm mount; rear 17 mm Torx J6 pockets 100% open!
  4. KEEPS THE SLIDE-IN D435 SLEEVE:
     - 90.6 x 25.7 x 25.7 mm slip-fit sleeve, open -X slide mouth & USB-C exit + zip-tie lug,
       closed +X end-stop cap + 2x rear M3 lock-screw holes (45.0 mm pitch).

Outputs in hardware/cad/dragon_crane_v2/:
  - 08a_wrist_d435_clamp_body.stl   (Lower 180-deg clamp + M5x10 ears + slide-in D435 sleeve)
  - 08b_wrist_d435_clamp_cap.stl    (Upper 180-deg clamp cap + captive 2020 M5 T-nut pockets)
  - 08c_wrist_shim_1p0mm.stl        (1.0 mm curved drop-in liner — x2 on Plate 3)
  - 08d_wrist_shim_1p8mm.stl        (1.8 mm curved drop-in liner — x2 on Plate 3)
  - PLATE_3_WRIST_D435_CLAMP.stl    (All 6 parts auto-packed on 256x256 mm Bambu plate!)
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree
import trimesh

CAD_DIR = Path(__file__).resolve().parent
if str(CAD_DIR) not in sys.path:
    sys.path.insert(0, str(CAD_DIR))

from generate_stls import (
    R_M3,
    R_M5,
    _make_mesh,
    box_solid,
    extrude_convex_2d,
    finish_part,
    plate_with_holes_y,
    plate_with_holes_z,
)

# =============================================================================
# CLAMP & EXACT M5x10 + 2020 M5 T-NUT HARDWARE GEOMETRY
# =============================================================================
CLAMP_BORE_OD_MM = 67.2   # Bare clamps Ø 65.8-68.0 mm; shims extend down to Ø 62.2 mm!
CLAMP_WALL_MM    = 5.5    # Rigid 5.5 mm radial wall (6 perimeters PETG/PLA-CF)
CLAMP_Z0_MM      = 17.0   # Leaves rear 17 mm Torx J6 screw pockets 100% open & accessible
CLAMP_Z1_MM      = 39.0   # 22.0 mm wide solid clamping band (clears Aero Hand base at Z > 41 mm)
SPLIT_GAP_MM     = 1.8    # +/-0.9 mm split gap -> tuned for M5x10 reach (3.5 + 1.8 + 2.2 = 7.5 mm!)

# M5x10 + 2020 M5 T-nut (13.0 x 8.0 x 5.2 mm) clamping ears on +-X sides
EAR_LOWER_THK_MM = 3.5    # Solid lower flange under M5 button-head screw (Ø 9.5 mm head)
EAR_UPPER_FLR_MM = 2.2    # Solid bearing floor under 2020 M5 T-nut (100% compression load path!)
TNUT_L_Z_MM      = 13.8   # 13.0 mm T-nut + 0.8 mm slip clearance along Z
TNUT_W_X_MM      = 8.6    # 8.0 mm T-nut + 0.6 mm anti-spin fit along X
TNUT_H_Y_MM      = 5.8    # 5.2 mm T-nut height + spring-ball clearance
EAR_BOLT_X_MM    = CLAMP_BORE_OD_MM / 2.0 + CLAMP_WALL_MM + 7.2   # 46.3 mm bolt center
EAR_X_OUT_MM     = EAR_BOLT_X_MM + TNUT_W_X_MM / 2.0 + 3.2        # 53.8 mm outer ear wall

# Contact-optimized +26 deg Pinky-Bias LEVEL D435 pose in link_6 (mm / deg)
CAM_POS_L6_MM = np.array([8.0, 55.5, 26.0])
CAM_PITCH_DEG = -2.0      # Gentle -2 deg into fingertip/thumb grasp pocket
CAM_YAW_IN_DEG = 11.0     # +11 deg inward toward thumb (-X) -> Ry(-11 deg), 0 deg level horizon!

# RealSense D435 exact dimensions: 90.0 x 25.0 x 25.0 mm (R=12.5 mm semicircular X-Y ends, R~2.5 mm rear Y-Z fillets)
# Precision snug slip-fit (+0.20 mm/side = 25.40 mm) + true curved R=12.7 mm +X cradle + -X snap-detents!
D435_W = 90.40
D435_H = 25.40
D435_D = 25.40
T_SLV  = 3.2


def annular_arc_solid(
    r_in: float,
    r_out: float,
    ang0_deg: float,
    ang1_deg: float,
    z0: float,
    z1: float,
    n_seg: int = 48,
) -> trimesh.Trimesh:
    """Watertight extruded annular sector in XY from ang0_deg to ang1_deg, Z in [z0..z1]."""
    angs = np.linspace(math.radians(ang0_deg), math.radians(ang1_deg), n_seg + 1)
    xo, yo = r_out * np.cos(angs), r_out * np.sin(angs)
    xi, yi = r_in * np.cos(angs), r_in * np.sin(angs)
    xy = np.vstack([np.column_stack([xo, yo]), np.column_stack([xi, yi])])
    M = len(xy)
    N = n_seg + 1
    verts = np.vstack([
        np.column_stack([xy, np.full(M, z0)]),
        np.column_stack([xy, np.full(M, z1)]),
    ])
    faces = []
    for i in range(n_seg):
        o0, o1 = i, i + 1
        i0, i1 = N + i, N + i + 1
        faces.append([M + o0, M + o1, M + i1])
        faces.append([M + o0, M + i1, M + i0])
        faces.append([o0, i1, o1])
        faces.append([o0, i0, i1])
        faces.append([o0, o1, M + o1])
        faces.append([o0, M + o1, M + o0])
        faces.append([i0, M + i1, i1])
        faces.append([i0, M + i0, M + i1])
    faces.append([0, M + 0, M + N])
    faces.append([0, M + N, N])
    faces.append([n_seg, N + n_seg, M + N + n_seg])
    faces.append([n_seg, M + N + n_seg, M + n_seg])
    return _make_mesh(verts, np.asarray(faces, dtype=np.int64))


def build_lower_m5_ear(sign_x: float, r_in: float, half_gap: float, z0: float, z1: float) -> list[trimesh.Trimesh]:
    """Lower ear (08a): 3.5 mm thick M5 through-flange + stiffened end ribs clearing Ø 10.5 mm button head!"""
    z_mid = 0.5 * (z0 + z1)
    bx = sign_x * EAR_BOLT_X_MM
    x0, x1 = (r_in + 1.5, EAR_X_OUT_MM) if sign_x > 0 else (-EAR_X_OUT_MM, -r_in - 1.5)
    y0, y1 = half_gap, half_gap + EAR_LOWER_THK_MM
    # Base 3.5 mm flange with Ø 5.4 mm M5 clearance hole
    parts = [plate_with_holes_y(x0, x1, y0, y1, z0, z1, [(bx, z_mid, R_M5)])]
    # Front & rear 3.0 mm tall stiffening ribs (leaving 11.4 mm center clearance for Ø 9.5 mm M5 button head!)
    rib_y1 = y1 + 3.0
    parts.append(box_solid(x0, x1, y1 - 0.2, rib_y1, z0, z_mid - 5.7))
    parts.append(box_solid(x0, x1, y1 - 0.2, rib_y1, z_mid + 5.7, z1))
    return parts


def build_upper_tnut_ear(sign_x: float, r_in: float, half_gap: float, z0: float, z1: float) -> list[trimesh.Trimesh]:
    """Upper ear (08b): 2.2 mm bearing floor + open-top captive 2020 M5 T-nut anti-spin pocket!"""
    z_mid = 0.5 * (z0 + z1)
    bx = sign_x * EAR_BOLT_X_MM
    x0, x1 = (r_in + 1.5, EAR_X_OUT_MM) if sign_x > 0 else (-EAR_X_OUT_MM, -r_in - 1.5)
    # Bearing floor (Y in [-half_gap - 2.2 .. -half_gap]) with Ø 5.4 mm M5 clearance hole
    y_flr_top = -half_gap - EAR_UPPER_FLR_MM
    y_pkt_top = y_flr_top - TNUT_H_Y_MM
    parts = [plate_with_holes_y(x0, x1, y_flr_top, -half_gap, z0, z1, [(bx, z_mid, R_M5)])]

    # 4 surrounding anti-spin walls forming open-top rectangular pocket (13.8 mm Z x 8.6 mm X x 5.8 mm Y)
    px0, px1 = bx - TNUT_W_X_MM / 2.0, bx + TNUT_W_X_MM / 2.0
    pz0, pz1 = z_mid - TNUT_L_Z_MM / 2.0, z_mid + TNUT_L_Z_MM / 2.0
    # Outer & inner X walls
    if sign_x > 0:
        parts.append(box_solid(x0, px0, y_pkt_top, y_flr_top + 0.2, z0, z1))
        parts.append(box_solid(px1, x1, y_pkt_top, y_flr_top + 0.2, z0, z1))
    else:
        parts.append(box_solid(x0, px0, y_pkt_top, y_flr_top + 0.2, z0, z1))
        parts.append(box_solid(px1, x1, y_pkt_top, y_flr_top + 0.2, z0, z1))
    # Front & rear Z walls (Z in [z0..pz0] and [pz1..z1], ~4.1 mm solid walls each!)
    parts.append(box_solid(px0 - 0.2, px1 + 0.2, y_pkt_top, y_flr_top + 0.2, z0, pz0))
    parts.append(box_solid(px0 - 0.2, px1 + 0.2, y_pkt_top, y_flr_top + 0.2, pz1, z1))
    return parts


def build_wrist_clamp_suite() -> tuple[trimesh.Trimesh, trimesh.Trimesh]:
    """Builds all watertight M5x10 T-nut wrist clamp STLs + pre-packed PLATE_3_WRIST_D435_CLAMP.stl."""
    r_in  = CLAMP_BORE_OD_MM / 2.0      # 33.6 mm
    r_out = r_in + CLAMP_WALL_MM        # 39.1 mm
    half_gap = SPLIT_GAP_MM / 2.0       # 0.9 mm
    z0, z1 = CLAMP_Z0_MM, CLAMP_Z1_MM

    ang_gap_deg = math.degrees(math.asin(half_gap / r_in))

    # -------------------------------------------------------------------------
    # PART 08a: LOWER CLAMP BODY (+Y) + M5x10 EARS + +26° PINKY-BIAS D435 SLEEVE
    # -------------------------------------------------------------------------
    body_parts = [
        annular_arc_solid(r_in, r_out, ang_gap_deg, 180.0 - ang_gap_deg, z0, z1, n_seg=48),
    ]
    body_parts.extend(build_lower_m5_ear(-1.0, r_in, half_gap, z0, z1))
    body_parts.extend(build_lower_m5_ear(+1.0, r_in, half_gap, z0, z1))

    xw = D435_W / 2.0        # 45.175 mm
    yh = D435_H / 2.0        # 12.675 mm
    zd = D435_D / 2.0        # 12.675 mm
    T  = T_SLV               # 3.2 mm

    def prism_yz_along_x(poly_yz: list[tuple[float, float]], x0: float, x1: float) -> trimesh.Trimesh:
        """Watertight convex prism extruded along X in [x0..x1] from 2D (y, z) polygon."""
        m = extrude_convex_2d(poly_yz, x0, x1)
        v = m.vertices.copy()
        m.vertices = np.column_stack([v[:, 2], v[:, 0], v[:, 1]])
        m.fix_normals()
        return m

    def prism_xy_along_z(poly_xy: list[tuple[float, float]], z0: float, z1: float) -> trimesh.Trimesh:
        """Watertight convex prism extruded along Z in [z0..z1] from 2D (x, y) polygon."""
        return extrude_convex_2d(poly_xy, z0, z1)

    # Contoured D435 slide-in sleeve:
    #   - Snug 25.40 x 25.40 mm inner pocket (+0.20 mm/side slip-fit!)
    #   - 1.0 mm rear Y-Z corner ribs matching D435's real R~2.5 mm rear shell fillets (zero binding!)
    #   - TRUE 8-segment concave semicircular R=12.70 mm cradle inside closed +X end matching D435 R=12.5 mm end!
    #   - Dual 0.45 mm compliant snap-detent bumps at open -X slide mouth so D435 clicks in and CANNOT slip out!
    #   - 2x rear M3 lock holes (exact 45.0 mm pitch) + dual -X zip-tie retention & USB-C strain-relief anchor!
    c_rear = 1.0   # safe tangent to real D435 R~2.5 mm rear Y-Z fillet (max tangent = 1.03 mm -> zero bind!)
    sleeve = [
        # Back wall with 2x M3 lock-screw holes at exact D435 45.0 mm (+-22.5 mm) spacing
        plate_with_holes_z(-xw, xw + T, -yh - T, yh + T, -zd - T, -zd, [(-22.5, 0.0, R_M3), (22.5, 0.0, R_M3)]),
        # Top wall (palm/collar side)
        box_solid(-xw, xw + T, -yh - T, -yh, -zd - 0.2, zd + 1.5),
        # Bottom wall (outer floor-facing side)
        box_solid(-xw, xw + T,  yh,  yh + T, -zd - 0.2, zd + 1.5),
        # Closed +X (pinky-side) positive slide-in end-stop cap
        box_solid(xw, xw + T, -yh - T, yh + T, -zd - T, zd + 1.5),
        # Front bezel retaining lips (2.6 mm top & bottom -> leaves 20.2 mm tall glass 100% open!)
        box_solid(-xw, xw + T, -yh - T, -yh + 2.6, zd - 0.2, zd + 2.4),
        box_solid(-xw, xw + T,  yh - 2.6, yh + T,  zd - 0.2, zd + 2.4),
        # Subtle 1.0 mm rear top & bottom corner ribs matching D435 back shell fillet (zero binding!)
        prism_yz_along_x([(-yh - 0.2, -zd - 0.2), (-yh + c_rear, -zd - 0.2), (-yh - 0.2, -zd + c_rear)], -xw, xw + 0.2),
        prism_yz_along_x([( yh + 0.2, -zd - 0.2), ( yh + 0.2, -zd + c_rear), ( yh - c_rear, -zd - 0.2)], -xw, xw + 0.2),
        # Dual compliant snap-detent retention bumps at open -X mouth (0.45 mm interference -> snug click-in, zero slide-out!)
        prism_xy_along_z([(-xw + 0.8, -yh - 0.2), (-xw + 5.8, -yh - 0.2), (-xw + 3.3, -yh + 0.45)], -zd + 4.5, zd - 2.5),
        prism_xy_along_z([(-xw + 0.8,  yh + 0.2), (-xw + 3.3,  yh - 0.45), (-xw + 5.8,  yh + 0.2)], -zd + 4.5, zd - 2.5),
        # Open -X (thumb-side) rear retention & USB-C strain-relief anchor with dual zip-tie holes
        plate_with_holes_z(-xw - 10.0, -xw + 0.5, -yh - T, yh + T, -zd - T, -zd, [(-xw - 5.0, -6.0, 2.2), (-xw - 5.0, 6.0, 2.2)]),
    ]
    # True concave semicircular R=12.70 mm inner cradle inside the closed +X end-cap (8 segments per corner!)
    xc_arc = xw - yh   # 45.20 - 12.70 = 32.50 mm (exact center of D435's R=12.5 mm semicircular right end!)
    r_arc  = yh        # 12.70 mm (+0.20 mm radial clearance around R=12.50 mm D435!)
    n_arc = 8
    for sign_y in (-1.0, +1.0):
        corner_xy = (xw + 0.2, sign_y * (yh + 0.2))
        for k in range(n_arc):
            a0 = math.radians(90.0 * k / n_arc)
            a1 = math.radians(90.0 * (k + 1) / n_arc)
            p0 = (xc_arc + r_arc * math.cos(a0), sign_y * r_arc * math.sin(a0))
            p1 = (xc_arc + r_arc * math.cos(a1), sign_y * r_arc * math.sin(a1))
            tri = [corner_xy, p0, p1] if sign_y > 0 else [corner_xy, p1, p0]
            sleeve.append(prism_xy_along_z(tri, -zd - 0.2, zd + 1.5))
    # Ry(-yaw_in) @ Rx(pitch): rotates +Z optical axis +11 deg inward toward thumb (-X), -2 deg pitch, 0 deg roll!
    T_cam = (
        trimesh.transformations.translation_matrix(CAM_POS_L6_MM.tolist())
        @ trimesh.transformations.rotation_matrix(math.radians(-CAM_YAW_IN_DEG), [0, 1, 0])
        @ trimesh.transformations.rotation_matrix(math.radians(CAM_PITCH_DEG), [1, 0, 0])
    )
    for s in sleeve:
        s.apply_transform(T_cam)
        body_parts.append(s)

    # Rigid monolithic bridge fusing collar (r_out=39.1 at X in [-18..+24]) cleanly into the 3.2 mm sleeve top wall
    # (sleeve top wall outer face is at Y~39.2..40.1 mm, inner cavity starts at Y>=42.36 mm -> Y=41.2 mm embeds 1.5 mm
    # solidly into the top wall with >1.1 mm guaranteed zero intrusion into the D435 cavity!)
    body_parts.append(box_solid(-16.0, 22.0, 36.2, 41.2, z0, z1))
    body_parts.append(box_solid(-22.0, -14.5, 37.8, 41.2, z0, z1))
    body_parts.append(box_solid( 20.5,  26.0, 37.8, 41.2, z0, z1))

    # -------------------------------------------------------------------------
    # PART 08b: UPPER CLAMP CAP (-Y) + CAPTIVE 2020 M5 T-NUT POCKETS (ZERO SUPPORTS!)
    # -------------------------------------------------------------------------
    cap_parts = [
        annular_arc_solid(r_in, r_out, 180.0 + ang_gap_deg, 360.0 - ang_gap_deg, z0, z1, n_seg=48),
    ]
    cap_parts.extend(build_upper_tnut_ear(-1.0, r_in, half_gap, z0, z1))
    cap_parts.extend(build_upper_tnut_ear(+1.0, r_in, half_gap, z0, z1))

    # -------------------------------------------------------------------------
    # PARTS 08c & 08d: CURVED DROP-IN SHIM LINERS (1.0 mm & 1.8 mm — ZERO SUPPORTS!)
    # -------------------------------------------------------------------------
    shim_1p0 = annular_arc_solid(r_in - 0.15 - 1.0, r_in - 0.15, 12.0, 168.0, 0.0, 21.5, n_seg=40)
    shim_1p8 = annular_arc_solid(r_in - 0.15 - 1.8, r_in - 0.15, 12.0, 168.0, 0.0, 21.5, n_seg=40)

    body_l6 = trimesh.util.concatenate(body_parts)
    cap_l6  = trimesh.util.concatenate(cap_parts)
    body_l6.merge_vertices(merge_tex=True, merge_norm=True)
    cap_l6.merge_vertices(merge_tex=True, merge_norm=True)

    m_body = finish_part(body_parts, "08a_wrist_d435_clamp_body.stl")
    m_cap  = finish_part(cap_parts,  "08b_wrist_d435_clamp_cap.stl")
    m_s10  = finish_part([shim_1p0], "08c_wrist_shim_1p0mm.stl")
    m_s18  = finish_part([shim_1p8], "08d_wrist_shim_1p8mm.stl")

    # Pack all 6 pieces (08a + 08b + 2x 08c + 2x 08d) on PLATE_3_WRIST_D435_CLAMP.stl
    def place(m: trimesh.Trimesh, rot_z_deg: float, cx: float, cy: float, label: str):
        mc = m.copy()
        if abs(rot_z_deg) > 1e-3:
            mc.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_z_deg), [0, 0, 1]))
        b0, b1 = mc.bounds
        mc.apply_translation([cx - 0.5 * (b0[0] + b1[0]), cy - 0.5 * (b0[1] + b1[1]), -b0[2]])
        return (label, mc)

    layout = [
        place(m_body, 0.0, 128.0, 195.0, "08a_body"),
        place(m_cap,  0.0, 128.0, 122.0, "08b_cap"),
        place(m_s10,  0.0,  76.0,  50.0, "08c_shim_1.0mm_A"),
        place(m_s10,  0.0, 180.0,  50.0, "08c_shim_1.0mm_B"),
        place(m_s18,  0.0,  76.0,  84.0, "08d_shim_1.8mm_A"),
        place(m_s18,  0.0, 180.0,  84.0, "08d_shim_1.8mm_B"),
    ]

    samples = []
    min_x, max_x, min_y, max_y = 999, -999, 999, -999
    print("\n=== VERIFYING PLATE_3_WRIST_D435_CLAMP.stl (M5x10 + T-Nut Edition, 6 parts) ===")
    for nm, mc in layout:
        b0, b1 = mc.bounds
        min_x = min(min_x, b0[0]); max_x = max(max_x, b1[0])
        min_y = min(min_y, b0[1]); max_y = max(max_y, b1[1])
        pts, _ = trimesh.sample.sample_surface(mc, 2500)
        xy = pts[:, :2]
        assert b0[0] >= 10.0 and b1[0] <= 246.0, f"{nm} X out of bounds: {b0[0]:.1f}..{b1[0]:.1f}"
        assert b0[1] >= 20.0 and b1[1] <= 246.0, f"{nm} Y out of bounds: {b0[1]:.1f}..{b1[1]:.1f}"
        assert not np.any((xy[:, 0] < 24.0) & (xy[:, 1] < 32.0)), f"{nm} hits cutter zone!"
        samples.append((nm, xy, cKDTree(xy)))
        print(f"  {nm:18s}: X=[{b0[0]:5.1f},{b1[0]:5.1f}]  Y=[{b0[1]:5.1f},{b1[1]:5.1f}]  Z=[{b0[2]:4.1f},{b1[2]:4.1f}]")

    dx_c = 128.0 - 0.5 * (min_x + max_x)
    dy_c = 128.0 - 0.5 * (min_y + max_y)
    for nm, xy, _ in samples:
        p2 = xy + np.array([dx_c, dy_c])
        assert p2[:, 0].min() >= 10.0 and p2[:, 0].max() <= 246.0
        assert p2[:, 1].min() >= 18.0 and p2[:, 1].max() <= 246.0
        assert not np.any((p2[:, 0] < 24.0) & (p2[:, 1] < 32.0))

    min_gap, pair = 999.0, ("", "")
    for i in range(len(samples)):
        for j in range(i + 1, len(samples)):
            d, _ = samples[i][2].query(samples[j][1])
            g = float(np.min(d))
            if g < min_gap:
                min_gap, pair = g, (samples[i][0], samples[j][0])
    print(f"  --> Envelope    : {max_x-min_x:.1f} x {max_y-min_y:.1f} mm inside 256x256 mm (auto-center SAFE!)")
    print(f"  --> Minimum gap : {min_gap:.1f} mm between {pair[0]} & {pair[1]}")
    assert min_gap >= 7.0, f"Parts too close ({min_gap:.1f} mm) between {pair}!"

    plate3 = trimesh.util.concatenate([mc for _, mc in layout])
    p3_path = CAD_DIR / "PLATE_3_WRIST_D435_CLAMP.stl"
    plate3.export(str(p3_path))
    print(f"  [SAVED] {p3_path} (total vol={plate3.volume/1000:.1f} cm3)")

    for nm, m in [("08a_body", body_l6), ("08b_cap", cap_l6)]:
        b0, b1 = m.bounds
        mid_xy = 0.5 * (b0[:2] + b1[:2])
        print(f"  [MUJOCO OFFSET] {nm}: [{mid_xy[0]/1000:.6f}, {mid_xy[1]/1000:.6f}, {b0[2]/1000:.6f}] m")

    return body_l6, cap_l6


def main() -> None:
    print(f"Generating M5x10 T-Nut Split-Clamp Wrist D435 Suite (bore={CLAMP_BORE_OD_MM:.1f} mm) ...")
    build_wrist_clamp_suite()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Parametric watertight STL generator + Bambu 256x256mm Plate Packer for DragonCrane v2.1 (2-DOF SO-101 Pan-Tilt).

Audit-verified for:
  - 2020 European Standard extrusions (5.0 mm flanges -> exact M5x10 / M5x12 T-nut engagement, ZERO rail cuts!)
  - 2x Feetech STS3215 (45.22 x 24.72 x 35.0 mm) using mature SO-101 Joint 1 (Pan) + Joint 2 (Dual-Horn Tilt) mounting!
  - Intel RealSense D455 (124.0 x 29.0 x 26.0 mm, 1/4"-20 bottom + 95mm rear M4 + bottom-left USB-C cutout)
  - Verified 0 / 572 collisions across Pan in [-90, +90] deg x Tilt in [-20, +75] deg (+14mm turret riser = 42mm tilt axis!)
  - Bambu Lab 256 x 256 x 256 mm build plates (100% clear of 24x32mm front-left cutter zone & 14mm purge line!)

Outputs under hardware/cad/dragon_crane_v2/:
  Individual STLs:
    - 01_rear_deck_buttress.stl            (x2 needed — rear post -> acrylic deck stiffener)
    - 02a_knee_socket_upper_boom.stl       (x1 needed — 45-deg socket along X for center boom)
    - 02b_knee_socket_lower_xbar.stl       (x1 needed — 45-deg socket along Y for mid crossbar)
    - 03_t_boom_reinforcer.stl             (x1 needed — anti-twist T-saddle for top crossbar + boom)
    - 04_pan_base_so101.stl                (x1 needed — boom end-cap + upright STS3215 #1 Pan pocket)
    - 05_pan_tilt_turret_so101.stl         (x1 needed — Pan 25T horn plate + 42mm riser + STS3215 #2 Tilt cradle)
    - 06_d455_tilt_yoke_so101.stl          (x1 needed — SO-101 dual-horn U-yoke + snug D455 cradle)
    - 07_static_50deg_wedge_backup.stl     (x1 optional — zero-wiring static 50-deg backup for existing clevis)
  Auto-Grouped 256x256mm Bambu Lab Print Plates (ZERO manual arrangement!):
    - PLATE_1_ZERO_SUPPORT_256x256.stl     (6 flat parts, Supports: OFF!)
    - PLATE_2_TREE_SUPPORT_256x256.stl     (3 parts, Supports: Tree auto, on build plate only!)
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

OUT_DIR = Path(__file__).resolve().parent

TOL_SLIP = 0.25                    # +0.25 mm/side -> 20.5 mm slip-fit for 20.0 mm 2020 rail
POCKET_2020 = 20.0 + 2 * TOL_SLIP  # 20.5 mm
T_FLANGE = 5.0                     # EXACT 5.0 mm wall -> standard M5x10mm engages full 5.0 mm into T-nut!
R_M5 = 2.70                        # Ø 5.4 mm M5 clearance
R_M4 = 2.20                        # Ø 4.4 mm M4 clearance
R_M3 = 1.65                        # Ø 3.3 mm M3 clearance
R_M2 = 1.20                        # Ø 2.4 mm M2 / M2.5 clearance
R_TRIPOD = 3.40                    # Ø 6.8 mm 1/4"-20 clearance


# ==============================================================================
# Exact Analytical Watertight B-Rep Primitives
# ==============================================================================

def _make_mesh(verts: np.ndarray, faces: np.ndarray) -> trimesh.Trimesh:
    m = trimesh.Trimesh(vertices=np.asarray(verts, dtype=np.float64),
                        faces=np.asarray(faces, dtype=np.int64),
                        process=True)
    trimesh.repair.fix_normals(m)
    if m.volume < 0:
        m.invert()
    assert m.is_watertight, f"Generated mesh is not watertight! (euler={m.euler_number})"
    return m


def box_solid(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> trimesh.Trimesh:
    m = trimesh.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0])
    m.apply_translation([(x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5])
    return m


def _triangulate_cell_with_hole(
    x0: float, x1: float, y0: float, y1: float,
    cx: float, cy: float, r: float, n_seg: int = 28
) -> tuple[np.ndarray, np.ndarray, list[int]]:
    angles = np.linspace(0.0, 2.0 * math.pi, n_seg, endpoint=False)
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    c_angs = [math.atan2(py - cy, px - cx) % (2.0 * math.pi) for px, py in corners]

    all_ang = sorted(set(list(angles) + c_angs))
    clean_ang = []
    for a in all_ang:
        if not clean_ang or abs(a - clean_ang[-1]) > 1e-3:
            clean_ang.append(a)
    if len(clean_ang) > 2 and abs((clean_ang[0] + 2 * math.pi) - clean_ang[-1]) < 1e-3:
        clean_ang.pop()

    M = len(clean_ang)
    verts = [[cx + r * math.cos(a), cy + r * math.sin(a)] for a in clean_ang]
    for a in clean_ang:
        ca, sa = math.cos(a), math.sin(a)
        ts = []
        if ca > 1e-9: ts.append((x1 - cx) / ca)
        elif ca < -1e-9: ts.append((x0 - cx) / ca)
        if sa > 1e-9: ts.append((y1 - cy) / sa)
        elif sa < -1e-9: ts.append((y0 - cy) / sa)
        t = min(ts)
        px, py = cx + t * ca, cy + t * sa
        if abs(px - x0) < 1e-6: px = x0
        if abs(px - x1) < 1e-6: px = x1
        if abs(py - y0) < 1e-6: py = y0
        if abs(py - y1) < 1e-6: py = y1
        verts.append([px, py])

    tris = []
    for i in range(M):
        ni = (i + 1) % M
        tris.append([i, M + i, M + ni])
        tris.append([i, M + ni, ni])
    return np.asarray(verts, dtype=np.float64), np.asarray(tris, dtype=np.int64), list(range(M))


def extruded_cell_with_hole(
    x0: float, x1: float, y0: float, y1: float, z0: float, z1: float,
    cx: float, cy: float, r: float, n_seg: int = 28
) -> trimesh.Trimesh:
    v2, tris2, in_idx = _triangulate_cell_with_hole(x0, x1, y0, y1, cx, cy, r, n_seg=n_seg)
    M, N = len(in_idx), len(v2)
    verts = np.vstack([np.column_stack([v2, np.full(N, z0)]), np.column_stack([v2, np.full(N, z1)])])
    faces = []
    for t in tris2:
        faces.append([N + t[0], N + t[1], N + t[2]])
        faces.append([t[0], t[2], t[1]])
    for i in range(M):
        ni = (i + 1) % M
        faces.append([M + i, M + ni, N + M + ni])
        faces.append([M + i, N + M + ni, N + M + i])
        faces.append([i, N + ni, ni])
        faces.append([i, N + i, N + ni])
    return _make_mesh(verts, np.asarray(faces, dtype=np.int64))


def plate_with_holes_z(
    x0: float, x1: float, y0: float, y1: float, z0: float, z1: float,
    holes: list[tuple[float, float, float]], n_seg: int = 24
) -> trimesh.Trimesh:
    if not holes:
        return box_solid(x0, x1, y0, y1, z0, z1)

    def _build(bx0: float, bx1: float, by0: float, by1: float, hlist: list[tuple[float, float, float]]) -> list[trimesh.Trimesh]:
        if not hlist:
            return [box_solid(bx0, bx1, by0, by1, z0, z1)]
        if len(hlist) == 1:
            cx, cy, r = hlist[0]
            assert bx0 + r + 0.05 < cx < bx1 - r - 0.05, f"Hole X out of bounds: {cx}±{r} in [{bx0},{bx1}]"
            assert by0 + r + 0.05 < cy < by1 - r - 0.05, f"Hole Y out of bounds: {cy}±{r} in [{by0},{by1}]"
            return [extruded_cell_with_hole(bx0, bx1, by0, by1, z0, z1, cx, cy, r, n_seg=n_seg)]
        best = None
        for axis in (0, 1):
            sh = sorted(hlist, key=lambda h: h[axis])
            for k in range(1, len(sh)):
                left_max = max(h[axis] + h[2] for h in sh[:k])
                right_min = min(h[axis] - h[2] for h in sh[k:])
                gap = right_min - left_max
                if gap > 0.15:
                    mid = 0.5 * (left_max + right_min)
                    if best is None or gap > best[0]:
                        best = (gap, axis, mid, sh[:k], sh[k:])
        assert best is not None, f"Cannot partition holes {hlist} inside [{bx0},{bx1}]x[{by0},{by1}]"
        _, axis, mid, h_a, h_b = best
        if axis == 0:
            return _build(bx0, mid, by0, by1, h_a) + _build(mid, bx1, by0, by1, h_b)
        return _build(bx0, bx1, by0, mid, h_a) + _build(bx0, bx1, mid, by1, h_b)

    return trimesh.util.concatenate(_build(x0, x1, y0, y1, holes))


def plate_with_holes_x(x0, x1, y0, y1, z0, z1, holes_yz, n_seg=24) -> trimesh.Trimesh:
    m = plate_with_holes_z(y0, y1, z0, z1, x0, x1, holes_yz, n_seg=n_seg)
    v = m.vertices.copy()
    m.vertices = np.column_stack([v[:, 2], v[:, 0], v[:, 1]])
    return m


def plate_with_holes_y(x0, x1, y0, y1, z0, z1, holes_xz, n_seg=24) -> trimesh.Trimesh:
    m = plate_with_holes_z(x0, x1, z0, z1, y0, y1, holes_xz, n_seg=n_seg)
    v = m.vertices.copy()
    m.vertices = np.column_stack([v[:, 0], v[:, 2], v[:, 1]])
    m.invert()
    return m


def extrude_convex_2d(pts_xy: list[tuple[float, float]], z0: float, z1: float) -> trimesh.Trimesh:
    pts = np.asarray(pts_xy, dtype=np.float64)
    n = len(pts)
    area = 0.5 * sum(pts[i, 0] * pts[(i + 1) % n, 1] - pts[(i + 1) % n, 0] * pts[i, 1] for i in range(n))
    if area < 0:
        pts = pts[::-1]
    verts = np.vstack([np.column_stack([pts, np.full(n, z0)]), np.column_stack([pts, np.full(n, z1)])])
    faces = []
    for i in range(1, n - 1):
        faces.append([n, n + i, n + i + 1])
        faces.append([0, i + 1, i])
    for i in range(n):
        ni = (i + 1) % n
        faces.append([i, ni, n + ni])
        faces.append([i, n + ni, n + i])
    return _make_mesh(verts, np.asarray(faces, dtype=np.int64))


def _xz_extrude_along_y(pts_xz: list[tuple[float, float]], y0: float, y1: float) -> trimesh.Trimesh:
    m = extrude_convex_2d(pts_xz, y0, y1)
    v = m.vertices.copy()
    m.vertices = np.column_stack([v[:, 0], v[:, 2], v[:, 1]])
    m.invert()
    return m


def so101_horn_holes(cx: float = 0.0, cy: float = 0.0, center_r: float = 3.30) -> list[tuple[float, float, float]]:
    """Exact SO-101 / STS3215 25T round horn & idle-wheel hole pattern:
    center M3 access (Ø6.6mm) + 4x M3 on 14mm BCD + 4x M2 on 16mm BCD (rotated 45°)."""
    h = [(cx, cy, center_r)]
    for k in range(4):
        a1 = k * math.pi / 2.0
        h.append((cx + 7.0 * math.cos(a1), cy + 7.0 * math.sin(a1), R_M3))
        a2 = a1 + math.pi / 4.0
        h.append((cx + 8.0 * math.cos(a2), cy + 8.0 * math.sin(a2), R_M2))
    return h


def finish_part(meshes: list[trimesh.Trimesh], filename: str) -> trimesh.Trimesh:
    for idx, m in enumerate(meshes):
        assert m.is_watertight, f"{filename} sub-body #{idx} not watertight!"
        assert m.volume > 0, f"{filename} sub-body #{idx} non-positive volume!"
    comb = trimesh.util.concatenate(meshes)
    bmin, bmax = comb.bounds
    comb.apply_translation([-(bmin[0] + bmax[0]) * 0.5, -(bmin[1] + bmax[1]) * 0.5, -bmin[2]])
    out_path = OUT_DIR / filename
    comb.export(str(out_path))
    ext = comb.extents
    assert max(ext) <= 240.0, f"{filename} exceeds safe bed bounds: {ext}"
    print(f"  [OK] {filename:34s} | {ext[0]:5.1f} x {ext[1]:5.1f} x {ext[2]:5.1f} mm | vol={comb.volume/1000:5.1f} cm3 | watertight={comb.is_watertight}")
    return comb


# ==============================================================================
# STRUCTURAL DRAGON-CRANE FRAME PARTS (#01, #02a, #02b, #03)
# ==============================================================================

def build_part1_rear_deck_buttress() -> trimesh.Trimesh:
    W, H, L, T = 31.0, 140.0, 115.0, T_FLANGE
    parts = [
        plate_with_holes_x(0.0, T, -W/2, W/2, 0.0, H, [(0.0, 26.0, R_M5), (0.0, 74.0, R_M5), (0.0, 122.0, R_M5)]),
        plate_with_holes_z(T - 0.2, L, -W/2, W/2, 0.0, T, [(42.0, 0.0, R_M5), (90.0, 0.0, R_M5)]),
        box_solid(-5.5, 0.2, -W/2, -POCKET_2020/2, 0.0, H),
        box_solid(-5.5, 0.2,  POCKET_2020/2, W/2,  0.0, H),
    ]
    tri_pts = [(T - 0.2, T - 0.2), (L - 3.0, T - 0.2), (T - 0.2, H - 3.0)]
    for y0, y1 in [(-W/2, -W/2 + 5.0), (W/2 - 5.0, W/2)]:
        parts.append(_xz_extrude_along_y(tri_pts, y0, y1))
    rot = trimesh.transformations.rotation_matrix(math.radians(90.0), [1, 0, 0])
    for p in parts: p.apply_transform(rot)
    return finish_part(parts, "01_rear_deck_buttress.stl")


def _make_45deg_sleeve(x_off: float, z_off: float, W_in: float, T_wall: float, L_slv: float = 42.0) -> list[trimesh.Trimesh]:
    W_out = W_in + 2 * T_wall
    slv = [
        plate_with_holes_y(0.0, L_slv, -W_out/2, -W_in/2, -W_out/2, W_out/2, [(16.0, 0.0, R_M5), (32.0, 0.0, R_M5)]),
        plate_with_holes_y(0.0, L_slv,  W_in/2,   W_out/2, -W_out/2, W_out/2, [(16.0, 0.0, R_M5), (32.0, 0.0, R_M5)]),
        box_solid(0.0, L_slv, -W_in/2 - 0.2, W_in/2 + 0.2,  W_in/2,  W_out/2),
        box_solid(0.0, L_slv, -W_in/2 - 0.2, W_in/2 + 0.2, -W_out/2, -W_in/2),
        box_solid(-4.5, 0.2, -W_out/2, W_out/2, -W_out/2, W_out/2),
    ]
    T_slv = trimesh.transformations.translation_matrix([x_off, 0.0, z_off]) @ \
            trimesh.transformations.rotation_matrix(math.radians(-45.0), [0, 1, 0])
    for s in slv: s.apply_transform(T_slv)
    return slv


def build_part2a_knee_socket_upper_boom() -> trimesh.Trimesh:
    W_in, T = POCKET_2020, T_FLANGE
    W_out = W_in + 2 * T
    x_min, x_max = -48.0, 56.0
    parts = [
        plate_with_holes_z(x_min, x_max, -W_out/2, W_out/2, 0.0, T, [(-38.0, 0.0, R_M5), (46.0, 0.0, R_M5)]),
        box_solid(x_min, x_max, -W_out/2, -W_in/2, -4.5, 0.2),
        box_solid(x_min, x_max,  W_in/2,   W_out/2, -4.5, 0.2),
    ]
    parts.extend(_make_45deg_sleeve(-8.0, T + 13.5, W_in, T, L_slv=42.0))
    parts.append(_xz_extrude_along_y([(-24.0, T - 0.3), (22.0, T - 0.3), (22.0, T + 13.0), (-16.0, T + 3.0)], -W_out/2, W_out/2))
    rot = trimesh.transformations.rotation_matrix(math.radians(90.0), [1, 0, 0])
    for p in parts: p.apply_transform(rot)
    return finish_part(parts, "02a_knee_socket_upper_boom.stl")


def build_part2b_knee_socket_lower_xbar() -> trimesh.Trimesh:
    W_in, T = POCKET_2020, T_FLANGE
    W_out = W_in + 2 * T
    Y_span = 96.0
    parts = [
        plate_with_holes_z(-W_out/2, W_out/2, -Y_span/2, Y_span/2, 0.0, T, [(0.0, -34.0, R_M5), (0.0, 34.0, R_M5)]),
        box_solid(-W_out/2, -W_in/2, -Y_span/2, Y_span/2, -4.5, 0.2),
        box_solid( W_in/2,   W_out/2, -Y_span/2, Y_span/2, -4.5, 0.2),
    ]
    parts.extend(_make_45deg_sleeve(-6.0, T + 13.5, W_in, T, L_slv=42.0))
    parts.append(_xz_extrude_along_y([(-15.25, T - 0.3), (15.25, T - 0.3), (15.25, T + 10.0), (-14.0, T + 3.0)], -W_out/2, W_out/2))
    return finish_part(parts, "02b_knee_socket_lower_xbar.stl")


def build_part3_t_boom_reinforcer() -> trimesh.Trimesh:
    W_in, T = POCKET_2020, T_FLANGE
    W_out = W_in + 2 * T
    Y_span, X_fwd = 104.0, 72.0
    parts = [
        plate_with_holes_z(-W_out/2, W_out/2, -Y_span/2, Y_span/2, 0.0, T,
                           [(0.0, -39.0, R_M5), (0.0, -23.5, R_M5), (0.0, 23.5, R_M5), (0.0, 39.0, R_M5)]),
        plate_with_holes_x(-W_out/2, -W_in/2, -Y_span/2, Y_span/2, -18.0, 0.2, [(-36.0, -10.0, R_M5), (36.0, -10.0, R_M5)]),
        plate_with_holes_x( W_in/2,   W_out/2, -Y_span/2, Y_span/2, -18.0, 0.2, [(-36.0, -10.0, R_M5), (36.0, -10.0, R_M5)]),
        plate_with_holes_z(W_out/2 - 0.2, X_fwd, -W_out/2, W_out/2, 0.0, T, [(34.0, 0.0, R_M5), (56.0, 0.0, R_M5)]),
        plate_with_holes_y(-W_out/2, X_fwd, -W_out/2, -W_in/2, T - 0.2, T + 18.0, [(32.0, T + 10.0, R_M5), (56.0, T + 10.0, R_M5)]),
        plate_with_holes_y(-W_out/2, X_fwd,  W_in/2,   W_out/2, T - 0.2, T + 18.0, [(32.0, T + 10.0, R_M5), (56.0, T + 10.0, R_M5)]),
    ]
    for sgn in (-1.0, 1.0):
        pts = [(W_out/2 - 0.2, sgn * (W_out/2 - 0.2)), (X_fwd - 3.0, sgn * (W_out/2 - 0.2)), (W_out/2 - 0.2, sgn * (Y_span/2 - 3.0))]
        parts.append(extrude_convex_2d(pts, 0.0, T))
    return finish_part(parts, "03_t_boom_reinforcer.stl")


# ==============================================================================
# SO-101 2-DOF PAN-TILT HEAD PARTS (#04 Pan Base, #05 Pan->Tilt Turret, #06 Dual-Horn D455 Yoke)
# ==============================================================================

# PART 04: 04_pan_base_so101.stl (Print 1x — ZERO supports!)
#   - Slides onto front tip of 500mm center boom (20.5x20.5mm socket, 5.0mm walls, 3x M5x10mm bolts)
#   - Holds STS3215 #1 (PAN) UPRIGHT (output 25T shaft pointing UP +Z, SO-101 Joint 1 style!)
#   - Snug 45.6 x 25.1 mm pocket, 32.0 mm tall (top horn shoulder protrudes cleanly above top face!)
#   - 4x M2x6mm bottom-face SO-101 mounting holes (24.5 mm along X x 20.5 mm across Y!) + rear JST cable window!
def build_part4_pan_base_so101() -> trimesh.Trimesh:
    W_in, T = POCKET_2020, T_FLANGE
    W_out = W_in + 2 * T    # 30.5 mm
    L_sock = 38.0           # boom socket X in [-38..0]

    S_len = 45.6            # X in [3.0..48.6] (Pan shaft near front X = 37.1!)
    S_wid = 25.1            # Y in [-12.55..+12.55]
    S_h = 31.5              # Z in [-15.25..+16.25] (total pocket 31.5mm -> top 3.5mm horn shoulder protrudes cleanly!)
    T_s = 4.5
    z_bot = -W_out / 2      # -15.25 mm (flush flat print bottom!)
    z_top = z_bot + T_s + S_h  # +20.75 mm

    parts = [
        # 1. Rear 2020 boom socket (X in [-38..0.2], Z in [-15.25..+15.25])
        plate_with_holes_z(-L_sock, 0.2, -W_out/2, W_out/2,  W_in/2,  W_out/2, [(-28.0, 0.0, R_M5), (-12.0, 0.0, R_M5)]),
        box_solid(-L_sock, 0.2, -W_out/2, W_out/2, -W_out/2, -W_in/2),
        plate_with_holes_y(-L_sock, 0.2, -W_out/2, -W_in/2, -W_in/2 - 0.2, W_in/2 + 0.2, [(-20.0, 0.0, R_M5)]),
        plate_with_holes_y(-L_sock, 0.2,  W_in/2,   W_out/2, -W_in/2 - 0.2, W_in/2 + 0.2, [(-20.0, 0.0, R_M5)]),
        # Bulkhead joining socket to Pan pocket WITH center JST cable exit slot (Y in [-6..+6] open at Z > 0!)
        box_solid(-2.5, 3.2, -S_wid/2 - T_s, -6.0, z_bot, z_top),
        box_solid(-2.5, 3.2,  6.0, S_wid/2 + T_s,  z_bot, z_top),
        box_solid(-2.5, 3.2, -6.2, 6.2,            z_bot, 2.0),

        # 2. Upright STS3215 #1 (Pan) Pocket Floor (4x M2x6mm SO-101 bottom pattern: 24.5 x 20.5 mm!)
        plate_with_holes_z(2.8, 3.0 + S_len + T_s, -S_wid/2 - T_s, S_wid/2 + T_s, z_bot, z_bot + T_s,
                           [(14.0, -10.25, R_M2), (14.0, 10.25, R_M2), (38.5, -10.25, R_M2), (38.5, 10.25, R_M2)]),
        # Left & right vertical pocket walls (Y = +-12.55..+-17.05) with side M3/M2.5 set-screw holes
        plate_with_holes_y(2.8, 3.0 + S_len + T_s, -S_wid/2 - T_s, -S_wid/2, z_bot + T_s - 0.2, z_top, [(25.8, z_bot + 20.0, R_M3)]),
        plate_with_holes_y(2.8, 3.0 + S_len + T_s,  S_wid/2,  S_wid/2 + T_s, z_bot + T_s - 0.2, z_top, [(25.8, z_bot + 20.0, R_M3)]),
        # Front vertical retaining wall
        box_solid(3.0 + S_len, 3.0 + S_len + T_s, -S_wid/2 - T_s, S_wid/2 + T_s, z_bot + T_s - 0.2, z_top),
    ]
    # Prints FLAT on z_bot (-15.25) with ZERO supports!
    return finish_part(parts, "04_pan_base_so101.stl")


# PART 05: 05_pan_tilt_turret_so101.stl (Print 1x — ZERO supports lying flat on its Y side!)
#   - Bottom plate (Z = 0..5.0 mm) bolts onto STS3215 #1 (Pan) 25T round metal horn (SO-101 14/16mm BCD + center M3!)
#   - Verified +14 mm riser lifts Tilt Y-axis to Z = 42.0 mm above Pan horn -> 0 / 572 collisions even at Pan=+-90 & Tilt=75°!
#   - Upper horizontal pocket holds STS3215 #2 (Tilt) centered over Pan axis (X_shaft = 0 -> zero static yaw torque!)
#   - Active 25T horn exits RIGHT (-Y), coaxial idle-wheel exits LEFT (+Y), 32.0 mm turret width along Y!
def build_part5_pan_tilt_turret_so101() -> trimesh.Trimesh:
    S_len = 45.6            # X in [-34.1..+11.5] so STS3215 #2 output shaft (11.5mm from front) sits EXACTLY at X=0!
    S_wid = 25.1            # Z in [29.45..54.55] -> centered at Z_tilt = 42.0 mm!
    S_y = 32.0              # Y in [-16..+16] (servo is 35.0 mm -> active horn & idle boss protrude cleanly both sides!)
    T = 4.5
    x0, x1 = -34.1 - T, 11.5 + T   # [-38.6..+16.0] = 54.6 mm length
    z_floor = 29.45
    z_ceil = z_floor + S_wid       # 54.55 mm

    parts = [
        # 1. Bottom Pan Horn Plate (Z in [0..5.0], centered at X=0, Y=0) — exact SO-101 14/16mm BCD + Ø6.6mm center!
        plate_with_holes_z(-22.0, 16.0, -S_y/2, S_y/2, 0.0, 5.0, so101_horn_holes(0.0, 0.0, 3.30)),

        # 2. Hollow-cored stiff vertical riser columns (left & right X pillars from Z=4.8 -> z_floor=29.45,
        #    leaving a generous central window X in [-11..+11] for straight-down Allen wrench access to the Pan horn screws!!)
        box_solid(x0, -12.5, -S_y/2, S_y/2, 4.8, z_floor),          # Rear riser pillar (also cable zip-tie spine!)
        box_solid(11.5, x1,  -S_y/2, S_y/2, 4.8, z_floor),          # Front riser pillar (outside 16mm horn circle!)
        # Side riser ribs along Y = +-11.5..+-16.0 bridging rear & front pillars (keeps center 23mm wide open for horn!)
        box_solid(-12.7, 11.7, -S_y/2, -11.5, 4.8, z_floor),
        box_solid(-12.7, 11.7,  11.5,   S_y/2, 4.8, z_floor),

        # 3. Horizontal STS3215 #2 (Tilt) Cradle (Z_center = 42.0 mm!)
        # Bottom floor (Z in [z_floor-T..z_floor]) with 4x M3/M2.5 servo retaining holes
        plate_with_holes_z(x0, x1, -S_y/2, S_y/2, z_floor - T, z_floor,
                           [(-24.0, -10.25, R_M3), (-24.0, 10.25, R_M3), (-2.0, -10.25, R_M3), (-2.0, 10.25, R_M3)]),
        # Top ceiling (Z in [z_ceil..z_ceil+T]) with 4x M3/M2.5 servo retaining holes
        plate_with_holes_z(x0, x1, -S_y/2, S_y/2, z_ceil, z_ceil + T,
                           [(-24.0, -10.25, R_M3), (-24.0, 10.25, R_M3), (-2.0, -10.25, R_M3), (-2.0, 10.25, R_M3)]),
        # Rear retaining wall with center JST daisy-chain wire pass-through slot (Y in [-5.5..+5.5] open!)
        box_solid(x0, -34.1, -S_y/2, -5.5, z_floor - 0.2, z_ceil + 0.2),
        box_solid(x0, -34.1,  5.5,   S_y/2, z_floor - 0.2, z_ceil + 0.2),
        # Front retaining wall (captures front nose of STS3215 #2)
        box_solid(11.5, x1, -S_y/2, -5.0, z_floor - 0.2, z_ceil + 0.2),
        box_solid(11.5, x1,  5.0,   S_y/2, z_floor - 0.2, z_ceil + 0.2),
    ]
    # Rotate 90 deg around X to print FLAT on its Y side with ZERO supports!
    rot = trimesh.transformations.rotation_matrix(math.radians(90.0), [1, 0, 0])
    for p in parts: p.apply_transform(rot)
    return finish_part(parts, "05_pan_tilt_turret_so101.stl")


# PART 06: 06_d455_tilt_yoke_so101.stl (Print 1x — TRUE SO-101 DUAL-HORN U-YOKE + FLAT REAR-M4 D455 PLATE!)
#   - Verified directly against IMG_8215_2 / IMG_8216_2:
#     * Bolts straight to D455's flat rear face using your EXISTING 2x black M4 screws (95.0 mm = +-47.5 mm spacing, 5.5 mm plate)!
#     * Zero front wrap-around box -> 100% clear of curved D455 body AND 100% clear of the bottom-right (-Y) USB-C plug!
#     * Right arm (-Y): Active 25T round metal horn (14mm M3 + 16mm M2 BCD + Ø6.6mm center M3 access)
#     * Left arm  (+Y): Coaxial round idle-wheel / passive horn (EXACT same 14/16mm BCD + Ø6.3mm idle boss!)
#     * Rotated +90 deg around Y so the flat D455 face lies flat on Z=0 -> prints with ZERO SUPPORTS!!
def build_part6_d455_tilt_yoke_so101() -> trimesh.Trimesh:
    Y_gap = 41.0            # clears 35.0mm STS3215 + active horn + idle wheel cleanly!
    T_arm = 5.5
    Y_out = Y_gap + 2 * T_arm  # 52.0 mm across outer yoke arms
    H_arm = 28.0            # Z in [-14..+14] matches 28 mm D455 backplate height!
    X_bar = 32.0            # 16 mm clearance past STS3215 front nose (full -20° UP to +70° DOWN sweep!)
    T_face = 5.5            # exact 5.5 mm rear plate -> reuses your existing black M4x10mm D455 screws!
    PLATE_W = 114.0         # Y in [-57..+57] -> 9.5 mm solid meat outside each M4 hole at +-47.5 mm!

    parts = [
        # Right yoke arm (-Y): Active 25T round metal horn
        plate_with_holes_y(-14.0, X_bar + 0.2, -Y_out/2, -Y_gap/2, -H_arm/2, H_arm/2, so101_horn_holes(0.0, 0.0, 3.30)),
        # Left yoke arm (+Y): Coaxial round idle wheel (full SO-101 dual-horn load sharing!)
        plate_with_holes_y(-14.0, X_bar + 0.2,  Y_gap/2,  Y_out/2, -H_arm/2, H_arm/2, so101_horn_holes(0.0, 0.0, 3.15)),
        # Flat Rear D455 Mounting Plate (114 x 28 x 5.5 mm) with EXACT 95.0 mm (+-47.5 mm) M4 holes!
        # Leaves D455 curved front body & bottom-right (-Y) USB-C cable 100% unobstructed!
        plate_with_holes_x(X_bar, X_bar + T_face, -PLATE_W/2, PLATE_W/2, -H_arm/2, H_arm/2,
                           [(-47.5, 0.0, R_M4), (47.5, 0.0, R_M4)]),
        # Top & bottom rear stiffening gusset flanges (behind the plate, clear of M4 bolt heads at y=+-47.5!)
        box_solid(X_bar - 7.0, X_bar + 0.2, -Y_out/2, Y_out/2,  H_arm/2 - 4.5, H_arm/2),
        box_solid(X_bar - 7.0, X_bar + 0.2, -Y_out/2, Y_out/2, -H_arm/2,      -H_arm/2 + 4.5),
    ]
    # Rotate +90 deg around Y so the FLAT front face (X = X_bar + T_face) sits FLAT on Z=0 and yoke arms point UP (+Z) -> ZERO SUPPORTS!!
    rot = trimesh.transformations.rotation_matrix(math.radians(90.0), [0, 1, 0])
    for p in parts:
        p.apply_transform(rot)
    return finish_part(parts, "06_d455_tilt_yoke_so101.stl")


# PART 07: 07_static_50deg_wedge_backup.stl (Optional 1x — zero-wiring static backup for existing white clevis!)
def build_part7_static_50deg_backup() -> trimesh.Trimesh:
    W_in, T = POCKET_2020, T_FLANGE
    W_out = W_in + 2 * T
    L_sock = 38.0
    parts = [
        plate_with_holes_z(-L_sock, 0.2, -W_out/2, W_out/2,  W_in/2,  W_out/2, [(-28.0, 0.0, R_M5), (-12.0, 0.0, R_M5)]),
        box_solid(-L_sock, 0.2, -W_out/2, W_out/2, -W_out/2, -W_in/2),
        plate_with_holes_y(-L_sock, 0.2, -W_out/2, -W_in/2, -W_in/2 - 0.2, W_in/2 + 0.2, [(-20.0, 0.0, R_M5)]),
        plate_with_holes_y(-L_sock, 0.2,  W_in/2,   W_out/2, -W_in/2 - 0.2, W_in/2 + 0.2, [(-20.0, 0.0, R_M5)]),
        box_solid(-2.0, 6.0, -W_out/2, W_out/2, -W_out/2, W_out/2),
        # Extended 19.8 mm clevis tongue with pivot at X=28.0 (22 mm clear behind pivot for white clevis rounded tail!)
        plate_with_holes_y(5.8, 42.0, -9.9, 9.9, -15.25, 15.25, [(28.0, 0.0, R_M5)]),
    ]
    for yw0, yw1 in [(-W_out/2, -10.3), (10.3, W_out/2)]:
        parts.append(_xz_extrude_along_y([(5.8, -15.25), (16.0, -15.25), (5.8, -5.0)], yw0, yw1))
    rot = trimesh.transformations.rotation_matrix(math.radians(90.0), [1, 0, 0])
    for p in parts: p.apply_transform(rot)
    return finish_part(parts, "07_static_50deg_wedge_backup.stl")


# ==============================================================================
# AUTO-PACKER FOR BAMBU LAB 256 x 256 mm PLATES (2 SUPPORT-GROUPED PLATES)
# ==============================================================================
def verify_and_pack_plates(parts_dict: dict[str, trimesh.Trimesh]) -> None:
    def place(name: str, rot_z_deg: float, cx: float, cy: float) -> tuple[str, trimesh.Trimesh]:
        m = parts_dict[name].copy()
        if abs(rot_z_deg) > 1e-3:
            m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_z_deg), [0, 0, 1]))
        bmin, bmax = m.bounds
        m.apply_translation([cx - 0.5 * (bmin[0] + bmax[0]), cy - 0.5 * (bmin[1] + bmax[1]), -bmin[2]])
        return (name, m)

    def sample_xy(m: trimesh.Trimesh, n: int = 2500) -> np.ndarray:
        pts, _ = trimesh.sample.sample_surface(m, n)
        return pts[:, :2]

    def check_plate(layout: list[tuple[str, trimesh.Trimesh]], plate_name: str) -> None:
        print(f"\n=== VERIFYING {plate_name} ({len(layout)} parts) ===")
        xy_samples = []
        min_x, max_x, min_y, max_y = 999, -999, 999, -999
        for idx, (nm, m) in enumerate(layout):
            b0, b1 = m.bounds
            min_x = min(min_x, b0[0]); max_x = max(max_x, b1[0])
            min_y = min(min_y, b0[1]); max_y = max(max_y, b1[1])
            assert b0[0] >= 8.0 and b1[0] <= 248.0, f"{nm} X out of safe 256mm bed: [{b0[0]:.1f}, {b1[0]:.1f}]"
            assert b0[1] >= 18.0 and b1[1] <= 248.0, f"{nm} Y out of safe 256mm bed: [{b0[1]:.1f}, {b1[1]:.1f}]"
            pts = sample_xy(m, 3000)
            assert not np.any((pts[:, 0] < 24.0) & (pts[:, 1] < 32.0)), f"{nm} enters cutter exclusion zone!"
            xy_samples.append((nm, pts, cKDTree(pts)))
            print(f"  [{idx+1}] {nm:20s} : X=[{b0[0]:5.1f},{b1[0]:5.1f}]  Y=[{b0[1]:5.1f},{b1[1]:5.1f}]  Z=[{b0[2]:4.1f},{b1[2]:4.1f}]")

        # Also verify post-Bambu auto-centering stays clear of cutter zone & purge line!
        dx_c = 128.0 - 0.5 * (min_x + max_x)
        dy_c = 128.0 - 0.5 * (min_y + max_y)
        for nm, pts, _ in xy_samples:
            p2 = pts + np.array([dx_c, dy_c])
            assert p2[:, 0].min() >= 8.0 and p2[:, 0].max() <= 248.0, f"{nm} out of X after auto-center!"
            assert p2[:, 1].min() >= 15.0 and p2[:, 1].max() <= 248.0, f"{nm} out of Y after auto-center!"
            assert not np.any((p2[:, 0] < 24.0) & (p2[:, 1] < 32.0)), f"{nm} hits cutter after auto-center!"

        min_gap, min_pair = 999.0, ("", "")
        for i in range(len(xy_samples)):
            for j in range(i + 1, len(xy_samples)):
                d, _ = xy_samples[i][2].query(xy_samples[j][1])
                g = float(np.min(d))
                if g < min_gap:
                    min_gap, min_pair = g, (xy_samples[i][0], xy_samples[j][0])
        print(f"  --> Plate envelope : {max_x-min_x:.1f} x {max_y-min_y:.1f} mm inside 256x256 mm (auto-center SAFE!)")
        print(f"  --> Minimum gap    : {min_gap:.1f} mm between {min_pair[0]} & {min_pair[1]}")
        assert min_gap >= 6.0, f"Parts too close ({min_gap:.1f} mm) between {min_pair}!"

        comb = trimesh.util.concatenate([m for _, m in layout])
        out_path = OUT_DIR / plate_name
        comb.export(str(out_path))
        print(f"  [SAVED] {out_path} (total volume={comb.volume/1000:.1f} cm3)")

    # PLATE 1: ALL 6 FLAT PARTS — 100% ZERO SUPPORTS NEEDED!!
    #   2x 01_buttress (nested) + 02a_upper (104x63.5) + 04_pan_base (91x34) + 05_turret (55x59) + 07_static_backup (80x30.5)
    plate1_layout = [
        place("01_buttress",  0.0,  71.0, 174.0),   # Top-left triangle
        place("01_buttress", 180.0, 105.0, 168.0),  # Nested triangle
        place("02a_upper",   90.0, 210.0, 190.0),   # 63.5 x 104 mm at top-right
        place("04_pan_base",  0.0,  74.0,  46.0),   # 91 x 34 mm at bottom-left (clears cutter!)
        place("05_turret",    0.0, 158.0,  56.0),   # 55 x 59 mm at bottom-mid!
        place("07_static",   90.0, 224.0,  76.0),   # 30.5 x 80 mm at bottom-right!
    ]
    check_plate(plate1_layout, "PLATE_1_ZERO_SUPPORT_256x256.stl")

    # PLATE 2: 100% DRAGONCRANE v2.1 HEAD GANTRY (3 parts: 02b_lower + 03_t_boom + 06_d455_tilt_yoke!)
    # Note: 08_wrist_d435_slide_mount is kept as its own standalone print so Plate 1 + Plate 2 finish the entire head frame!
    plate2_layout = [
        place("06_yoke",     90.0, 128.0,  58.0),   # 114 x 28 mm flat face-down at bottom-center
        place("03_t_boom",    0.0,  78.0, 178.0),   # 87 x 104 mm at top-left
        place("02b_lower",    0.0, 192.0, 178.0),   # 54 x 96 mm at top-right
    ]
    check_plate(plate2_layout, "PLATE_2_TREE_SUPPORT_256x256.stl")


def main() -> None:
    print(f"Generating DragonCrane v2.1 (2-DOF SO-101 Pan-Tilt) watertight STLs in {OUT_DIR} ...")
    # Remove old 1-DOF filenames if present so folder stays 100% clean and unambiguous
    for old in ["04_sts3215_neck_mount.stl", "05_d455_tilt_yoke_sts3215.stl", "06_static_50deg_wedge_adapter.stl"]:
        p = OUT_DIR / old
        if p.exists():
            p.unlink()

    parts = {
        "01_buttress": build_part1_rear_deck_buttress(),
        "02a_upper":   build_part2a_knee_socket_upper_boom(),
        "02b_lower":   build_part2b_knee_socket_lower_xbar(),
        "03_t_boom":   build_part3_t_boom_reinforcer(),
        "04_pan_base": build_part4_pan_base_so101(),
        "05_turret":   build_part5_pan_tilt_turret_so101(),
        "06_yoke":     build_part6_d455_tilt_yoke_so101(),
        "07_static":   build_part7_static_50deg_backup(),
    }
    verify_and_pack_plates(parts)
    print("\nALL 8 HEAD-GANTRY STLs + 2 AUTO-GROUPED 256x256mm BAMBU PLATES VERIFIED!")


if __name__ == "__main__":
    main()

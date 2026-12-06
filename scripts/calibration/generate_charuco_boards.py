#!/usr/bin/env python3
"""Generate 100%-scale vector PDF ChArUco calibration boards for DragonBot V0.2.

Outputs razor-sharp pure-vector PDFs (exact millimeter coordinates, zero raster
blur, zero external dependencies) matching OpenCV 4.6+ `cv2.aruco.CharucoBoard`
(`legacyPattern=False`, `DICT_4X4_50`):

  - Board A (`charuco_board_A_7x5_30mm.pdf`):
      7x5 squares, 30.0 mm square, 22.0 mm marker (210 x 150 mm, 24 corners, 17 markers)
      Fits both US Letter (landscape) and A4 (landscape).
      Use for: camera intrinsics, Wrist RealSense eye-in-hand, & floor cross-check.

  - Board B (`charuco_board_B_6x4_24mm.pdf`):
      6x4 squares, 24.0 mm square, 17.6 mm marker (144 x 96 mm, 15 corners, 12 markers)
      Includes dashed trim lines for mounting onto rigid foamcore/acrylic.
      Use for: YAM wrist/hand-mounted Head RealSense & Base Logitech eye-to-hand.

  - `boards.json`:
      Machine-readable board definitions consumed by `calibrate_hand_eye.py`.

Usage:
  python3 scripts/calibration/generate_charuco_boards.py
  python3 scripts/calibration/generate_charuco_boards.py --page a4
  python3 scripts/calibration/generate_charuco_boards.py --verify
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path
from typing import Sequence

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT_DIR = REPO_ROOT / "config" / "calibration_boards"

MM_TO_PT = 72.0 / 25.4

# Exact OpenCV `cv2.aruco.DICT_4X4_50` 4x4 interior bit patterns (MSB-first row-major,
# 1 = white bit, 0 = black bit), surrounded by a 1-bit black border -> 6x6 marker grid.
# Verified directly against OpenCV 4.10.0 `cv2.aruco.generateImageMarker`.
DICT_4X4_50_BITS: tuple[int, ...] = (
    0xB532, 0x0F9A, 0x332D, 0x9946, 0x549E, 0x79CD, 0x9E2E, 0xC4F2, 0xFEDA, 0xCF56,
    0xF991, 0x11A7, 0x0EB7, 0x2A0F, 0x24B1, 0x263E, 0x4665, 0x6600, 0x6C5E, 0x76AF,
    0x868B, 0xB02B, 0xCCD5, 0xDD82, 0xFE47, 0x9471, 0xACE4, 0xA554, 0x2123, 0x346F,
    0x4415, 0x57B2, 0x9ECF, 0xF0CB, 0x08AE, 0x0929, 0x1875, 0x04FF, 0x0DF6, 0x1C5A,
    0x1718, 0x2A28, 0x328C, 0x38B2, 0x24E8, 0x2EEB, 0x2D3F, 0x4B64, 0x502E, 0x5013,
)

PAGE_SIZES_MM: dict[str, tuple[float, float]] = {
    "letter": (279.4, 215.9),  # US Letter Landscape (11.0 x 8.5 in)
    "a4": (297.0, 210.0),      # ISO A4 Landscape
}


@dataclass(frozen=True)
class CharucoBoardSpec:
  name: str
  filename_stem: str
  role: str
  squares_x: int
  squares_y: int
  square_length_mm: float
  marker_length_mm: float
  dictionary: str = "DICT_4X4_50"
  legacy_pattern: bool = False
  trim_margin_mm: float = 0.0  # > 0 draws dashed cut box around board

  @property
  def board_width_mm(self) -> float:
    return self.squares_x * self.square_length_mm

  @property
  def board_height_mm(self) -> float:
    return self.squares_y * self.square_length_mm

  @property
  def num_corners(self) -> int:
    return (self.squares_x - 1) * (self.squares_y - 1)

  @property
  def num_markers(self) -> int:
    return sum(
        1
        for r in range(self.squares_y)
        for c in range(self.squares_x)
        if (r + c) % 2 == 1
    )


DEFAULT_BOARDS: tuple[CharucoBoardSpec, ...] = (
    CharucoBoardSpec(
        name="board_A",
        filename_stem="charuco_board_A_7x5_30mm",
        role="Intrinsics, Wrist RealSense eye-in-hand, and floor 3-camera cross-check",
        squares_x=7,
        squares_y=5,
        square_length_mm=30.0,
        marker_length_mm=22.0,
        dictionary="DICT_4X4_50",
        legacy_pattern=False,
        trim_margin_mm=10.0,
    ),
    CharucoBoardSpec(
        name="board_B",
        filename_stem="charuco_board_B_6x4_24mm",
        role="Compact rigid board mounted on YAM wrist/hand for Head RealSense & Base Logitech eye-to-hand",
        squares_x=6,
        squares_y=4,
        square_length_mm=24.0,
        marker_length_mm=17.6,
        dictionary="DICT_4X4_50",
        legacy_pattern=False,
        trim_margin_mm=8.0,
    ),
)


def _pdf_escape(text: str) -> str:
  return text.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")


def _marker_grid_6x6(marker_id: int) -> list[list[int]]:
  """Returns 6x6 grid (row 0 = top) with 1=white, 0=black for DICT_4X4_50."""
  if not (0 <= marker_id < len(DICT_4X4_50_BITS)):
    raise ValueError(f"Marker ID {marker_id} out of range for DICT_4X4_50")
  bits = DICT_4X4_50_BITS[marker_id]
  grid = [[0] * 6 for _ in range(6)]
  for r in range(4):
    for c in range(4):
      bit_idx = 15 - (r * 4 + c)
      grid[r + 1][c + 1] = (bits >> bit_idx) & 1
  return grid


def build_charuco_pdf_bytes(
    spec: CharucoBoardSpec,
    page_size_mm: tuple[float, float] = PAGE_SIZES_MM["letter"],
) -> bytes:
  """Builds a single-page, 100%-scale pure-vector PDF for `spec`."""
  page_w_mm, page_h_mm = page_size_mm
  board_w_mm = spec.board_width_mm
  board_h_mm = spec.board_height_mm

  if board_w_mm + 20.0 > page_w_mm or board_h_mm + 34.0 > page_h_mm:
    raise ValueError(
        f"Board {spec.name} ({board_w_mm:.1f}x{board_h_mm:.1f} mm) does not fit "
        f"on page ({page_w_mm:.1f}x{page_h_mm:.1f} mm) with margins."
    )

  # Center horizontally; shift slightly upward to leave clean room for the 100 mm ruler below.
  x0_mm = 0.5 * (page_w_mm - board_w_mm)
  y0_mm = 0.5 * (page_h_mm - board_h_mm) + 4.0

  ops: list[str] = []

  def rect_fill(x_mm: float, y_mm: float, w_mm: float, h_mm: float) -> None:
    ops.append(
        f"{x_mm * MM_TO_PT:.4f} {y_mm * MM_TO_PT:.4f} "
        f"{w_mm * MM_TO_PT:.4f} {h_mm * MM_TO_PT:.4f} re f"
    )

  def line(x1_mm: float, y1_mm: float, x2_mm: float, y2_mm: float) -> None:
    ops.append(
        f"{x1_mm * MM_TO_PT:.4f} {y1_mm * MM_TO_PT:.4f} m "
        f"{x2_mm * MM_TO_PT:.4f} {y2_mm * MM_TO_PT:.4f} l S"
    )

  def text_at(x_mm: float, y_mm: float, size_pt: float, s: str, bold: bool = False) -> None:
    font = "/F2" if bold else "/F1"
    ops.append(
        f"BT {font} {size_pt:.1f} Tf "
        f"{x_mm * MM_TO_PT:.4f} {y_mm * MM_TO_PT:.4f} Td "
        f"({_pdf_escape(s)}) Tj ET"
    )

  # 1. Pure white page background
  ops.append("1 1 1 rg")
  rect_fill(0.0, 0.0, page_w_mm, page_h_mm)

  # 2. Optional dashed trim box (for cutting foamcore/cardboard backing)
  if spec.trim_margin_mm > 0.0:
    m = spec.trim_margin_mm
    ops.append("0.65 0.65 0.65 RG 0.5 w [3 3] 0 d")
    ops.append(
        f"{(x0_mm - m) * MM_TO_PT:.4f} {(y0_mm - m) * MM_TO_PT:.4f} "
        f"{(board_w_mm + 2 * m) * MM_TO_PT:.4f} {(board_h_mm + 2 * m) * MM_TO_PT:.4f} re S"
    )
    ops.append("[] 0 d")

  # 3. Draw ChArUco squares & ArUco markers (row=0 is TOP of board, matching OpenCV)
  ops.append("0 0 0 rg")
  sq = spec.square_length_mm
  mk = spec.marker_length_mm
  mk_pad = 0.5 * (sq - mk)
  cell_mm = mk / 6.0

  marker_id = 0
  for row in range(spec.squares_y):
    # Top row (row=0) sits at y = y0_mm + (squares_y - 1) * sq in PDF bottom-up coords
    sq_y_mm = y0_mm + (spec.squares_y - 1 - row) * sq
    for col in range(spec.squares_x):
      sq_x_mm = x0_mm + col * sq
      is_white_cell = ((row + col) % 2 == 1) if not spec.legacy_pattern else ((row + col) % 2 == 0)
      if not is_white_cell:
        rect_fill(sq_x_mm, sq_y_mm, sq, sq)
      else:
        grid = _marker_grid_6x6(marker_id)
        marker_id += 1
        # Draw solid black outer marker box first, then punch out white interior bits
        # (prevents sub-pixel hairline seams between adjacent black cells in PDF viewers!)
        mx0 = sq_x_mm + mk_pad
        my0 = sq_y_mm + mk_pad
        ops.append("0 0 0 rg")
        rect_fill(mx0, my0, mk, mk)
        ops.append("1 1 1 rg")
        for gr in range(6):
          cy = my0 + (5 - gr) * cell_mm
          for gc in range(6):
            if grid[gr][gc] == 1:
              cx = mx0 + gc * cell_mm
              rect_fill(cx, cy, cell_mm, cell_mm)
        ops.append("0 0 0 rg")

  # 4. Subtle corner tick marks at board outer boundary (do NOT touch black squares)
  ops.append("0.45 0.45 0.45 RG 0.4 w")
  tick_gap = 2.0
  tick_len = 4.0
  for bx, dx in ((x0_mm, -1.0), (x0_mm + board_w_mm, 1.0)):
    for by, dy in ((y0_mm, -1.0), (y0_mm + board_h_mm, 1.0)):
      line(bx + dx * tick_gap, by, bx + dx * (tick_gap + tick_len), by)
      line(bx, by + dy * tick_gap, bx, by + dy * (tick_gap + tick_len))

  # 5. Header title & print-scale instructions (above board)
  ops.append("0 0 0 rg")
  header_y = y0_mm + board_h_mm + max(spec.trim_margin_mm, 4.0) + 7.5
  if header_y > page_h_mm - 9.0:
    header_y = page_h_mm - 9.0
  text_at(
      x0_mm,
      header_y,
      10.5,
      f"DragonBot V0.2 ChArUco {spec.name.upper()}  |  "
      f"{spec.squares_x}x{spec.squares_y} squares  |  "
      f"square={spec.square_length_mm:.1f} mm  |  marker={spec.marker_length_mm:.1f} mm  |  "
      f"{spec.dictionary}",
      bold=True,
  )
  text_at(
      x0_mm,
      header_y - 4.4,
      8.2,
      f"PRINT AT 100% / ACTUAL SIZE (disable Fit-to-Page). Glue flat on rigid foamcore/acrylic.  "
      f"Role: {spec.role}",
      bold=False,
  )

  # 6. Exact 100.0 mm verification scale bar (below board)
  ruler_y = max(10.0, y0_mm - max(spec.trim_margin_mm, 4.0) - 9.5)
  ruler_x0 = x0_mm
  ruler_len = 100.0
  ops.append("0 0 0 RG 0.7 w")
  line(ruler_x0, ruler_y, ruler_x0 + ruler_len, ruler_y)
  for mm in range(0, 101, 5):
    th = 3.5 if mm % 10 == 0 else 2.0
    line(ruler_x0 + mm, ruler_y, ruler_x0 + mm, ruler_y + th)
  text_at(
      ruler_x0 + ruler_len + 4.0,
      ruler_y + 0.5,
      8.0,
      f"<-- Verify exact 100.0 mm with ruler/caliper (Board outer size: "
      f"{board_w_mm:.1f} x {board_h_mm:.1f} mm)",
      bold=True,
  )
  text_at(ruler_x0 - 1.0, ruler_y - 3.5, 6.5, "0")
  text_at(ruler_x0 + 48.0, ruler_y - 3.5, 6.5, "50")
  text_at(ruler_x0 + 96.5, ruler_y - 3.5, 6.5, "100 mm")

  stream_bytes = ("\n".join(ops) + "\n").encode("ascii")

  # Assemble minimal valid PDF 1.4 document with Helvetica & Helvetica-Bold
  page_w_pt = page_w_mm * MM_TO_PT
  page_h_pt = page_h_mm * MM_TO_PT

  objs: list[bytes] = [
      b"<< /Type /Catalog /Pages 2 0 R >>",
      b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
      (
          f"<< /Type /Page /Parent 2 0 R "
          f"/MediaBox [0 0 {page_w_pt:.4f} {page_h_pt:.4f}] "
          f"/Resources << /Font << /F1 4 0 R /F2 5 0 R >> >> "
          f"/Contents 6 0 R >>"
      ).encode("ascii"),
      b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>",
      b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>",
      (
          f"<< /Length {len(stream_bytes)} >>\nstream\n".encode("ascii")
          + stream_bytes
          + b"endstream"
      ),
  ]

  out = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
  offsets: list[int] = [0]
  for idx, body in enumerate(objs, start=1):
    offsets.append(len(out))
    out.extend(f"{idx} 0 obj\n".encode("ascii"))
    out.extend(body)
    out.extend(b"\nendobj\n")

  xref_pos = len(out)
  out.extend(f"xref\n0 {len(objs) + 1}\n".encode("ascii"))
  out.extend(b"0000000000 65535 f \n")
  for off in offsets[1:]:
    out.extend(f"{off:010d} 00000 n \n".encode("ascii"))
  out.extend(
      (
          f"trailer\n<< /Size {len(objs) + 1} /Root 1 0 R >>\n"
          f"startxref\n{xref_pos}\n%%EOF\n"
      ).encode("ascii")
  )
  return bytes(out)


def verify_against_opencv(boards: Sequence[CharucoBoardSpec]) -> None:
  """Verifies our embedded DICT_4X4_50 & board geometry against OpenCV's CharucoDetector."""
  import cv2
  import numpy as np

  aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

  # 1. Verify every single one of the 50 marker bitmaps matches OpenCV bit-for-bit
  for mid in range(50):
    cv_marker = (cv2.aruco.generateImageMarker(aruco_dict, mid, 6, borderBits=1) > 127).astype(int)
    our_marker = np.array(_marker_grid_6x6(mid), dtype=int)
    if not np.array_equal(cv_marker, our_marker):
      raise AssertionError(f"DICT_4X4_50 mismatch at marker ID {mid}!")

  # 2. Rasterize our exact vector drawing geometry into a numpy image and detect with OpenCV
  for spec in boards:
    px_per_mm = 10  # 254 DPI synthetic rasterization
    pad_px = 60
    bw = int(round(spec.board_width_mm * px_per_mm))
    bh = int(round(spec.board_height_mm * px_per_mm))
    img = np.full((bh + 2 * pad_px, bw + 2 * pad_px), 255, dtype=np.uint8)

    sq_px = spec.square_length_mm * px_per_mm
    mk_px = spec.marker_length_mm * px_per_mm
    pad_mk = 0.5 * (sq_px - mk_px)
    cell_px = mk_px / 6.0

    mid = 0
    for r in range(spec.squares_y):
      y0 = pad_px + r * sq_px
      for c in range(spec.squares_x):
        x0 = pad_px + c * sq_px
        if (r + c) % 2 == 0:
          img[int(round(y0)):int(round(y0 + sq_px)), int(round(x0)):int(round(x0 + sq_px))] = 0
        else:
          grid = _marker_grid_6x6(mid)
          mid += 1
          mx0 = x0 + pad_mk
          my0 = y0 + pad_mk
          for gr in range(6):
            for gc in range(6):
              val = 255 if grid[gr][gc] else 0
              ry0 = int(round(my0 + gr * cell_px))
              ry1 = int(round(my0 + (gr + 1) * cell_px))
              rx0 = int(round(mx0 + gc * cell_px))
              rx1 = int(round(mx0 + (gc + 1) * cell_px))
              img[ry0:ry1, rx0:rx1] = val

    cv_board = cv2.aruco.CharucoBoard(
        (spec.squares_x, spec.squares_y),
        spec.square_length_mm / 1000.0,
        spec.marker_length_mm / 1000.0,
        aruco_dict,
    )
    detector = cv2.aruco.CharucoDetector(cv_board)
    cc, ci, mc, mi = detector.detectBoard(img)
    n_c = 0 if ci is None else len(ci)
    n_m = 0 if mi is None else len(mi)
    assert n_c == spec.num_corners, (
        f"{spec.name}: expected {spec.num_corners} corners, got {n_c}"
    )
    assert n_m == spec.num_markers, (
        f"{spec.name}: expected {spec.num_markers} markers, got {n_m}"
    )
    print(
        f"  [PASS] {spec.name}: OpenCV CharucoDetector detected "
        f"{n_c}/{spec.num_corners} corners and {n_m}/{spec.num_markers} markers (100%)"
    )


def main() -> None:
  parser = argparse.ArgumentParser(description="Generate 100%-scale vector ChArUco PDFs.")
  parser.add_argument(
      "--out-dir",
      type=Path,
      default=DEFAULT_OUT_DIR,
      help=f"Output directory (default: {DEFAULT_OUT_DIR})",
  )
  parser.add_argument(
      "--page",
      choices=sorted(PAGE_SIZES_MM.keys()),
      default="letter",
      help="Paper size in landscape orientation (default: letter)",
  )
  parser.add_argument(
      "--verify",
      action="store_true",
      help="Verify embedded DICT_4X4_50 bitmaps & board layouts with OpenCV CharucoDetector",
  )
  args = parser.parse_args()

  args.out_dir.mkdir(parents=True, exist_ok=True)
  page_mm = PAGE_SIZES_MM[args.page]

  manifest: dict[str, dict] = {}
  for spec in DEFAULT_BOARDS:
    pdf_path = args.out_dir / f"{spec.filename_stem}.pdf"
    pdf_bytes = build_charuco_pdf_bytes(spec, page_size_mm=page_mm)
    pdf_path.write_bytes(pdf_bytes)
    manifest[spec.name] = {
        **asdict(spec),
        "pdf": pdf_path.name,
        "board_width_mm": spec.board_width_mm,
        "board_height_mm": spec.board_height_mm,
        "num_corners": spec.num_corners,
        "num_markers": spec.num_markers,
        "page": args.page,
    }
    print(
        f"[OK] Wrote {pdf_path} "
        f"({spec.squares_x}x{spec.squares_y}, {spec.square_length_mm:.1f}mm sq, "
        f"{spec.board_width_mm:.0f}x{spec.board_height_mm:.0f} mm, "
        f"{spec.num_corners} corners, {spec.num_markers} markers)"
    )

  manifest_path = args.out_dir / "boards.json"
  manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
  print(f"[OK] Wrote {manifest_path}")

  if args.verify:
    print("Verifying bitmaps & ChArUco geometry against OpenCV...")
    verify_against_opencv(DEFAULT_BOARDS)


if __name__ == "__main__":
  main()

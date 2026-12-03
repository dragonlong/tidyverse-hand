"""Headless physics verification & 6-panel storyboard for Dragonbot shoe tidying."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scene_builder import UPPER_TIER_Z, build_shoe_tidy_spec
from shoe_tidy_controller import DragonbotShoeTidyController


def run_verification(render_path: Path | None = None) -> bool:
  spec = build_shoe_tidy_spec()
  model = spec.compile()
  data = mujoco.MjData(model)

  ctrl = DragonbotShoeTidyController(model)
  ctrl.reset_scene(data, auto_start=True)

  print("=== IK Diagnostics ===")
  for k, (pe, re) in ctrl.last_ik_errors.items():
    print(f"  {k:14s}: pos_err={pe*1000:.2f} mm, rot_err={np.rad2deg(re):.2f} deg")

  renderer = mujoco.Renderer(model, height=440, width=600) if render_path else None
  cam = mujoco.MjvCamera()
  cam.lookat[:] = [0.78, 0.08, 0.34]
  cam.distance = 2.05
  cam.azimuth = 132.0
  cam.elevation = -24.0

  panels: list[np.ndarray] = []
  capture_phases = {
      "1. Drive Base to Flipped Shoe",
      "4. Close Aero Hand on Shoe",
      "6. Flip Left Shoe Upright",
      "7. Drive Base to Shoe Shelf",
      "9. Lower Shoe Next to Pair",
      "12. Return Arm Ready & Settle",
  }
  captured: set[str] = set()

  def snap(label: str, cam_override=None) -> None:
    if renderer is None:
      return
    renderer.update_scene(data, camera=cam_override or cam)
    img = Image.fromarray(renderer.render())
    draw = ImageDraw.Draw(img)
    draw.rectangle([6, 6, 18 + len(label) * 7, 28], fill=(0, 0, 0))
    draw.text((12, 10), label, fill=(255, 255, 255))
    panels.append(np.array(img))

  max_z = 0.0
  nan_found = False
  prev_phase = ""
  settle_steps = 0

  for step in range(12000):
    ctrl.step_control(data)
    mujoco.mj_step(model, data)

    if np.any(np.isnan(data.qpos)) or np.any(np.isnan(data.qvel)):
      nan_found = True
      print(f"[FAIL] NaN at step {step}!")
      break

    st = ctrl.measure_status(data)
    max_z = max(max_z, st["z_m"])

    if st["phase"] != prev_phase:
      print(
          f"  t={data.time:5.2f}s | {st['phase']:32s} | "
          f"shoe={np.round(st['shoe_pos'], 3)} | upright={st['upright_cos']:+.2f} | "
          f"xy_err={st['xy_err_m']*100:5.1f}cm | con={st['hand_contacts']}"
      )
      prev_phase = st["phase"]

    if st["phase"] in capture_phases and st["phase"] not in captured:
      seg_idx = ctrl.state.phase_idx
      if seg_idx < len(ctrl.state.segments):
        seg = ctrl.state.segments[seg_idx]
        if ctrl.state.phase_t >= 0.85 * seg.duration:
          snap(f"{st['phase']} (t={data.time:.1f}s)")
          captured.add(st["phase"])

    if st["finished"]:
      settle_steps += 1
      if settle_steps >= 500:  # 1.0 s settle
        break

  final = ctrl.measure_status(data)
  if renderer is not None:
    # Close-up of the shelf showing both matching blue-stripe shoes side by side
    cam_shelf = mujoco.MjvCamera()
    cam_shelf.lookat[:] = [1.38, 0.36, UPPER_TIER_Z + 0.05]
    cam_shelf.distance = 0.85
    cam_shelf.azimuth = 165.0
    cam_shelf.elevation = -22.0
    if len(panels) >= 6:
      panels[-1] = panels[-1]  # keep 6th panel
    # Replace or append shelf close-up? Let's make a clean 2x3 or 3x2 sheet with close-up as panel 6!
    if len(panels) >= 6:
      panels.pop()
    snap(f"Settled Next to Matching Right Shoe (t={data.time:.1f}s)", cam_override=cam_shelf)
    renderer.close()

    cols = 3
    rows = (len(panels) + cols - 1) // cols
    while len(panels) < rows * cols:
      panels.append(np.zeros_like(panels[0]))
    sheet = np.concatenate(
        [np.concatenate(panels[r * cols : (r + 1) * cols], axis=1) for r in range(rows)],
        axis=0,
    )
    render_path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(sheet).save(render_path)
    print(f"Saved storyboard: {render_path}")

  lifted_ok = max_z >= UPPER_TIER_Z + 0.08
  on_shelf_z_ok = abs(final["z_m"] - UPPER_TIER_Z) <= 0.025
  placed_xy_ok = final["xy_err_m"] <= 0.075
  upright_ok = final["upright_cos"] >= 0.88
  aligned_ok = final["heading_cos"] >= 0.75
  released_ok = final["hand_contacts"] == 0
  passed = (
      (not nan_found)
      and lifted_ok
      and on_shelf_z_ok
      and placed_xy_ok
      and upright_ok
      and aligned_ok
      and released_ok
  )

  print("\n=== Full IK Diagnostics ===")
  for k, (pe, re) in ctrl.last_ik_errors.items():
    print(f"  {k:14s}: pos_err={pe*1000:.2f} mm, rot_err={np.rad2deg(re):.2f} deg")

  print("\n=== Measured Post-Settle Verification ===")
  print(f"  Max lift height     : {max_z*100:.1f} cm  (pass >= {(UPPER_TIER_Z+0.08)*100:.1f} cm) -> {'OK' if lifted_ok else 'FAIL'}")
  print(f"  Final shelf Z       : {final['z_m']*100:.2f} cm  (shelf = {UPPER_TIER_Z*100:.1f} cm) -> {'OK' if on_shelf_z_ok else 'FAIL'}")
  print(f"  Final slot XY err   : {final['xy_err_m']*100:.2f} cm  (pass <= 7.5 cm) -> {'OK' if placed_xy_ok else 'FAIL'}")
  print(f"  Pair center dist    : {final['pair_dist_m']*100:.2f} cm  (next to matching right shoe)")
  print(f"  Final upright cos   : {final['upright_cos']:+.3f}   (pass >= 0.88)   -> {'OK' if upright_ok else 'FAIL'}")
  print(f"  Final heading cos   : {final['heading_cos']:+.3f}   (pass >= 0.75)   -> {'OK' if aligned_ok else 'FAIL'}")
  print(f"  Post-release touch  : {final['hand_contacts']}        (pass == 0)      -> {'OK' if released_ok else 'FAIL'}")
  print(f"  OVERALL             : {'PASS' if passed else 'FAIL'}")
  return passed


if __name__ == "__main__":
  parser = argparse.ArgumentParser()
  parser.add_argument("--render", type=Path, default=None)
  args = parser.parse_args()
  ok = run_verification(args.render)
  sys.exit(0 if ok else 1)

"""Headless physics verification & storyboard renderer for Dragonbot pick-and-place."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pick_place_controller import DragonbotPickPlaceController
from scene_builder import OBJ_HALF_H, TABLE_TOP_Z, build_pick_place_spec


def run_verification(render_path: Path | None = None) -> bool:
  spec = build_pick_place_spec()
  model = spec.compile()
  data = mujoco.MjData(model)

  ctrl = DragonbotPickPlaceController(model)
  ctrl.reset_scene(data, auto_start=True)

  print("=== IK Diagnostics ===")
  for k, (pe, re) in ctrl.last_ik_errors.items():
    print(f"  {k:12s}: pos_err={pe*1000:.2f} mm, rot_err={np.rad2deg(re):.2f} deg")

  # Verify palm-down at neutral joint6=0
  d0 = mujoco.MjData(model)
  d0.qpos[3:9] = [0.0, 0.85, 1.25, -0.45, 0.0, 0.0]
  mujoco.mj_forward(model, d0)
  R_palm = d0.body("hand_palm").xmat.reshape(3, 3)
  print(f"Neutral j6=0 palm axes: +X(thumb)={np.round(R_palm[:,0],2)}, +Y(dorsal)={np.round(R_palm[:,1],2)}, +Z(fingers)={np.round(R_palm[:,2],2)}")

  renderer = mujoco.Renderer(model, height=420, width=560) if render_path else None
  cam = mujoco.MjvCamera()
  cam.lookat[:] = [0.42, 0.02, 0.56]
  cam.distance = 1.45
  cam.azimuth = 135.0
  cam.elevation = -22.0

  panels: list[np.ndarray] = []
  capture_phases = {
      "1. Approach Base & Pre-Grasp",
      "3. Close Aero Hand",
      "4. Lift Object",
      "5. Transit to Target Pad",
      "6. Lower to Place",
      "9. Return to Ready & Settle",
  }
  captured: set[str] = set()

  def snap(label: str) -> None:
    if renderer is None:
      return
    renderer.update_scene(data, camera=cam)
    img = Image.fromarray(renderer.render())
    draw = ImageDraw.Draw(img)
    draw.rectangle([6, 6, 18 + len(label) * 7, 28], fill=(0, 0, 0))
    draw.text((12, 10), label, fill=(255, 255, 255))
    panels.append(np.array(img))

  max_lift_z = 0.0
  lifted_contacts = 0
  nan_found = False
  prev_phase = ""

  # Step full trajectory + 1.0 s post-finish settle
  settle_steps = 0
  for step in range(9000):
    ctrl.step_control(data)
    mujoco.mj_step(model, data)

    if np.any(np.isnan(data.qpos)) or np.any(np.isnan(data.qvel)):
      nan_found = True
      print(f"[FAIL] NaN at step {step}!")
      break

    st = ctrl.measure_status(data)
    if st["phase"] != prev_phase:
      print(
          f"  t={data.time:5.2f}s | {st['phase']:30s} | "
          f"obj={np.round(st['obj_pos'], 3)} | z_above={st['z_above_table_m']*100:5.1f} cm | "
          f"xy_err={st['xy_err_m']*100:5.1f} cm | contacts={st['hand_contacts']}"
      )
      prev_phase = st["phase"]

    if "Lift" in st["phase"] or "Transit" in st["phase"]:
      max_lift_z = max(max_lift_z, st["z_above_table_m"])
      lifted_contacts = max(lifted_contacts, st["hand_contacts"])

    # Capture mid/end of key phases
    if st["phase"] in capture_phases and st["phase"] not in captured:
      seg_idx = ctrl.state.phase_idx
      if seg_idx < len(ctrl.state.segments):
        seg = ctrl.state.segments[seg_idx]
        if ctrl.state.phase_t >= 0.85 * seg.duration:
          snap(f"{st['phase']} (t={data.time:.1f}s)")
          captured.add(st["phase"])

    if st["finished"]:
      settle_steps += 1
      if settle_steps >= 500:  # 1.0 s after completion
        break

  final = ctrl.measure_status(data)
  if renderer is not None:
    if len(panels) < 6:
      snap(f"Final Settled (t={data.time:.1f}s)")
    renderer.close()
    if panels:
      cols = 3
      rows = (len(panels) + cols - 1) // cols
      while len(panels) < rows * cols:
        panels.append(np.zeros_like(panels[0]))
      grid_rows = [
          np.concatenate(panels[r * cols : (r + 1) * cols], axis=1)
          for r in range(rows)
      ]
      sheet = np.concatenate(grid_rows, axis=0)
      render_path.parent.mkdir(parents=True, exist_ok=True)
      Image.fromarray(sheet).save(render_path)
      print(f"Saved storyboard: {render_path}")

  # Measured success criteria (after release & settle)
  lifted_ok = (max_lift_z - OBJ_HALF_H) >= 0.08  # lifted >= 8 cm clear of table
  placed_xy_ok = final["xy_err_m"] <= 0.055       # within 5.5 cm of target pad center
  on_table_ok = abs(final["z_above_table_m"] - OBJ_HALF_H) <= 0.015
  upright_ok = final["upright_cos"] >= 0.90
  released_ok = final["hand_contacts"] == 0
  passed = (not nan_found) and lifted_ok and placed_xy_ok and on_table_ok and upright_ok and released_ok

  print("\n=== Measured Post-Settle Verification ===")
  print(f"  Max lift clearance : {(max_lift_z - OBJ_HALF_H)*100:.1f} cm  (pass >= 8.0 cm) -> {'OK' if lifted_ok else 'FAIL'}")
  print(f"  Final XY error     : {final['xy_err_m']*100:.2f} cm  (pass <= 5.5 cm) -> {'OK' if placed_xy_ok else 'FAIL'}")
  print(f"  Final Z on table   : {final['z_above_table_m']*100:.2f} cm  (expected {OBJ_HALF_H*100:.1f} cm) -> {'OK' if on_table_ok else 'FAIL'}")
  print(f"  Final upright cos  : {final['upright_cos']:.3f}    (pass >= 0.90)   -> {'OK' if upright_ok else 'FAIL'}")
  print(f"  Post-release touch : {final['hand_contacts']}        (pass == 0)      -> {'OK' if released_ok else 'FAIL'}")
  print(f"  OVERALL            : {'PASS' if passed else 'FAIL'}")
  return passed


if __name__ == "__main__":
  parser = argparse.ArgumentParser()
  parser.add_argument("--render", type=Path, default=None)
  args = parser.parse_args()
  ok = run_verification(args.render)
  sys.exit(0 if ok else 1)

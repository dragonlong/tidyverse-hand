#!/usr/bin/env python3
"""Zero-Marker Multi-View Aero Hand Tendon/Spring Calibration (Option A: Render-and-Compare).

Uses DragonBot's calibrated 3-camera RGB-D rig (`base_cam`, `head_cam`, `wrist_cam`) and
exact MuJoCo CAD kinematics (`dragonbot_v03.xml` + `right_hand_wrist.xml`) to:
  1. `dry-run` : Validate all 3 stationary arm poses on V0.2+V0.3 CollisionGuards AND
                 verify the XOR-silhouette + depth solver on synthetic perturbed hand poses.
  2. `capture` : Safe collision-guarded stationary multi-view single-finger & coupled-grasp
                 sweep (Base OFF, max_vel <= 0.20 rad/s, mandatory unfold transit, 30 Hz
                 heartbeat, drop-proof open-and-park in `finally:`).
  3. `fit`     : Extract real finger curl `(q_mcp, q_pip=q_dip)` and thumb `(abd, mcp_ip)`
                 via zero-marker background-subtracted XOR-silhouette + D435/D455 depth
                 analysis-by-synthesis, fit MuJoCo tendon/spring & controller remap parameters,
                 save `config/aero_hand_calib.json`, and render BEFORE vs AFTER 3-cam overlays.

Run in the MacBook Studio venv (`$VENV`, has `mujoco`, `numpy`, `scipy`, `PIL`):
  $VENV scripts/calibration/calibrate_aero_hand.py dry-run
  $VENV scripts/calibration/calibrate_aero_hand.py capture --out-dir logs/aero_hand_calib/session_v03
  $VENV scripts/calibration/calibrate_aero_hand.py fit --session-dir logs/aero_hand_calib/session_v03
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import signal
import struct
import sys
import threading
import time
from typing import Any
import urllib.request
import zlib

import mujoco
import numpy as np
from PIL import Image
from scipy import ndimage, optimize

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))

from manipulation.api import (
    HAND_OPEN_SLIDERS,
    clamp_hand_sliders,
    find_hand_actuator_ids,
    sliders_to_hand_q16,
)
from simulation.dragonbot_digital_twin.collision_guard import DragonbotCollisionGuard
from simulation.dragonbot_grasp_bench.hand_physics import (
    HAND_CLOSED_CTRL_MJ,
    HAND_OPEN_CTRL_MJ,
    sliders_to_mj_hand_ctrl,
)

DRAGONBOT_V03_XML = REPO_ROOT / "simulation" / "dragonbot" / "dragonbot_v03.xml"
DRAGONBOT_V02_XML = REPO_ROOT / "simulation" / "dragonbot" / "dragonbot.xml"
UNFOLD_Q = np.array([0.0, 0.80, 0.85, 0.0, 0.0, 0.0], dtype=np.float64)
MAGIC_FRAME = b"DBRG"

# 3 curated stationary viewing poses (all CollisionGuard PASS on V0.2 + V0.3, |J6| <= 0.75 rad):
#   - pose_1_fingers : huge 160 px oblique-side profile in base_cam + 4.4 px/mm closeup in wrist_cam
#   - pose_2_thumb   : thumb-facing 160 px closeup in base_cam + wrist_cam
#   - pose_3_head    : 0.60 m overhead closeup in head_cam (0.264 px calibrated!) + wrist_cam
CALIB_ARM_POSES: dict[str, list[float]] = {
    "pose_1_fingers": [0.02, 2.55, 1.55, -0.35, 0.00, +0.75],
    "pose_2_thumb":   [0.02, 2.55, 1.55, -0.35, 0.00, -0.75],
    "pose_3_head":    [0.00, 1.65, 1.15, +0.85, 0.00, +0.65],
    "pose_4_thumb_profile": [0.02, 2.55, 1.55, -0.35, 0.00, +0.75],
}

# Safe slider sweep schedules per pose: (label, digit_group, [th_abd, th_flx, idx, mid, rng, pnk], cams)
# Strictly obeys thumb_abd in [0.105, 0.74] and thumb_cmc <= 15 deg (via sliders_to_hand_q16).
def build_sweep_plan() -> list[tuple[str, list[dict[str, Any]]]]:
  open_sl = [0.105, 0.0, 0.0, 0.0, 0.0, 0.0]

  def _step(label: str, group: str, sl: list[float], direction: str = "close") -> dict[str, Any]:
    return {"label": label, "group": group, "sliders": sl, "dir": direction}

  p1_steps: list[dict[str, Any]] = [_step("open_ref", "ref", open_sl, "ref")]
  for d_idx, d_name in [(2, "index"), (3, "middle"), (4, "ring"), (5, "pinky")]:
    for lv, d_dir in [(0.25, "close"), (0.45, "close"), (0.65, "close"), (0.85, "close"), (0.50, "open"), (0.00, "open")]:
      sl = list(open_sl)
      sl[d_idx] = lv
      p1_steps.append(_step(f"{d_name}_{d_dir}_{int(lv*100):02d}", d_name, sl, d_dir))
  # Held-out coupled grasps at pose_1
  p1_steps.append(_step("coupled_wrap_50", "coupled", [0.72, 0.45, 0.50, 0.50, 0.50, 0.48], "close"))
  p1_steps.append(_step("coupled_wrap_80", "coupled", [0.72, 0.72, 0.80, 0.80, 0.80, 0.76], "close"))
  p1_steps.append(_step("coupled_pinch_70", "coupled", [0.74, 0.65, 0.70, 0.60, 0.15, 0.10], "close"))
  p1_steps.append(_step("open_end", "ref", open_sl, "open"))

  p2_steps: list[dict[str, Any]] = [_step("open_ref", "ref", open_sl, "ref")]
  for lv, d_dir in [(0.25, "close"), (0.45, "close"), (0.60, "close"), (0.74, "close"), (0.40, "open"), (0.105, "open")]:
    p2_steps.append(_step(f"thumb_abd_{d_dir}_{int(lv*100):02d}", "thumb_abd", [lv, 0.0, 0.0, 0.0, 0.0, 0.0], d_dir))
  # Thumb flex at abducted opposition pose (thumb_abd = 0.72)
  p2_steps.append(_step("thumb_flex_ref_00", "thumb_flex_ref", [0.72, 0.0, 0.0, 0.0, 0.0, 0.0], "ref"))
  for lv, d_dir in [(0.25, "close"), (0.45, "close"), (0.65, "close"), (0.85, "close"), (0.45, "open"), (0.00, "open")]:
    p2_steps.append(_step(f"thumb_flex_{d_dir}_{int(lv*100):02d}", "thumb_flex", [0.72, lv, 0.0, 0.0, 0.0, 0.0], d_dir))
  p2_steps.append(_step("coupled_wrap_65", "coupled", [0.72, 0.60, 0.65, 0.65, 0.65, 0.62], "close"))
  p2_steps.append(_step("open_end", "ref", open_sl, "open"))

  p3_steps: list[dict[str, Any]] = [_step("open_ref", "ref", open_sl, "ref")]
  for d_idx, d_name in [(2, "index"), (3, "middle"), (4, "ring"), (5, "pinky")]:
    for lv in (0.50, 0.85):
      sl = list(open_sl)
      sl[d_idx] = lv
      p3_steps.append(_step(f"{d_name}_close_{int(lv*100):02d}", d_name, sl, "close"))
    p3_steps.append(_step(f"{d_name}_open_00", d_name, list(open_sl), "open"))
  p3_steps.append(_step("thumb_abd_72", "thumb_abd", [0.72, 0.0, 0.0, 0.0, 0.0, 0.0], "close"))
  p3_steps.append(_step("thumb_flex_65", "thumb_flex", [0.72, 0.65, 0.0, 0.0, 0.0, 0.0], "close"))
  p3_steps.append(_step("coupled_wrap_75", "coupled", [0.72, 0.68, 0.75, 0.75, 0.75, 0.72], "close"))
  p3_steps.append(_step("open_end", "ref", open_sl, "open"))

  p4_steps: list[dict[str, Any]] = [
      _step("open_ref", "ref", open_sl, "ref"),
      _step("thumb_flex_ref_00", "thumb_flex_ref", [0.72, 0.0, 0.0, 0.0, 0.0, 0.0], "ref"),
  ]
  for lv, d_dir in [(0.25, "close"), (0.45, "close"), (0.65, "close"), (0.85, "close"), (0.45, "open"), (0.00, "open")]:
    p4_steps.append(_step(f"thumb_flex_{d_dir}_{int(lv*100):02d}", "thumb_flex", [0.72, lv, 0.0, 0.0, 0.0, 0.0], d_dir))
  p4_steps.append(_step("open_end", "ref", open_sl, "open"))

  return [
      ("pose_1_fingers", p1_steps),
      ("pose_2_thumb", p2_steps),
      ("pose_3_head", p3_steps),
      ("pose_4_thumb_profile", p4_steps),
  ]


# ---------------------------------------------------------------------------
# MuJoCo Hand Indexing & Single-Digit Kinematic Helpers
# ---------------------------------------------------------------------------

# MuJoCo qpos[9:25] order in right_hand_wrist.xml (attached with prefix "hand_"):
#   0..2  : index  (mcp, pip, dip)
#   3..5  : middle (mcp, pip, dip)
#   6..8  : ring   (mcp, pip, dip)
#   9..11 : pinky  (mcp, pip, dip)
#   12..15: thumb  (cmc_abd, cmc_flex, mcp, ip)
DIGIT_QPOS_SLICE: dict[str, tuple[int, int]] = {
    "index":  (9, 12),
    "middle": (12, 15),
    "ring":   (15, 18),
    "pinky":  (18, 21),
    "thumb":  (21, 25),
}

DIGIT_BODY_PREFIX: dict[str, str] = {
    "index":  "hand_right_index_",
    "middle": "hand_right_middle_",
    "ring":   "hand_right_ring_",
    "pinky":  "hand_right_pinky_",
    "thumb":  "hand_right_thumb_",
}

DIGIT_TO_PHYS7_IDX: dict[str, int] = {
    "thumb_abd": 0,
    "thumb_cmc": 1,
    "thumb_flex": 2,
    "index": 3,
    "middle": 4,
    "ring": 5,
    "pinky": 6,
}

DIGIT_TO_MJ_ACT_LOCAL: dict[str, int] = {
    "index": 0,
    "middle": 1,
    "ring": 2,
    "pinky": 3,
    "thumb_abd": 4,
    "thumb_cmc": 5,
    "thumb_flex": 6,
}

# Spring tendon names in right_hand_wrist.xml (attached with prefix "hand_")
FINGER_SPRING_NAMES: dict[str, tuple[str, str]] = {
    "index":  ("hand_if_spring1", "hand_if_spring0"),   # (mcp_spring, distal_spring)
    "middle": ("hand_mf_spring1", "hand_mf_spring0"),
    "ring":   ("hand_rf_spring1", "hand_rf_spring0"),
    "pinky":  ("hand_pf_spring1", "hand_pf_spring0"),
}


def get_digit_geom_ids(model: mujoco.MjModel, digit: str) -> set[int]:
  pref = DIGIT_BODY_PREFIX[digit]
  gids: set[int] = set()
  for g in range(model.ngeom):
    bname = model.body(model.geom_bodyid[g]).name or ""
    if bname.startswith(pref) or (digit == "thumb" and bname == "hand_right_t_link"):
      gids.add(g)
  return gids


def get_all_hand_geom_ids(model: mujoco.MjModel) -> set[int]:
  gids: set[int] = set()
  for g in range(model.ngeom):
    bname = model.body(model.geom_bodyid[g]).name or ""
    if bname.startswith("hand_"):
      gids.add(g)
  return gids


def simulate_hand_equilibrium(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    yam_q: np.ndarray,
    hand_ctrl_mj: np.ndarray,
    hand_act_ids: np.ndarray,
    n_steps: int = 260,
) -> np.ndarray:
  """Steps MuJoCo hand tendons/springs to static equilibrium with arm frozen at `yam_q`."""
  mujoco.mj_resetData(model, data)
  data.qpos[3:9] = yam_q
  data.ctrl[3:9] = yam_q
  data.ctrl[hand_act_ids] = hand_ctrl_mj
  # Warm-start thumb_abd near target to avoid slow settling
  data.qpos[21] = float(np.clip(hand_ctrl_mj[4], 0.0, 1.7453))
  for _ in range(n_steps):
    data.qpos[0:3] = 0.0
    data.qvel[0:3] = 0.0
    data.qpos[3:9] = yam_q
    data.qvel[3:9] = 0.0
    if model.nq >= 27:
      data.qpos[25:27] = 0.0
      data.qvel[25:27] = 0.0
    mujoco.mj_step(model, data)
  return data.qpos[9:25].copy()


# ---------------------------------------------------------------------------
# DBRG Raw Lossless Fetcher & 30 Hz Safe Bridge Heartbeat
# ---------------------------------------------------------------------------


def fetch_raw_rgbd(
    cam: str,
    host: str = "127.0.0.1",
    port: int = 18775,
    include_depth: bool = True,
    timeout: float = 8.0,
) -> tuple[bytes, np.ndarray | None, dict[str, Any]]:
  d_flag = 1 if include_depth else 0
  url = f"http://{host}:{port}/api/frame/{cam}?depth={d_flag}&scale=1.0&rgb_format=png&depth_mode=exact16"
  with urllib.request.urlopen(url, timeout=timeout) as resp:
    buf = resp.read()
  if buf[:4] != MAGIC_FRAME:
    raise ValueError(f"Bad DBRG magic for {cam}: {buf[:4]!r}")
  hdr_len = struct.unpack(">I", buf[4:8])[0]
  hdr_start = 8
  hdr_end = hdr_start + hdr_len
  hdr = json.loads(buf[hdr_start:hdr_end].decode("utf-8"))
  rgb_len = int(hdr["rgb_bytes"])
  depth_len = int(hdr.get("depth_bytes", 0))
  png_bytes = buf[hdr_end : hdr_end + rgb_len]
  depth_u16 = None
  if include_depth and hdr.get("has_depth") and depth_len > 0:
    raw_d = zlib.decompress(buf[hdr_end + rgb_len : hdr_end + rgb_len + depth_len])
    w, h = int(hdr["width"]), int(hdr["height"])
    depth_u16 = np.frombuffer(raw_d, dtype="<u2").reshape((h, w)).copy()
  return png_bytes, depth_u16, hdr


class SafeHandBridgeHeartbeat:
  """Continuous 30 Hz YAM + Aero Hand heartbeat (never drops bridge during PNG fetches)."""

  def __init__(self, bridge: Any, q_init: list[float], hand_q16_init: list[float]) -> None:
    self._bridge = bridge
    self._lock = threading.Lock()
    self._q = list(q_init[:6])
    self._hq = list(hand_q16_init[:16])
    self._active = False
    self._stop = threading.Event()
    self._thread = threading.Thread(target=self._run, daemon=True)
    self._thread.start()

  def set_target(self, q: list[float] | None = None, hand_q16: list[float] | None = None, active: bool = True) -> None:
    with self._lock:
      if q is not None:
        self._q = [float(x) for x in q[:6]]
      if hand_q16 is not None:
        self._hq = [float(x) for x in hand_q16[:16]]
      self._active = active

  def pause(self) -> None:
    with self._lock:
      self._active = False

  def stop(self) -> None:
    self._stop.set()
    self._thread.join(timeout=1.0)

  def _run(self) -> None:
    while not self._stop.is_set():
      with self._lock:
        active = self._active
        q = list(self._q)
        hq = list(self._hq)
      if active:
        self._bridge.send_cmd(q, hq)
      time.sleep(0.033)


# ---------------------------------------------------------------------------
# Option A Core: Multi-View XOR-Silhouette + Depth Render-and-Compare Solver
# ---------------------------------------------------------------------------


class MultiViewHandMatcher:
  """Zero-marker MuJoCo Render-and-Compare matcher over (base_cam, head_cam, wrist_cam)."""

  def __init__(self, xml_path: Path, scale: float = 0.5) -> None:
    self.xml_path = Path(xml_path)
    self.model = mujoco.MjModel.from_xml_path(str(xml_path))
    self.data = mujoco.MjData(self.model)
    self.scale = float(scale)
    self.w = int(round(640 * self.scale))
    self.h = int(round(480 * self.scale))
    self.renderer = mujoco.Renderer(self.model, height=self.h, width=self.w)
    self.digit_gids = {d: get_digit_geom_ids(self.model, d) for d in DIGIT_BODY_PREFIX}
    self.hand_gids = get_all_hand_geom_ids(self.model)

  def close(self) -> None:
    self.renderer.close()

  def render_digit_mask_and_depth(
      self,
      yam_q: np.ndarray,
      hand_q16_mj: np.ndarray,
      cam_name: str,
      digit: str | None = None,
      need_depth: bool = False,
  ) -> tuple[np.ndarray, np.ndarray | None]:
    self.data.qpos[:] = 0.0
    self.data.qpos[3:9] = yam_q
    self.data.qpos[9:25] = hand_q16_mj
    mujoco.mj_forward(self.model, self.data)

    self.renderer.enable_segmentation_rendering()
    self.renderer.update_scene(self.data, camera=cam_name)
    seg = self.renderer.render()
    self.renderer.disable_segmentation_rendering()

    gids = self.hand_gids if digit is None else self.digit_gids[digit]
    geom_ids = seg[:, :, 0]
    mask = np.isin(geom_ids, list(gids))

    depth = None
    if need_depth:
      self.renderer.enable_depth_rendering()
      self.renderer.update_scene(self.data, camera=cam_name)
      depth = self.renderer.render().copy()
      self.renderer.disable_depth_rendering()
    return mask, depth

  def compute_digit_roi(
      self,
      yam_q: np.ndarray,
      cam_name: str,
      digit: str,
      base_hand_q16_mj: np.ndarray,
      pad_px: int = 18,
  ) -> np.ndarray:
    """Computes union bounding mask of all physically reachable positions of `digit` in `cam_name`."""
    union = np.zeros((self.h, self.w), dtype=bool)
    if digit == "thumb":
      samples = [
          (a, 0.25 * f, f)
          for a in (0.18, 0.75, 1.30)
          for f in (0.0, 0.65, 1.22)
      ]
      for a, cmc, f in samples:
        hq = base_hand_q16_mj.copy()
        hq[12] = a
        hq[13] = cmc
        hq[14] = f
        hq[15] = f
        m, _ = self.render_digit_mask_and_depth(yam_q, hq, cam_name, digit="thumb")
        union |= m
    else:
      s0, s1 = DIGIT_QPOS_SLICE[digit]
      for mcp in (0.0, 0.55, 1.10, 1.55):
        for pip in (0.0, 0.55, 1.10, 1.55):
          hq = base_hand_q16_mj.copy()
          hq[s0 - 9] = mcp
          hq[s0 - 9 + 1] = pip
          hq[s0 - 9 + 2] = pip
          m, _ = self.render_digit_mask_and_depth(yam_q, hq, cam_name, digit=digit)
          union |= m
    if not np.any(union):
      return union
    return ndimage.binary_dilation(union, iterations=max(2, int(round(pad_px * self.scale))))

  def extract_real_xor_mask(
      self,
      rgb_cur: np.ndarray,
      rgb_ref: np.ndarray,
      roi: np.ndarray,
      depth_cur: np.ndarray | None = None,
      depth_ref: np.ndarray | None = None,
      rgb_thresh: float = 24.0,
  ) -> tuple[np.ndarray, np.ndarray]:
    """Extracts background-subtracted moving-digit XOR mask + distance transform inside `roi`."""
    # Downsample to renderer resolution
    if rgb_cur.shape[0] != self.h or rgb_cur.shape[1] != self.w:
      c_img = np.asarray(Image.fromarray(rgb_cur).resize((self.w, self.h), Image.BILINEAR), dtype=np.float32)
      r_img = np.asarray(Image.fromarray(rgb_ref).resize((self.w, self.h), Image.BILINEAR), dtype=np.float32)
    else:
      c_img = rgb_cur.astype(np.float32)
      r_img = rgb_ref.astype(np.float32)

    # Combine perceptual RGB diff + Sobel edge diff (robust to soft floor shadows!)
    diff_rgb = np.linalg.norm(c_img - r_img, axis=2)
    lum_c = 0.299 * c_img[:, :, 0] + 0.587 * c_img[:, :, 1] + 0.114 * c_img[:, :, 2]
    lum_r = 0.299 * r_img[:, :, 0] + 0.587 * r_img[:, :, 1] + 0.114 * r_img[:, :, 2]
    # Illumination-normalized local gradient difference
    gx_c = np.abs(np.diff(lum_c, axis=1, prepend=lum_c[:, :1]))
    gy_c = np.abs(np.diff(lum_c, axis=0, prepend=lum_c[:1, :]))
    gx_r = np.abs(np.diff(lum_r, axis=1, prepend=lum_r[:, :1]))
    gy_r = np.abs(np.diff(lum_r, axis=0, prepend=lum_r[:1, :]))
    edge_diff = np.abs((gx_c + gy_c) - (gx_r + gy_r))

    # Adaptive threshold: stronger of fixed floor or 22% of 98th percentile inside ROI
    if np.any(roi):
      p98 = float(np.percentile(diff_rgb[roi], 98))
      thr = max(rgb_thresh, 0.22 * p98)
    else:
      thr = rgb_thresh
    xor_mask = roi & ((diff_rgb > thr) | ((diff_rgb > 0.60 * thr) & (edge_diff > 14.0)))

    # Fuse metric depth change ONLY when fingers are beyond D435 minZ (> 0.24 m)
    if depth_cur is not None and depth_ref is not None:
      dc = np.asarray(Image.fromarray(depth_cur.astype(np.float32)).resize((self.w, self.h), Image.NEAREST))
      dr = np.asarray(Image.fromarray(depth_ref.astype(np.float32)).resize((self.w, self.h), Image.NEAREST))
      valid_both = (dc > 0.24) & (dr > 0.24) & (dc < 2.0) & (dr < 2.0)
      depth_changed = valid_both & (np.abs(dc - dr) > 0.015)
      xor_mask = (xor_mask & (~valid_both | depth_changed)) | (roi & depth_changed & (diff_rgb > 0.5 * thr))

    # Clean speckles & fill small holes
    xor_mask = ndimage.binary_opening(xor_mask, iterations=1)
    xor_mask = ndimage.binary_closing(xor_mask, iterations=2)
    return xor_mask, diff_rgb

  def estimate_open_ref_shift(
      self,
      yam_q: np.ndarray,
      hq_open: np.ndarray,
      cam_name: str,
      real_rgb_open: np.ndarray,
  ) -> tuple[int, int]:
    """Finds rigid 2D (dx, dy) at renderer scale aligning MuJoCo open hand onto real open_ref."""
    max_dx = 18
    max_dy = 8 if cam_name == "wrist_cam" else 18
    r_ds = np.asarray(Image.fromarray(real_rgb_open).resize((self.w, self.h), Image.BILINEAR), dtype=np.float32)
    lum_r = 0.299 * r_ds[:, :, 0] + 0.587 * r_ds[:, :, 1] + 0.114 * r_ds[:, :, 2]
    er = np.hypot(ndimage.sobel(lum_r, axis=1), ndimage.sobel(lum_r, axis=0))
    er = (er - er.mean()) / (er.std() + 1e-6)

    self.data.qpos[:] = 0.0
    self.data.qpos[3:9] = yam_q
    self.data.qpos[9:25] = hq_open
    mujoco.mj_forward(self.model, self.data)
    self.renderer.update_scene(self.data, camera=cam_name)
    sim = self.renderer.render().astype(np.float32)
    m_hand, _ = self.render_digit_mask_and_depth(yam_q, hq_open, cam_name, digit=None)
    lum_s = 0.299 * sim[:, :, 0] + 0.587 * sim[:, :, 1] + 0.114 * sim[:, :, 2]
    es = np.hypot(ndimage.sobel(lum_s, axis=1), ndimage.sobel(lum_s, axis=0)) * ndimage.binary_dilation(m_hand, iterations=3)
    ys, xs = np.where(es > 15.0)
    if len(ys) < 30:
      return 0, 0
    y0, y1 = max(max_dy, int(ys.min()) - 2), min(self.h - max_dy, int(ys.max()) + 3)
    x0, x1 = max(max_dx, int(xs.min()) - 2), min(self.w - max_dx, int(xs.max()) + 3)
    if y1 <= y0 + 8 or x1 <= x0 + 8:
      return 0, 0
    tpl = es[y0:y1, x0:x1]
    tpl = (tpl - tpl.mean()) / (tpl.std() + 1e-6)
    best_sc, best_d = -1e9, (0, 0)
    for dy in range(-max_dy, max_dy + 1):
      for dx in range(-max_dx, max_dx + 1):
        patch = er[y0 + dy : y1 + dy, x0 + dx : x1 + dx]
        if patch.shape != tpl.shape:
          continue
        sc = float(np.mean(patch * tpl))
        if sc > best_sc:
          best_sc, best_d = sc, (dx, dy)
    return best_d

  def fit_single_finger_pose(
      self,
      yam_q: np.ndarray,
      digit: str,
      base_hand_q16_mj: np.ndarray,
      view_data: dict[str, dict[str, Any]],
  ) -> dict[str, Any]:
    """Coarse-to-fine 2-DOF (mcp, pip=dip) fit maximizing multi-view XOR-silhouette IoU + depth."""
    s0, _ = DIGIT_QPOS_SLICE[digit]
    j_mcp_idx = s0 - 9
    j_pip_idx = j_mcp_idx + 1
    j_dip_idx = j_mcp_idx + 2

    # Pre-render reference masks at base_hand_q16_mj
    ref_masks = {}
    for cname in view_data:
      m_ref, _ = self.render_digit_mask_and_depth(yam_q, base_hand_q16_mj, cname, digit=digit)
      ref_masks[cname] = m_ref

    def score_pose(mcp: float, pip: float) -> tuple[float, float, float]:
      hq = base_hand_q16_mj.copy()
      hq[j_mcp_idx] = mcp
      hq[j_pip_idx] = pip
      hq[j_dip_idx] = pip

      total_loss = 0.0
      total_w = 0.0
      iou_list = []
      dep_errs_mm = []
      for cname, vd in view_data.items():
        real_xor = vd["xor_mask"]
        if int(real_xor.sum()) < 25:
          continue
        need_d = vd.get("depth_cur") is not None
        m_cur, d_sim = self.render_digit_mask_and_depth(yam_q, hq, cname, digit=digit, need_depth=need_d)
        sim_xor = m_cur ^ ref_masks[cname]
        inter = int(np.sum(sim_xor & real_xor))
        union = int(np.sum(sim_xor | real_xor))
        iou = float(inter) / float(max(union, 1))
        # Chamfer boundary term (smooth gradient even when IoU is small)
        dt_real = vd["dist_real"]
        ch_loss = float(np.mean(dt_real[sim_xor])) / 25.0 if np.any(sim_xor) else 2.0
        w_cam = float(vd.get("weight", 1.0))
        view_loss = (1.0 - iou) + 0.35 * min(ch_loss, 2.0)

        if need_d and d_sim is not None and np.any(m_cur):
          d_real = vd["depth_cur_ds"]
          # Only use depth when finger is beyond stereo minZ (>= 0.25 m) and real depth is near sim
          valid_d = m_cur & (d_real > 0.25) & (d_real < 1.8) & (d_sim > 0.25) & (d_sim < 1.8)
          if int(valid_d.sum()) >= 20:
            err_m = float(np.median(np.abs(d_real[valid_d] - d_sim[valid_d])))
            dep_errs_mm.append(err_m * 1000.0)
            view_loss += min(err_m / 0.03, 1.0) * 0.30

        total_loss += w_cam * view_loss
        total_w += w_cam
        iou_list.append(iou)
      if total_w <= 0.0:
        return 9.9, 0.0, 999.0
      return total_loss / total_w, float(np.mean(iou_list)), (float(np.mean(dep_errs_mm)) if dep_errs_mm else -1.0)

    # Stage 1: Coarse global grid search (7 x 7 = 49 evals -> zero local minima!)
    best_val = 1e9
    best_mp = (0.0, 0.0)
    grid_vals = np.linspace(0.0, 1.50, 7)
    for mcp in grid_vals:
      for pip in grid_vals:
        loss, _, _ = score_pose(float(mcp), float(pip))
        if loss < best_val:
          best_val = loss
          best_mp = (float(mcp), float(pip))

    # Stage 2: Fine grid around best coarse cell (step ~0.05 rad = 2.8 deg)
    bm, bp = best_mp
    for mcp in np.linspace(max(0.0, bm - 0.25), min(1.57, bm + 0.25), 9):
      for pip in np.linspace(max(0.0, bp - 0.25), min(1.57, bp + 0.25), 9):
        loss, _, _ = score_pose(float(mcp), float(pip))
        if loss < best_val:
          best_val = loss
          best_mp = (float(mcp), float(pip))

    # Stage 3: Nelder-Mead local polish
    res = optimize.minimize(
        lambda x: score_pose(float(np.clip(x[0], 0.0, 1.57)), float(np.clip(x[1], 0.0, 1.57)))[0],
        x0=np.array(best_mp, dtype=np.float64),
        method="Nelder-Mead",
        options={"xatol": 0.015, "fatol": 0.002, "maxiter": 40},
    )
    mcp_opt = float(np.clip(res.x[0], 0.0, 1.57))
    pip_opt = float(np.clip(res.x[1], 0.0, 1.57))
    loss_f, iou_f, dep_mm = score_pose(mcp_opt, pip_opt)
    return {
        "mcp_rad": round(mcp_opt, 4),
        "pip_rad": round(pip_opt, 4),
        "mcp_deg": round(math.degrees(mcp_opt), 2),
        "pip_deg": round(math.degrees(pip_opt), 2),
        "xor_iou": round(iou_f, 4),
        "loss": round(loss_f, 4),
        "depth_err_mm": round(dep_mm, 2),
    }

  def fit_thumb_pose(
      self,
      yam_q: np.ndarray,
      mode: str,  # "thumb_abd" or "thumb_flex"
      base_hand_q16_mj: np.ndarray,
      view_data: dict[str, dict[str, Any]],
      fixed_abd_rad: float | None = None,
  ) -> dict[str, Any]:
    """Fits thumb abduction (1-DOF) or thumb flexion (2-DOF: cmc_flex, mcp=ip)."""
    ref_masks = {
        cname: self.render_digit_mask_and_depth(yam_q, base_hand_q16_mj, cname, digit="thumb")[0]
        for cname in view_data
    }

    def score_thumb(abd: float, cmc: float, flx: float) -> tuple[float, float, float]:
      hq = base_hand_q16_mj.copy()
      hq[12] = abd
      hq[13] = cmc
      hq[14] = flx
      hq[15] = flx
      total_loss, total_w = 0.0, 0.0
      ious, deps = [], []
      for cname, vd in view_data.items():
        real_xor = vd["xor_mask"]
        if int(real_xor.sum()) < 25:
          continue
        need_d = vd.get("depth_cur") is not None
        m_cur, d_sim = self.render_digit_mask_and_depth(yam_q, hq, cname, digit="thumb", need_depth=need_d)
        sim_xor = m_cur ^ ref_masks[cname]
        inter = int(np.sum(sim_xor & real_xor))
        union = int(np.sum(sim_xor | real_xor))
        iou = float(inter) / float(max(union, 1))
        ch = float(np.mean(vd["dist_real"][sim_xor])) / 25.0 if np.any(sim_xor) else 2.0
        w_cam = float(vd.get("weight", 1.0))
        vloss = (1.0 - iou) + 0.35 * min(ch, 2.0)
        if need_d and d_sim is not None and np.any(m_cur):
          d_real = vd["depth_cur_ds"]
          valid_d = m_cur & (d_real > 0.25) & (d_real < 1.8) & (d_sim > 0.25) & (d_sim < 1.8)
          if int(valid_d.sum()) >= 20:
            err_m = float(np.median(np.abs(d_real[valid_d] - d_sim[valid_d])))
            deps.append(err_m * 1000.0)
            vloss += min(err_m / 0.03, 1.0) * 0.30
        total_loss += w_cam * vloss
        total_w += w_cam
        ious.append(iou)
      if total_w <= 0.0:
        return 9.9, 0.0, 999.0
      return total_loss / total_w, float(np.mean(ious)), (float(np.mean(deps)) if deps else -1.0)

    if mode == "thumb_abd":
      best_val, best_a = 1e9, 0.18
      for a in np.linspace(0.10, 1.55, 25):
        loss, _, _ = score_thumb(float(a), 0.0, 0.0)
        if loss < best_val:
          best_val, best_a = loss, float(a)
      res = optimize.minimize_scalar(
          lambda a: score_thumb(float(a), 0.0, 0.0)[0],
          bounds=(max(0.05, best_a - 0.12), min(1.70, best_a + 0.12)),
          method="bounded",
      )
      a_opt = float(res.x)
      loss_f, iou_f, dep_mm = score_thumb(a_opt, 0.0, 0.0)
      return {
          "abd_rad": round(a_opt, 4),
          "abd_deg": round(math.degrees(a_opt), 2),
          "xor_iou": round(iou_f, 4),
          "loss": round(loss_f, 4),
          "depth_err_mm": round(dep_mm, 2),
      }

    # thumb_flex: optimize (cmc_flex in [0, 0.35], mcp_ip in [0, 1.57]) at fixed_abd_rad
    abd_use = float(fixed_abd_rad if fixed_abd_rad is not None else base_hand_q16_mj[12])
    best_val, best_cf = 1e9, (0.0, 0.0)
    for cmc in np.linspace(0.0, 0.32, 5):
      for flx in np.linspace(0.0, 1.57, 11):
        loss, _, _ = score_thumb(abd_use, float(cmc), float(flx))
        if loss < best_val:
          best_val, best_cf = loss, (float(cmc), float(flx))
    res = optimize.minimize(
        lambda x: score_thumb(abd_use, float(np.clip(x[0], 0.0, 0.35)), float(np.clip(x[1], 0.0, 1.57)))[0],
        x0=np.array(best_cf, dtype=np.float64),
        method="Nelder-Mead",
        options={"xatol": 0.015, "fatol": 0.002, "maxiter": 40},
    )
    cmc_opt = float(np.clip(res.x[0], 0.0, 0.35))
    flx_opt = float(np.clip(res.x[1], 0.0, 1.57))
    loss_f, iou_f, dep_mm = score_thumb(abd_use, cmc_opt, flx_opt)
    return {
        "abd_rad": round(abd_use, 4),
        "cmc_rad": round(cmc_opt, 4),
        "mcp_ip_rad": round(flx_opt, 4),
        "cmc_deg": round(math.degrees(cmc_opt), 2),
        "mcp_ip_deg": round(math.degrees(flx_opt), 2),
        "xor_iou": round(iou_f, 4),
        "loss": round(loss_f, 4),
        "depth_err_mm": round(dep_mm, 2),
    }


# ---------------------------------------------------------------------------
# Subcommand 1: Offline Dry-Run + Synthetic Option A Self-Test
# ---------------------------------------------------------------------------


def cmd_dry_run(args: argparse.Namespace) -> None:
  print("=== [1/2] CollisionGuard Validation (V0.2 + V0.3) ===")
  plan = build_sweep_plan()
  if getattr(args, "only_pose", None):
    want = set(args.only_pose.split(","))
    plan = [(pn, st) for pn, st in plan if pn in want]
    if not plan:
      raise RuntimeError(f"Unknown --only-pose {args.only_pose}")
  for name, xml_p in [("dragonbot.xml (V0.2 Robot-PC)", DRAGONBOT_V02_XML), ("dragonbot_v03.xml (V0.3)", args.xml)]:
    g = DragonbotCollisionGuard(xml_path=xml_p, self_margin_m=0.015, floor_clearance_m=0.04)
    seq = [np.zeros(6), UNFOLD_Q]
    for pname, _ in plan:
      seq.append(np.array(CALIB_ARM_POSES[pname], dtype=np.float64))
      seq.append(UNFOLD_Q)
    seq.append(np.zeros(6))
    min_c = 999.0
    for i in range(len(seq) - 1):
      chk = g.check_path(seq[i], seq[i + 1])
      min_c = min(min_c, chk.min_clearance_m * 1000.0)
      if not chk.safe:
        raise RuntimeError(f"{name} FAILED seg {i}->{i+1}: {chk.violation}")
    print(f"  [PASS] {name:30s}: ALL poses & transitions SAFE (min clearance = {min_c:.1f} mm)")

  print("\n=== [2/2] Synthetic Self-Test of Option A Zero-Marker XOR-Silhouette + Depth Solver ===")
  matcher = MultiViewHandMatcher(args.xml, scale=0.5)
  try:
    q_arm = np.array(CALIB_ARM_POSES["pose_1_fingers"], dtype=np.float64)
    hq_open = np.zeros(16, dtype=np.float64)
    hq_open[12] = math.radians(10.5)

    # Render synthetic reference images (base_cam + wrist_cam)
    r_full = mujoco.Renderer(matcher.model, height=480, width=640)
    ref_rgb, ref_dep = {}, {}
    matcher.data.qpos[:] = 0.0
    matcher.data.qpos[3:9] = q_arm
    matcher.data.qpos[9:25] = hq_open
    mujoco.mj_forward(matcher.model, matcher.data)
    for cname, use_d in [("base_cam", False), ("wrist_cam", True)]:
      r_full.update_scene(matcher.data, camera=cname)
      ref_rgb[cname] = r_full.render().copy()
      if use_d:
        r_full.enable_depth_rendering()
        r_full.update_scene(matcher.data, camera=cname)
        ref_dep[cname] = r_full.render().copy()
        r_full.disable_depth_rendering()

    # Ground-truth perturbed index finger (mcp=58 deg, pip=dip=34 deg)
    gt_mcp, gt_pip = math.radians(58.0), math.radians(34.0)
    hq_gt = hq_open.copy()
    hq_gt[0], hq_gt[1], hq_gt[2] = gt_mcp, gt_pip, gt_pip
    matcher.data.qpos[:] = 0.0
    matcher.data.qpos[3:9] = q_arm
    matcher.data.qpos[9:25] = hq_gt
    mujoco.mj_forward(matcher.model, matcher.data)

    cur_rgb_map, cur_dep_map = {}, {}
    for cname, use_d in [("base_cam", False), ("wrist_cam", True)]:
      r_full.update_scene(matcher.data, camera=cname)
      cur_rgb_map[cname] = r_full.render().copy()
      if use_d:
        r_full.enable_depth_rendering()
        r_full.update_scene(matcher.data, camera=cname)
        cur_dep_map[cname] = r_full.render().copy()
        r_full.disable_depth_rendering()

    view_data = {}
    for cname, use_d in [("base_cam", False), ("wrist_cam", True)]:
      cur_rgb = cur_rgb_map[cname]
      cur_dep = cur_dep_map.get(cname)
      roi = matcher.compute_digit_roi(q_arm, cname, "index", hq_open)
      xor_m, _ = matcher.extract_real_xor_mask(cur_rgb, ref_rgb[cname], roi, cur_dep, ref_dep.get(cname))
      dt = ndimage.distance_transform_edt(~xor_m)
      vd: dict[str, Any] = {"xor_mask": xor_m, "dist_real": dt, "weight": 1.2 if cname == "base_cam" else 1.0}
      if cur_dep is not None:
        vd["depth_cur"] = cur_dep
        vd["depth_cur_ds"] = np.asarray(Image.fromarray(cur_dep.astype(np.float32)).resize((matcher.w, matcher.h), Image.NEAREST))
      view_data[cname] = vd

    r_full.close()
    est = matcher.fit_single_finger_pose(q_arm, "index", hq_open, view_data)
    err_mcp = abs(est["mcp_deg"] - 58.0)
    err_pip = abs(est["pip_deg"] - 34.0)
    print(f"  GT: mcp=58.0 deg, pip=34.0 deg | Est: mcp={est['mcp_deg']:.2f} deg, pip={est['pip_deg']:.2f} deg | IoU={est['xor_iou']:.3f} | err=({err_mcp:.2f}, {err_pip:.2f}) deg")
    assert err_mcp < 3.5 and err_pip < 3.5, f"Synthetic accuracy too loose: {est}"
    print("  [PASS] Option A zero-marker solver recovered GT joint angles within < 3.5 deg!")
  finally:
    matcher.close()


# ---------------------------------------------------------------------------
# Subcommand 2: Safe Live Multi-View Capture
# ---------------------------------------------------------------------------


def cmd_capture(args: argparse.Namespace) -> None:
  from simulation.dragonbot_digital_twin.twin_client import TwinBridgeClient

  out_dir = Path(args.out_dir)
  out_dir.mkdir(parents=True, exist_ok=True)
  plan = build_sweep_plan()
  if getattr(args, "only_pose", None):
    want = set(args.only_pose.split(","))
    plan = [(pn, st) for pn, st in plan if pn in want]
    if not plan:
      raise RuntimeError(f"Unknown --only-pose {args.only_pose}")

  # Guard against BOTH V0.2 (Robot-PC active guard) and V0.3
  guards = [
      DragonbotCollisionGuard(xml_path=DRAGONBOT_V02_XML, self_margin_m=0.015, floor_clearance_m=0.04),
      DragonbotCollisionGuard(xml_path=args.xml, self_margin_m=0.015, floor_clearance_m=0.04),
  ]

  def check_both(qa: np.ndarray, qb: np.ndarray) -> None:
    for g in guards:
      chk = g.check_path(qa, qb)
      if not chk.safe:
        raise RuntimeError(f"CollisionGuard blocked move: {chk.violation}")

  bridge = TwinBridgeClient(port=args.bridge_port)
  bridge.request_connect()
  t0 = time.monotonic()
  while time.monotonic() - t0 < 5.0:
    tel = bridge.get_telemetry()
    if tel.connected and tel.yam_q is not None:
      break
    time.sleep(0.1)
  tel = bridge.get_telemetry()
  if not tel.connected or tel.yam_q is None or tel.estop:
    raise RuntimeError(f"Bridge not ready on :{args.bridge_port} (connected={tel.connected}, estop={tel.estop})")
  print(f"[OK] Bridge connected: q={[round(x, 3) for x in tel.yam_q]} temps={tel.hand_temps_c}", flush=True)

  open_q16 = sliders_to_hand_q16(HAND_OPEN_SLIDERS).tolist()
  hb = SafeHandBridgeHeartbeat(bridge, list(tel.yam_q[:6]), open_q16)
  stop_requested = False

  def _on_sig(_s: int, _f: Any) -> None:
    nonlocal stop_requested
    stop_requested = True

  prev_int = signal.signal(signal.SIGINT, _on_sig)
  prev_term = signal.signal(signal.SIGTERM, _on_sig)

  def ensure_armed() -> None:
    t_now = bridge.get_telemetry()
    if t_now.estop:
      raise RuntimeError("Hardware E-STOP active!")
    if t_now.armed:
      return
    qc = list(t_now.yam_q[:6])
    bridge.send_mode("arm", sim_arm_q=qc)
    t_end = time.monotonic() + 2.5
    while time.monotonic() < t_end:
      bridge.send_cmd(qc, open_q16)
      time.sleep(0.04)
      if bridge.get_telemetry().armed:
        break
    if not bridge.get_telemetry().armed:
      raise RuntimeError("Bridge refused to arm!")
    hb.set_target(q=qc, hand_q16=open_q16, active=True)

  def smooth_arm_move(q_dest: np.ndarray, max_vel: float = 0.20) -> np.ndarray:
    hb.pause()
    t_now = bridge.get_telemetry()
    if t_now.yam_q is None or t_now.estop:
      raise RuntimeError("Lost YAM telemetry or E-STOP!")
    q_s = np.asarray(t_now.yam_q[:6], dtype=np.float64)
    q_e = np.asarray(q_dest, dtype=np.float64)
    check_both(q_s, q_e)
    dist = float(np.max(np.abs(q_e - q_s)))
    if dist >= 0.004:
      dur = max(1.0, (dist / min(max_vel, 0.22)) * 1.6)
      steps = max(16, int(dur * 30.0))
      for k in range(1, steps + 1):
        if stop_requested:
          break
        s = 0.5 * (1.0 - math.cos(math.pi * k / steps))
        bridge.send_cmd(((1.0 - s) * q_s + s * q_e).tolist(), open_q16)
        time.sleep(dur / steps)
    hb.set_target(q=q_e.tolist(), hand_q16=open_q16, active=True)
    time.sleep(0.75)
    t_after = bridge.get_telemetry()
    return np.asarray(t_after.yam_q[:6], dtype=np.float64)

  def ramp_hand_and_settle(sl_prev: np.ndarray, sl_target: np.ndarray, ramp_s: float = 0.45, settle_s: float = 0.55) -> dict[str, Any]:
    sl_a = clamp_hand_sliders(sl_prev)
    sl_b = clamp_hand_sliders(sl_target)
    steps = max(6, int(ramp_s * 20.0))
    for k in range(1, steps + 1):
      if stop_requested:
        break
      s = k / steps
      sl_k = (1.0 - s) * sl_a + s * sl_b
      hq_k = sliders_to_hand_q16(sl_k).tolist()
      hb.set_target(hand_q16=hq_k, active=True)
      time.sleep(ramp_s / steps)
    time.sleep(settle_s)
    # Sample telemetry over 0.20 s
    acts, currs, temps, qs = [], [], [], []
    t_end = time.monotonic() + 0.20
    while time.monotonic() < t_end:
      tel_s = bridge.get_telemetry()
      if tel_s.yam_q is not None:
        qs.append(list(tel_s.yam_q[:6]))
      if getattr(tel_s, "hand_actuations", None) is not None:
        acts.append(list(tel_s.hand_actuations[:7]))
      if tel_s.hand_currents_ma is not None:
        currs.append(list(tel_s.hand_currents_ma[:7]))
      if tel_s.hand_temps_c is not None:
        temps.append(list(tel_s.hand_temps_c[:7]))
      time.sleep(0.04)
    return {
        "yam_q": np.mean(qs, axis=0).tolist() if qs else [],
        "actuations_deg": np.mean(acts, axis=0).tolist() if acts else [],
        "currents_ma": np.mean(currs, axis=0).tolist() if currs else [],
        "temps_c": np.max(temps, axis=0).tolist() if temps else [],
    }

  session_poses: list[dict[str, Any]] = []
  cur_sl = HAND_OPEN_SLIDERS.copy()

  try:
    ensure_armed()
    print(f"[0] Unfolding via {UNFOLD_Q.tolist()}...", flush=True)
    q_unf = smooth_arm_move(UNFOLD_Q, max_vel=args.max_vel)
    if float(np.max(np.abs(q_unf - UNFOLD_Q))) > 0.18:
      raise RuntimeError(f"Unfold tracking error too high: {q_unf}")

    for p_idx, (pose_name, steps_list) in enumerate(plan):
      if stop_requested:
        break
      p_dir = out_dir / pose_name
      p_dir.mkdir(parents=True, exist_ok=True)
      q_target = np.array(CALIB_ARM_POSES[pose_name], dtype=np.float64)
      if p_idx > 0:
        smooth_arm_move(UNFOLD_Q, max_vel=args.max_vel)
      print(f"\n=== [{p_idx+1}/{len(plan)}] Moving to {pose_name}: {q_target.tolist()} ===", flush=True)
      q_pose_meas = smooth_arm_move(q_target, max_vel=args.max_vel)
      cur_sl = HAND_OPEN_SLIDERS.copy()
      # Wait extra settle for arm stillness before reference capture
      time.sleep(0.5)

      cams_for_pose = (
          [("base_cam", False), ("wrist_cam", True), ("head_cam", True)]
          if pose_name != "pose_3_head"
          else [("head_cam", True), ("wrist_cam", True)]
      )

      pose_records: list[dict[str, Any]] = []
      for s_idx, st in enumerate(steps_list):
        if stop_requested:
          break
        sl_next = np.array(st["sliders"], dtype=np.float64)
        telem = ramp_hand_and_settle(cur_sl, sl_next)
        cur_sl = sl_next.copy()

        # Check thermal safety (<= 46 C)
        max_temp = max(telem["temps_c"]) if telem["temps_c"] else 0.0
        max_curr = max(abs(x) for x in telem["currents_ma"]) if telem["currents_ma"] else 0.0
        if max_temp >= 46.0:
          print(f"  [THERMAL STOP] Hand temp {max_temp:.1f} C >= 46 C — opening hand and ending sweep!", flush=True)
          stop_requested = True
          break

        fid = f"{s_idx:03d}"
        cam_files: dict[str, Any] = {}
        for cname, want_d in cams_for_pose:
          png_b, dep_u16, hdr = fetch_raw_rgbd(cname, port=args.camera_port, include_depth=want_d, timeout=10.0)
          rgb_rel = f"{pose_name}/{fid}_{cname}.png"
          (out_dir / rgb_rel).write_bytes(png_b)
          dep_rel = None
          if dep_u16 is not None:
            dep_rel = f"{pose_name}/{fid}_{cname}_depth.npy"
            np.save(out_dir / dep_rel, dep_u16)
          cam_files[cname] = {"rgb": rgb_rel, "depth": dep_rel, "depth_scale": hdr.get("depth_scale")}

        rec = {
            "id": fid,
            "label": st["label"],
            "group": st["group"],
            "dir": st["dir"],
            "sliders": [round(float(x), 4) for x in clamp_hand_sliders(sl_next)],
            "yam_q": telem["yam_q"] or q_pose_meas.tolist(),
            "actuations_deg": [round(float(x), 2) for x in telem["actuations_deg"]],
            "currents_ma": [round(float(x), 1) for x in telem["currents_ma"]],
            "temps_c": [round(float(x), 1) for x in telem["temps_c"]],
            "cameras": cam_files,
        }
        pose_records.append(rec)
        print(
            f"  [{s_idx+1:02d}/{len(steps_list):02d}] {st['label']:22s} | max_I={max_curr:5.0f}mA T={max_temp:.0f}C | "
            f"act={[round(x, 0) for x in telem['actuations_deg']]}",
            flush=True,
        )

      session_poses.append({
          "pose_name": pose_name,
          "yam_q_cmd": q_target.tolist(),
          "yam_q_meas": q_pose_meas.tolist(),
          "steps": pose_records,
      })

    manifest_path = out_dir / "session.json"
    if getattr(args, "append", False) and manifest_path.exists():
      old_m = json.loads(manifest_path.read_text(encoding="utf-8"))
      new_names = {p["pose_name"] for p in session_poses}
      merged = [p for p in old_m.get("poses", []) if p["pose_name"] not in new_names] + session_poses
      manifest = {
          "xml": str(args.xml),
          "created_unix": time.time(),
          "poses": merged,
      }
    else:
      manifest = {
          "xml": str(args.xml),
          "created_unix": time.time(),
          "poses": session_poses,
      }
    (out_dir / "session.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"\n[OK] Saved multi-view Aero Hand sweep to {out_dir / 'session.json'}", flush=True)

  finally:
    try:
      stop_requested = False
      # Always open hand cleanly first, then unfold -> park [0..0]
      hb.set_target(hand_q16=open_q16, active=True)
      time.sleep(0.5)
      t_end = bridge.get_telemetry()
      if t_end.connected and t_end.yam_q is not None and not t_end.estop:
        if float(np.max(np.abs(t_end.yam_q[:6]))) > 0.04:
          if not t_end.armed:
            ensure_armed()
          print("Parking YAM smoothly to [0..0] via unfold...", flush=True)
          smooth_arm_move(UNFOLD_Q, max_vel=0.18)
          smooth_arm_move(np.zeros(6), max_vel=0.18)
          time.sleep(0.4)
      hb.pause()
      if bridge.get_telemetry().armed:
        bridge.send_mode("disarm")
        time.sleep(0.2)
    except Exception as exc:
      print(f"[WARN] Safe park exception: {exc}", flush=True)
    finally:
      hb.stop()
      signal.signal(signal.SIGINT, prev_int)
      signal.signal(signal.SIGTERM, prev_term)
      print("[DONE] Aero Hand open, YAM parked safely at [0..0].", flush=True)


# ---------------------------------------------------------------------------
# Subcommand 3: Option A Fit (Extract Real Joint Angles -> Fit Sim + Overlays)
# ---------------------------------------------------------------------------


def _load_rgb_depth(session_dir: Path, cam_entry: dict[str, Any]) -> tuple[np.ndarray, np.ndarray | None]:
  rgb = np.asarray(Image.open(session_dir / cam_entry["rgb"]).convert("RGB"))
  dep = None
  if cam_entry.get("depth"):
    u16 = np.load(session_dir / cam_entry["depth"])
    scale = float(cam_entry.get("depth_scale") or 0.001)
    dep = (u16.astype(np.float32) * scale)
  return rgb, dep


def _render_overlay_pair(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    renderer: mujoco.Renderer,
    yam_q: np.ndarray,
    hand_q16_mj: np.ndarray,
    cam_name: str,
    real_rgb: np.ndarray,
) -> np.ndarray:
  data.qpos[:] = 0.0
  data.qpos[3:9] = yam_q
  data.qpos[9:25] = hand_q16_mj
  mujoco.mj_forward(model, data)
  renderer.update_scene(data, camera=cam_name)
  sim = renderer.render().astype(np.float32)
  renderer.enable_segmentation_rendering()
  renderer.update_scene(data, camera=cam_name)
  seg = renderer.render()
  renderer.disable_segmentation_rendering()
  fg = (seg[:, :, 0] >= 0).astype(np.float32)
  lum = 0.299 * sim[:, :, 0] + 0.587 * sim[:, :, 1] + 0.114 * sim[:, :, 2]
  gx = np.abs(np.diff(lum, axis=1, prepend=lum[:, :1])) + 255.0 * np.abs(np.diff(fg, axis=1, prepend=fg[:, :1]))
  gy = np.abs(np.diff(lum, axis=0, prepend=lum[:1, :])) + 255.0 * np.abs(np.diff(fg, axis=0, prepend=fg[:1, :]))
  edges = (gx + gy) > 28.0
  ov = real_rgb.astype(np.float32) * (1.0 - 0.30 * fg[:, :, None]) + sim * (0.30 * fg[:, :, None])
  ov[edges] = [30.0, 255.0, 90.0]
  return ov.clip(0, 255).astype(np.uint8)


def cmd_fit(args: argparse.Namespace) -> None:
  session_dir = Path(args.session_dir)
  manifest = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
  xml_path = Path(args.xml or manifest.get("xml", str(DRAGONBOT_V03_XML)))

  matcher = MultiViewHandMatcher(xml_path, scale=0.5)
  hand_act_ids = find_hand_actuator_ids(matcher.model)
  extracted: dict[str, list[dict[str, Any]]] = {
      "index": [], "middle": [], "ring": [], "pinky": [], "thumb_abd": [], "thumb_flex": [],
  }

  # Reference open hand qpos in MuJoCo
  hq_open_mj = np.zeros(16, dtype=np.float64)
  hq_open_mj[12] = math.radians(10.5)

  try:
    for pose_block in manifest["poses"]:
      pname = pose_block["pose_name"]
      steps = pose_block["steps"]
      if not steps:
        continue
      ref_step = steps[0]
      yam_q = np.asarray(ref_step["yam_q"], dtype=np.float64)

      # Load reference RGB + depth for every camera in this pose
      ref_imgs: dict[str, tuple[np.ndarray, np.ndarray | None]] = {}
      for cname, centry in ref_step["cameras"].items():
        ref_imgs[cname] = _load_rgb_depth(session_dir, centry)

      # Also load thumb_flex_ref if present (pose_2)
      tf_ref_step = next((s for s in steps if s["group"] == "thumb_flex_ref"), None)
      tf_ref_imgs: dict[str, tuple[np.ndarray, np.ndarray | None]] = {}
      if tf_ref_step is not None:
        for cname, centry in tf_ref_step["cameras"].items():
          tf_ref_imgs[cname] = _load_rgb_depth(session_dir, centry)

      # Precompute rigid 2D open-ref alignment (compensates base_cam clip nudge & J6 wrist flex!)
      cam_shifts: dict[str, tuple[int, int]] = {}
      for cname, (rgb_r, _) in ref_imgs.items():
        if cname == "head_cam" and pname != "pose_3_head":
          cam_shifts[cname] = (0, 0)
        else:
          cam_shifts[cname] = matcher.estimate_open_ref_shift(yam_q, hq_open_mj, cname, rgb_r)
      print(f"\n=== Extracting Real 3D Joint Angles: {pname} ({len(steps)} steps) | open-ref shifts={cam_shifts} ===", flush=True)

      # Precompute digit ROIs for this stationary pose
      cam_weights = (
          {"base_cam": 1.4, "wrist_cam": 0.9, "head_cam": 0.0}
          if pname != "pose_3_head"
          else {"head_cam": 1.4, "wrist_cam": 0.9}
      )
      rois: dict[tuple[str, str], np.ndarray] = {}
      for dname in ("index", "middle", "ring", "pinky", "thumb"):
        for cname in ref_imgs:
          if cam_weights.get(cname, 0.0) <= 0.0:
            continue
          rois[(dname, cname)] = matcher.compute_digit_roi(yam_q, cname, dname, hq_open_mj, pad_px=24)

      # Also use learned thumb_abd for pose_4_thumb_profile (~65.2 deg at slider=0.72)
      est_abd_for_flex = math.radians(65.2) if pname == "pose_4_thumb_profile" else math.radians(72.0)

      for st in steps:
        grp = st["group"]
        if grp in ("ref", "thumb_flex_ref", "coupled"):
          continue
        sl = st["sliders"]
        # Skip zero-curl return steps (zero motion vs ref)
        if grp in ("index", "middle", "ring", "pinky"):
          lv = sl[{"index": 2, "middle": 3, "ring": 4, "pinky": 5}[grp]]
          if lv < 0.05:
            continue
          digit_key = grp
          use_ref = ref_imgs
          base_hq = hq_open_mj.copy()
        elif grp == "thumb_abd":
          lv = sl[0]
          if lv <= 0.12:
            continue
          digit_key = "thumb"
          use_ref = ref_imgs
          base_hq = hq_open_mj.copy()
        elif grp == "thumb_flex":
          lv = sl[1]
          if lv < 0.05:
            continue
          digit_key = "thumb"
          use_ref = tf_ref_imgs or ref_imgs
          base_hq = hq_open_mj.copy()
          base_hq[12] = est_abd_for_flex
        else:
          continue

        view_data = {}
        for cname, centry in st["cameras"].items():
          if cname not in use_ref or cam_weights.get(cname, 0.0) <= 0.0:
            continue
          rgb_c, dep_c = _load_rgb_depth(session_dir, centry)
          rgb_r, dep_r = use_ref[cname]
          roi = rois[(digit_key, cname)]
          if not np.any(roi):
            continue
          dx, dy = cam_shifts.get(cname, (0, 0))
          roi_sh = ndimage.shift(roi.astype(np.float32), (dy, dx), order=0) > 0.5 if (dx or dy) else roi
          # Only pass depth for head_cam (wrist_cam fingers at 14cm are inside D435 minZ!)
          use_d = cname == "head_cam"
          xor_m, _ = matcher.extract_real_xor_mask(
              rgb_c, rgb_r, roi_sh, dep_c if use_d else None, dep_r if use_d else None, rgb_thresh=18.0
          )
          if dx or dy:
            xor_m = ndimage.shift(xor_m.astype(np.float32), (-dy, -dx), order=0) > 0.5
          if int(xor_m.sum()) < 25:
            continue
          dt = ndimage.distance_transform_edt(~xor_m)
          vd: dict[str, Any] = {"xor_mask": xor_m, "dist_real": dt, "weight": cam_weights.get(cname, 1.0)}
          if use_d and dep_c is not None:
            dep_ds = np.asarray(
                Image.fromarray(dep_c.astype(np.float32)).resize((matcher.w, matcher.h), Image.NEAREST)
            )
            if dx or dy:
              dep_ds = ndimage.shift(dep_ds, (-dy, -dx), order=0)
            vd["depth_cur"] = dep_c
            vd["depth_cur_ds"] = dep_ds
          view_data[cname] = vd

        if not view_data:
          print(f"  [SKIP] {st['label']}: insufficient moving pixels", flush=True)
          continue

        if grp in ("index", "middle", "ring", "pinky"):
          est = matcher.fit_single_finger_pose(yam_q, grp, base_hq, view_data)
          # Compare against default uncalibrated MuJoCo equilibrium!
          q_sim_def = simulate_hand_equilibrium(
              matcher.model, matcher.data, yam_q, sliders_to_mj_hand_ctrl(sl), hand_act_ids
          )
          s0 = DIGIT_QPOS_SLICE[grp][0] - 9
          def_mcp_deg = math.degrees(float(q_sim_def[s0]))
          def_pip_deg = math.degrees(float(q_sim_def[s0 + 1]))
          rec = {
              "pose": pname, "id": st["id"], "label": st["label"], "dir": st["dir"],
              "slider": lv,
              "act_deg": st["actuations_deg"][DIGIT_TO_PHYS7_IDX[grp]] if st["actuations_deg"] else None,
              "curr_ma": st["currents_ma"][DIGIT_TO_PHYS7_IDX[grp]] if st["currents_ma"] else None,
              "sim_def_mcp_deg": round(def_mcp_deg, 2),
              "sim_def_pip_deg": round(def_pip_deg, 2),
              **est,
          }
          extracted[grp].append(rec)
          print(
              f"  {st['label']:20s} | real=({est['mcp_deg']:5.1f}, {est['pip_deg']:5.1f})° "
              f"vs def_sim=({def_mcp_deg:5.1f}, {def_pip_deg:5.1f})° | IoU={est['xor_iou']:.3f} dep={est['depth_err_mm']:.1f}mm",
              flush=True,
          )
        elif grp == "thumb_abd":
          est = matcher.fit_thumb_pose(yam_q, "thumb_abd", base_hq, view_data)
          if abs(lv - 0.74) < 0.05 or abs(lv - 0.72) < 0.05:
            est_abd_for_flex = est["abd_rad"]
          rec = {
              "pose": pname, "id": st["id"], "label": st["label"], "dir": st["dir"],
              "slider": lv,
              "act_deg": st["actuations_deg"][0] if st["actuations_deg"] else None,
              "curr_ma": st["currents_ma"][0] if st["currents_ma"] else None,
              "sim_def_abd_deg": round(lv * 100.0, 2),
              **est,
          }
          extracted["thumb_abd"].append(rec)
          print(
              f"  {st['label']:20s} | real_abd={est['abd_deg']:5.1f}° vs def_sim={lv*100:5.1f}° | IoU={est['xor_iou']:.3f} dep={est['depth_err_mm']:.1f}mm",
              flush=True,
          )
        elif grp == "thumb_flex":
          est = matcher.fit_thumb_pose(yam_q, "thumb_flex", base_hq, view_data, fixed_abd_rad=est_abd_for_flex)
          q_sim_def = simulate_hand_equilibrium(
              matcher.model, matcher.data, yam_q, sliders_to_mj_hand_ctrl(sl), hand_act_ids
          )
          def_cmc_deg = math.degrees(float(q_sim_def[13]))
          def_flx_deg = math.degrees(float(q_sim_def[14]))
          rec = {
              "pose": pname, "id": st["id"], "label": st["label"], "dir": st["dir"],
              "slider": lv,
              "act_deg": st["actuations_deg"][2] if st["actuations_deg"] else None,
              "curr_ma": st["currents_ma"][2] if st["currents_ma"] else None,
              "sim_def_cmc_deg": round(def_cmc_deg, 2),
              "sim_def_mcp_ip_deg": round(def_flx_deg, 2),
              **est,
          }
          extracted["thumb_flex"].append(rec)
          print(
              f"  {st['label']:20s} | real=(cmc {est['cmc_deg']:4.1f}, flx {est['mcp_ip_deg']:5.1f})° "
              f"vs def_sim=({def_cmc_deg:4.1f}, {def_flx_deg:5.1f})° | IoU={est['xor_iou']:.3f} dep={est['depth_err_mm']:.1f}mm",
              flush=True,
          )

    # -----------------------------------------------------------------------
    # Stage 2: Fit MuJoCo Tendon Stroke (L_open, L_closed) + Spring Ratio per Finger!
    # -----------------------------------------------------------------------
    print("\n=== Fitting MuJoCo Tendon & Spring Parameters to Extracted Real Angles ===", flush=True)
    m_fit = mujoco.MjModel.from_xml_path(str(xml_path))
    d_fit = mujoco.MjData(m_fit)
    h_ids = find_hand_actuator_ids(m_fit)
    q_ref_arm = np.array(CALIB_ARM_POSES["pose_1_fingers"], dtype=np.float64)

    fitted_params: dict[str, Any] = {
        "hand_open_ctrl_mj": HAND_OPEN_CTRL_MJ.tolist(),
        "hand_closed_ctrl_mj": HAND_CLOSED_CTRL_MJ.tolist(),
        "finger_spring_scales": {},
        "thumb_abd_fit": {},
        "per_digit_summary": {},
    }

    for f_name in ("index", "middle", "ring", "pinky"):
      # Use unambiguous side-profile closing data (pose_1_fingers) to avoid top-down silhouette ambiguity
      recs = [r for r in extracted[f_name] if r["pose"] == "pose_1_fingers" and r["dir"] == "close" and r["xor_iou"] >= 0.25]
      if len(recs) < 2:
        recs = [r for r in extracted[f_name] if r["dir"] == "close"]
      if not recs:
        continue
      loc_i = DIGIT_TO_MJ_ACT_LOCAL[f_name]
      q_s0 = DIGIT_QPOS_SLICE[f_name][0] - 9
      sp_mcp_id = mujoco.mj_name2id(m_fit, mujoco.mjtObj.mjOBJ_TENDON, FINGER_SPRING_NAMES[f_name][0])
      sp_dis_id = mujoco.mj_name2id(m_fit, mujoco.mjtObj.mjOBJ_TENDON, FINGER_SPRING_NAMES[f_name][1])
      k_mcp_orig = float(m_fit.tendon_stiffness[sp_mcp_id])
      k_dis_orig = float(m_fit.tendon_stiffness[sp_dis_id])
      L0_orig = float(HAND_OPEN_CTRL_MJ[loc_i])
      L1_orig = float(HAND_CLOSED_CTRL_MJ[loc_i])

      def eval_finger_err(params: np.ndarray) -> np.ndarray:
        dL0, dL1, log_km, log_kd = float(params[0]), float(params[1]), float(params[2]), float(params[3])
        m_fit.tendon_stiffness[sp_mcp_id] = k_mcp_orig * math.exp(float(np.clip(log_km, -4.2, 1.5)))
        m_fit.tendon_stiffness[sp_dis_id] = k_dis_orig * math.exp(float(np.clip(log_kd, -1.5, 2.5)))
        errs = []
        for r in recs:
          s = float(r["slider"])
          ctrl = HAND_OPEN_CTRL_MJ.copy()
          ctrl[loc_i] = (L0_orig + dL0) + s * ((L1_orig + dL1) - (L0_orig + dL0))
          q_eq = simulate_hand_equilibrium(m_fit, d_fit, q_ref_arm, ctrl, h_ids, n_steps=180)
          e_mcp = math.degrees(float(q_eq[q_s0])) - float(r["mcp_deg"])
          e_pip = math.degrees(float(q_eq[q_s0 + 1])) - float(r["pip_deg"])
          errs.extend([e_mcp, e_pip])
        return np.asarray(errs, dtype=np.float64)

      def_err = eval_finger_err(np.zeros(4))
      rms_before = float(np.sqrt(np.mean(def_err ** 2)))
      res = optimize.least_squares(
          eval_finger_err,
          x0=np.array([0.002, 0.010, -2.5, 0.7], dtype=np.float64),
          bounds=([-0.015, -0.005, -4.2, -1.0], [0.015, 0.030, 1.0, 2.5]),
          diff_step=2e-3,
          max_nfev=60,
      )
      opt_err = eval_finger_err(res.x)
      rms_after = float(np.sqrt(np.mean(opt_err ** 2)))
      scale_mcp_opt = math.exp(float(res.x[2]))
      scale_dis_opt = math.exp(float(res.x[3]))
      L0_new = L0_orig + float(res.x[0])
      L1_new = L1_orig + float(res.x[1])
      fitted_params["hand_open_ctrl_mj"][loc_i] = round(L0_new, 6)
      fitted_params["hand_closed_ctrl_mj"][loc_i] = round(L1_new, 6)
      fitted_params["finger_spring_scales"][f_name] = {
          "mcp_spring_scale": round(scale_mcp_opt, 4),
          "distal_spring_scale": round(scale_dis_opt, 4),
          "mcp_stiffness_new": round(k_mcp_orig * scale_mcp_opt, 2),
          "distal_stiffness_new": round(k_dis_orig * scale_dis_opt, 2),
      }
      fitted_params["per_digit_summary"][f_name] = {
          "n_samples": len(recs),
          "rms_deg_before": round(rms_before, 2),
          "rms_deg_after": round(rms_after, 2),
          "dL_open_mm": round(float(res.x[0]) * 1000.0, 2),
          "dL_closed_mm": round(float(res.x[1]) * 1000.0, 2),
          "mean_xor_iou": round(float(np.mean([r["xor_iou"] for r in recs])), 3),
      }
      # Restore orig stiffness before next finger
      m_fit.tendon_stiffness[sp_mcp_id] = k_mcp_orig
      m_fit.tendon_stiffness[sp_dis_id] = k_dis_orig
      print(
          f"  {f_name:8s}: RMS {rms_before:5.2f}° -> {rms_after:4.2f}° | "
          f"dL_open={res.x[0]*1000:+5.2f}mm dL_closed={res.x[1]*1000:+5.2f}mm "
          f"kmcp={scale_mcp_opt:.3f}x kdis={scale_dis_opt:.2f}x (n={len(recs)})",
          flush=True,
      )

    # Fit thumb_abd linear map (abd_rad = offset + gain * slider)
    abd_recs = [r for r in extracted["thumb_abd"] if r["xor_iou"] >= 0.20]
    if len(abd_recs) >= 2:
      xs = np.array([r["slider"] for r in abd_recs], dtype=np.float64)
      ys = np.array([r["abd_rad"] for r in abd_recs], dtype=np.float64)
      A = np.column_stack([np.ones_like(xs), xs])
      coef, _, _, _ = np.linalg.lstsq(A, ys, rcond=None)
      err_before = np.degrees(ys - xs * math.radians(100.0))
      err_after = np.degrees(ys - (coef[0] + coef[1] * xs))
      fitted_params["hand_open_ctrl_mj"][4] = round(float(coef[0]), 6)
      fitted_params["hand_closed_ctrl_mj"][4] = round(float(coef[0] + coef[1]), 6)
      fitted_params["thumb_abd_fit"] = {
          "offset_deg": round(math.degrees(float(coef[0])), 2),
          "gain_deg_per_slider": round(math.degrees(float(coef[1])), 2),
          "rms_deg_before": round(float(np.sqrt(np.mean(err_before ** 2))), 2),
          "rms_deg_after": round(float(np.sqrt(np.mean(err_after ** 2))), 2),
      }
      print(
          f"  thumb_abd: RMS {fitted_params['thumb_abd_fit']['rms_deg_before']:5.2f}° -> "
          f"{fitted_params['thumb_abd_fit']['rms_deg_after']:5.2f}° | "
          f"offset={fitted_params['thumb_abd_fit']['offset_deg']:+.1f}°, gain={fitted_params['thumb_abd_fit']['gain_deg_per_slider']:.1f}°/1.0",
          flush=True,
      )

    # Fit thumb_flex (th2 tendon L_open, L_closed) — prioritize pure side-profile pose_4_thumb_profile!
    tf_recs = [r for r in extracted["thumb_flex"] if r["pose"] == "pose_4_thumb_profile" and r["dir"] == "close" and r["xor_iou"] >= 0.25]
    if len(tf_recs) < 2:
      tf_recs = [r for r in extracted["thumb_flex"] if r["xor_iou"] >= 0.20 and r["dir"] == "close"]
    if tf_recs:
      L0_th2, L1_th2 = float(HAND_OPEN_CTRL_MJ[6]), float(HAND_CLOSED_CTRL_MJ[6])

      def eval_th2(params: np.ndarray) -> np.ndarray:
        errs = []
        for r in tf_recs:
          s = float(r["slider"])
          ctrl = HAND_OPEN_CTRL_MJ.copy()
          ctrl[4] = float(r["abd_rad"])
          ctrl[5] = HAND_OPEN_CTRL_MJ[5] + min(s * 0.27, 0.27) * (HAND_CLOSED_CTRL_MJ[5] - HAND_OPEN_CTRL_MJ[5])
          ctrl[6] = (L0_th2 + float(params[0])) + s * ((L1_th2 + float(params[1])) - (L0_th2 + float(params[0])))
          q_eq = simulate_hand_equilibrium(m_fit, d_fit, q_ref_arm, ctrl, h_ids, n_steps=180)
          errs.append(math.degrees(float(q_eq[14])) - float(r["mcp_ip_deg"]))
        return np.asarray(errs, dtype=np.float64)

      rb = float(np.sqrt(np.mean(eval_th2(np.zeros(2)) ** 2)))
      res_th = optimize.least_squares(eval_th2, x0=np.zeros(2), bounds=([-0.015, -0.020], [0.015, 0.020]), diff_step=1e-3, max_nfev=35)
      ra = float(np.sqrt(np.mean(eval_th2(res_th.x) ** 2)))
      fitted_params["hand_open_ctrl_mj"][6] = round(L0_th2 + float(res_th.x[0]), 6)
      fitted_params["hand_closed_ctrl_mj"][6] = round(L1_th2 + float(res_th.x[1]), 6)
      fitted_params["per_digit_summary"]["thumb_flex"] = {
          "n_samples": len(tf_recs),
          "rms_deg_before": round(rb, 2),
          "rms_deg_after": round(ra, 2),
          "dL_open_mm": round(float(res_th.x[0]) * 1000.0, 2),
          "dL_closed_mm": round(float(res_th.x[1]) * 1000.0, 2),
          "mean_xor_iou": round(float(np.mean([r["xor_iou"] for r in tf_recs])), 3),
      }
      print(
          f"  thumb_flx: RMS {rb:5.2f}° -> {ra:5.2f}° | dL_open={res_th.x[0]*1000:+5.2f}mm dL_closed={res_th.x[1]*1000:+5.2f}mm (n={len(tf_recs)})",
          flush=True,
      )

    # Save extracted data + fitted calibration JSON
    out_fit = session_dir / "aero_hand_fit_result.json"
    out_fit.write_text(json.dumps({"fitted": fitted_params, "extracted": extracted}, indent=2) + "\n", encoding="utf-8")
    calib_cfg = REPO_ROOT / "config" / "aero_hand_calib.json"
    calib_cfg.write_text(json.dumps(fitted_params, indent=2) + "\n", encoding="utf-8")
    print(f"\n[OK] Saved fit report -> {out_fit} & calibration -> {calib_cfg}", flush=True)

    # -----------------------------------------------------------------------
    # Stage 3: Render BEFORE vs AFTER MuJoCo Overlays on Key Single-Finger & Coupled Grasps!
    # -----------------------------------------------------------------------
    ov_dir = session_dir / "verify_overlays"
    ov_dir.mkdir(parents=True, exist_ok=True)
    m_after = mujoco.MjModel.from_xml_path(str(xml_path))
    d_after = mujoco.MjData(m_after)
    for f_name, sp_info in fitted_params["finger_spring_scales"].items():
      sp_mcp_id = mujoco.mj_name2id(m_after, mujoco.mjtObj.mjOBJ_TENDON, FINGER_SPRING_NAMES[f_name][0])
      sp_dis_id = mujoco.mj_name2id(m_after, mujoco.mjtObj.mjOBJ_TENDON, FINGER_SPRING_NAMES[f_name][1])
      m_after.tendon_stiffness[sp_mcp_id] = float(sp_info["mcp_stiffness_new"])
      if "distal_stiffness_new" in sp_info:
        m_after.tendon_stiffness[sp_dis_id] = float(sp_info["distal_stiffness_new"])
    L0_cal = np.array(fitted_params["hand_open_ctrl_mj"], dtype=np.float64)
    L1_cal = np.array(fitted_params["hand_closed_ctrl_mj"], dtype=np.float64)

    def cal_sliders_to_ctrl(sl: list[float]) -> np.ndarray:
      s = clamp_hand_sliders(sl)
      c = L0_cal.copy()
      c[0] = L0_cal[0] + s[2] * (L1_cal[0] - L0_cal[0])
      c[1] = L0_cal[1] + s[3] * (L1_cal[1] - L0_cal[1])
      c[2] = L0_cal[2] + s[4] * (L1_cal[2] - L0_cal[2])
      c[3] = L0_cal[3] + s[5] * (L1_cal[3] - L0_cal[3])
      c[4] = L0_cal[4] + s[0] * (L1_cal[4] - L0_cal[4])
      s_cmc = min(float(s[1]) * 0.27, 0.27)
      c[5] = L0_cal[5] + s_cmc * (L1_cal[5] - L0_cal[5])
      c[6] = L0_cal[6] + s[1] * (L1_cal[6] - L0_cal[6])
      return c

    r_before = mujoco.Renderer(matcher.model, height=480, width=640)
    r_after = mujoco.Renderer(m_after, height=480, width=640)
    highlight_labels = {
        "index_close_65", "index_close_85", "middle_close_65", "ring_close_65", "pinky_close_65",
        "thumb_abd_close_74", "thumb_flex_close_45", "thumb_flex_close_65", "thumb_flex_close_85",
        "coupled_wrap_50", "coupled_wrap_80", "coupled_pinch_70", "coupled_wrap_65", "coupled_wrap_75",
    }
    for pose_block in manifest["poses"]:
      pname = pose_block["pose_name"]
      for st in pose_block["steps"]:
        if st["label"] not in highlight_labels:
          continue
        yam_q = np.asarray(st["yam_q"], dtype=np.float64)
        sl = st["sliders"]
        q_before = simulate_hand_equilibrium(matcher.model, matcher.data, yam_q, sliders_to_mj_hand_ctrl(sl), hand_act_ids)
        q_after = simulate_hand_equilibrium(m_after, d_after, yam_q, cal_sliders_to_ctrl(sl), h_ids)
        for cname in ("base_cam", "wrist_cam", "head_cam"):
          if cname not in st["cameras"]:
            continue
          real_rgb, _ = _load_rgb_depth(session_dir, st["cameras"][cname])
          ov_b = _render_overlay_pair(matcher.model, matcher.data, r_before, yam_q, q_before, cname, real_rgb)
          ov_a = _render_overlay_pair(m_after, d_after, r_after, yam_q, q_after, cname, real_rgb)
          strip = np.concatenate([real_rgb, ov_b, ov_a], axis=1)
          out_p = ov_dir / f"{pname}_{st['label']}_{cname}.png"
          Image.fromarray(strip).save(out_p)
    r_before.close()
    r_after.close()
    print(f"[DONE] Saved [Real | Default Sim | Calibrated Sim] overlays to {ov_dir}", flush=True)

  finally:
    matcher.close()


def main() -> None:
  p = argparse.ArgumentParser(description="Zero-marker multi-view Aero Hand tendon/spring calibration (Option A).")
  sub = p.add_subparsers(dest="cmd", required=True)

  p_dr = sub.add_parser("dry-run", help="CollisionGuard + synthetic self-test")
  p_dr.add_argument("--xml", type=Path, default=DRAGONBOT_V03_XML)
  p_dr.set_defaults(func=cmd_dry_run)

  p_cap = sub.add_parser("capture", help="Safe live 3-pose multi-view hand sweep")
  p_cap.add_argument("--xml", type=Path, default=DRAGONBOT_V03_XML)
  p_cap.add_argument("--out-dir", type=Path, default=REPO_ROOT / "logs" / "aero_hand_calib" / "session_v03")
  p_cap.add_argument("--max-vel", type=float, default=0.20)
  p_cap.add_argument("--bridge-port", type=int, default=18765)
  p_cap.add_argument("--camera-port", type=int, default=18775)
  p_cap.add_argument("--only-pose", type=str, default=None, help="Comma-separated pose names to run")
  p_cap.add_argument("--append", action="store_true", help="Merge captured poses into existing session.json")
  p_cap.set_defaults(func=cmd_capture)

  p_fit = sub.add_parser("fit", help="Run Option A render-and-compare extraction + tendon/spring sysid")
  p_fit.add_argument("--session-dir", type=Path, required=True)
  p_fit.add_argument("--xml", type=Path, default=None)
  p_fit.set_defaults(func=cmd_fit)

  args = p.parse_args()
  args.func(args)


if __name__ == "__main__":
  main()

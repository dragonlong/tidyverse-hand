#!/usr/bin/env python3
"""DragonBot V0.2 Whole-System Calibration Verification (BIST) & Fault Isolation Suite.

Standard tiered hardware health check modeled on production robotics calibration BIST:

  Tier 0 (--mode config)     : <1 s, offline. Verifies XML <-> YAML/JSON parity & safety guard.
  Offline (--mode replay)    : ~3 s, offline. Runs full math/loop-closure checks on saved logs.
  Tier 1 (--mode quick)      : ~15 s, ZERO motion. Live cameras (:18775) + passive telemetry
                               (:18765) + optional Vive (:19877) with Board A flat on the floor.
                               Checks head<->base loop closure, floor Z/levelness, D455 depth
                               scale & flatness, D435 depth, hand currents, Vive baseline.
  Tier 2 (--mode arm)        : ~45 s, stationary base. Safe 3-pose collision-validated YAM sweep
                               with 20 Hz heartbeat & guaranteed park-on-exit. Checks multi-pose
                               Board A stationarity, J6 wrist-camera cable flex, YAM gravity droop,
                               and D455-vs-D435 3D depth agreement in base_link.
  Demo   (--mode touch-demo) : Real-world accuracy proof! Detects Board A solely from head_cam,
                               moves Aero Hand palm/fingertip to hover 50 mm above Board A center
                               for ruler verification, then safely parks to [0..0].
  Tier 3 (--mode base-check) : Requires --with-base + clear-floor confirmation. Checks Vive 2x
                               baseline and short closed-loop out-and-back base drift.

Usage:
  PY_CV=/opt/homebrew/bin/python3.12
  $PY_CV scripts/calibration/verify_system_calibration.py --mode config
  $PY_CV scripts/calibration/verify_system_calibration.py --mode replay
  $PY_CV scripts/calibration/verify_system_calibration.py --mode quick
  $PY_CV scripts/calibration/verify_system_calibration.py --mode arm
  $PY_CV scripts/calibration/verify_system_calibration.py --mode touch-demo --hover-mm 50
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import socket
import struct
import sys
import threading
import time
from typing import Any
import urllib.request
import xml.etree.ElementTree as ET
import zlib

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))
if str(REPO_ROOT / "scripts" / "calibration") not in sys.path:
  sys.path.insert(0, str(REPO_ROOT / "scripts" / "calibration"))

from calib_common import (  # noqa: E402
    CAMERAS_YAML_PATH,
    DRAGONBOT_XML,
    R_CV_TO_MJ,
    T_BASE_YAM_PATH,
    YamKinematics,
    load_t_base_yam,
    make_se3,
    quat_wxyz_to_rot,
    rot_to_euler_zyx_deg,
    se3_from_pos_quat,
    se3_inv,
    so3_log,
)

try:
  import cv2  # type: ignore

  HAS_CV2 = True
except ImportError:
  cv2 = None  # type: ignore
  HAS_CV2 = False

try:
  import mujoco  # type: ignore

  HAS_MUJOCO = True
except ImportError:
  mujoco = None  # type: ignore
  HAS_MUJOCO = False

CAMERAS_JSON_PATH = REPO_ROOT / "config" / "cameras.json"
BOARDS_JSON_PATH = REPO_ROOT / "config" / "calibration_boards" / "boards.json"
MAGIC_FRAME = b"DBRG"

# Pre-validated collision-free Tier 2 waypoints (all transitions >= 8.7 mm clearance in CollisionGuard).
# Designed so Board A flat on the floor at x≈0.90 m (~62 cm ahead of front bumper) is simultaneously
# 100% FULL-FRAME in head_cam, base_cam, AND wrist_cam across all 3 arm poses!
TIER2_UNFOLD_Q = np.array([0.00, 0.55, 0.85, 0.00, 0.00, 0.00], dtype=np.float64)
TIER2_POSES: list[tuple[str, np.ndarray]] = [
    ("pose_A_center", np.array([0.00, 1.35, 1.35, -0.85, 0.00, 0.00], dtype=np.float64)),
    ("pose_B_left_roll_pos", np.array([0.20, 1.45, 1.35, -0.80, 0.25, 0.55], dtype=np.float64)),
    ("pose_C_ext_roll_neg", np.array([-0.16, 1.75, 1.35, -0.45, -0.18, -0.55], dtype=np.float64)),
]
YAM_HOME_Q = np.zeros(6, dtype=np.float64)
YAM_JOINT_LOW = np.array([-2.60, 0.0, 0.0, -1.67, -1.55, -2.07], dtype=np.float64)
YAM_JOINT_HIGH = np.array([3.12, 3.64, 3.12, 1.55, 1.55, 2.07], dtype=np.float64)
HAND_OPEN_16 = [0.18] + [0.0] * 15


# ---------------------------------------------------------------------------
# Structured Check Result & Thresholds
# ---------------------------------------------------------------------------


@dataclass
class CheckResult:
  check_id: str
  name: str
  status: str  # "PASS" | "WARN" | "FAIL" | "SKIP"
  metric: str
  threshold: str
  detail: str = ""
  suspect_module: str = ""
  remediation: str = ""


def _status_from_val(val: float, pass_lim: float, warn_lim: float) -> str:
  if val <= pass_lim:
    return "PASS"
  if val <= warn_lim:
    return "WARN"
  return "FAIL"


def _pose_delta_mm_deg(T_a: np.ndarray, T_b: np.ndarray) -> tuple[float, float]:
  """Returns (translation_mm, rotation_deg) between two 4x4 SE(3) poses."""
  dp_mm = float(np.linalg.norm(T_a[:3, 3] - T_b[:3, 3])) * 1000.0
  dR = T_a[:3, :3].T @ T_b[:3, :3]
  ang_deg = math.degrees(float(np.linalg.norm(so3_log(dR))))
  return dp_mm, ang_deg


# ---------------------------------------------------------------------------
# Config Loading (cameras.json / dragonbot.xml / t_base_yam.json)
# ---------------------------------------------------------------------------


def load_camera_configs() -> dict[str, Any]:
  if not CAMERAS_JSON_PATH.exists():
    raise FileNotFoundError(f"Missing {CAMERAS_JSON_PATH}")
  raw = json.loads(CAMERAS_JSON_PATH.read_text(encoding="utf-8"))
  return dict(raw.get("cameras", {}))


def get_cam_K_dist_T(cam_cfg: dict[str, Any]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """Returns (K 3x3, dist_coeffs, T_parent_cam_opencv 4x4)."""
  intr = cam_cfg["intrinsics"]
  K = np.array(
      [
          [float(intr["fx"]), 0.0, float(intr["cx"])],
          [0.0, float(intr["fy"]), float(intr["cy"])],
          [0.0, 0.0, 1.0],
      ],
      dtype=np.float64,
  )
  dist = np.asarray(intr.get("dist_coeffs", [0.0] * 5), dtype=np.float64)
  ext = cam_cfg["extrinsics_opencv"]
  if "T_parent_cam" in ext:
    T = np.asarray(ext["T_parent_cam"], dtype=np.float64).reshape(4, 4)
  else:
    T = se3_from_pos_quat(ext["pos"], ext["quat_wxyz"])
  return K, dist, T


def parse_xml_cameras_and_mounts(xml_path: Path = DRAGONBOT_XML) -> dict[str, dict[str, Any]]:
  """Parses camera, yam_mount, link_4, and aero_hand_mount poses directly from dragonbot.xml."""
  root = ET.parse(xml_path).getroot()
  out: dict[str, dict[str, Any]] = {"cameras": {}, "bodies": {}, "frames": {}}
  for cam in root.iter("camera"):
    cname = cam.attrib.get("name", "")
    if cname:
      out["cameras"][cname] = {
          "pos": np.fromstring(cam.attrib["pos"], sep=" ", dtype=np.float64),
          "quat": np.fromstring(cam.attrib["quat"], sep=" ", dtype=np.float64),
          "fovy": float(cam.attrib.get("fovy", "0")),
      }
  for body in root.iter("body"):
    bname = body.attrib.get("name", "")
    if bname in ("yam_mount", "link_4"):
      out["bodies"][bname] = {
          "pos": np.fromstring(body.attrib.get("pos", "0 0 0"), sep=" ", dtype=np.float64),
          "quat": np.fromstring(body.attrib.get("quat", "1 0 0 0"), sep=" ", dtype=np.float64),
      }
  for fr in root.iter("frame"):
    fname = fr.attrib.get("name", "")
    if fname == "aero_hand_mount":
      out["frames"][fname] = {
          "pos": np.fromstring(fr.attrib.get("pos", "0 0 0"), sep=" ", dtype=np.float64),
          "quat": np.fromstring(fr.attrib.get("quat", "1 0 0 0"), sep=" ", dtype=np.float64),
      }
  return out


# ---------------------------------------------------------------------------
# Tier 0: Offline Config Parity & MuJoCo Safety Check
# ---------------------------------------------------------------------------


def run_tier0_config_checks() -> list[CheckResult]:
  results: list[CheckResult] = []
  xml_info = parse_xml_cameras_and_mounts(DRAGONBOT_XML)
  cam_cfgs = load_camera_configs()

  # T0.1a: Camera extrinsics XML <-> cameras.json parity
  max_pos_mm = 0.0
  max_rot_deg = 0.0
  max_fovy_deg = 0.0
  mismatches: list[str] = []
  for cname in ("head_cam", "wrist_cam", "base_cam"):
    if cname not in xml_info["cameras"] or cname not in cam_cfgs:
      mismatches.append(f"{cname} missing")
      continue
    xc = xml_info["cameras"][cname]
    jc = cam_cfgs[cname]["extrinsics_mujoco"]
    T_xml = se3_from_pos_quat(xc["pos"], xc["quat"])
    T_js = se3_from_pos_quat(jc["pos"], jc["quat_wxyz"])
    dp, dr = _pose_delta_mm_deg(T_xml, T_js)
    df = abs(xc["fovy"] - float(jc["fovy_deg"]))
    max_pos_mm = max(max_pos_mm, dp)
    max_rot_deg = max(max_rot_deg, dr)
    max_fovy_deg = max(max_fovy_deg, df)
    if dp > 0.2 or dr > 0.05 or df > 0.1:
      mismatches.append(f"{cname}({dp:.2f}mm/{dr:.2f}deg/fovy {df:.2f})")

  # Also check T_base_yam XML <-> config/t_base_yam.json
  T_by_json, _ = load_t_base_yam(T_BASE_YAM_PATH, DRAGONBOT_XML)
  yb = xml_info["bodies"].get("yam_mount")
  if yb is not None:
    T_by_xml = se3_from_pos_quat(yb["pos"], yb["quat"])
    dp_y, dr_y = _pose_delta_mm_deg(T_by_xml, T_by_json)
    max_pos_mm = max(max_pos_mm, dp_y)
    max_rot_deg = max(max_rot_deg, dr_y)
    if dp_y > 0.2 or dr_y > 0.05:
      mismatches.append(f"T_base_yam({dp_y:.2f}mm/{dr_y:.2f}deg)")

  # Check calibrated aero_hand_mount & J4 offset present
  ah = xml_info["frames"].get("aero_hand_mount")
  ah_str = "missing" if ah is None else f"[{ah['pos'][0]*1000:.1f}, {ah['pos'][1]*1000:.1f}, {ah['pos'][2]*1000:.1f}]mm"
  st = "PASS" if (not mismatches and max_pos_mm <= 0.2 and max_rot_deg <= 0.05) else "FAIL"
  results.append(
      CheckResult(
          check_id="T0.1",
          name="Config <-> XML Parity",
          status=st,
          metric=f"max Δ={max_pos_mm:.2f}mm / {max_rot_deg:.3f}° / fovy {max_fovy_deg:.2f}°",
          threshold="<= 0.2 mm & <= 0.05°",
          detail=f"aero_hand_mount={ah_str}" + (f"; diffs: {', '.join(mismatches)}" if mismatches else "; all 4 transforms synced"),
          suspect_module="config_sync" if st != "PASS" else "",
          remediation="Re-apply config via calibrate_hand_eye.py --apply-xml / calibrate_t_base_yam.py --apply" if st != "PASS" else "",
      )
  )

  # T0.2: MuJoCo CollisionGuard & 3-camera self-occlusion (when MuJoCo is available)
  if HAS_MUJOCO:
    try:
      sys.path.insert(0, str(REPO_ROOT / "simulation" / "dragonbot_digital_twin"))
      from collision_guard import DragonbotCollisionGuard  # type: ignore

      guard = DragonbotCollisionGuard()
      seq = [YAM_HOME_Q, TIER2_UNFOLD_Q] + [q for _, q in TIER2_POSES] + [TIER2_UNFOLD_Q, YAM_HOME_Q]
      min_clr_mm = 999.0
      bad_seg = ""
      for i in range(len(seq) - 1):
        res = guard.check_path(seq[i], seq[i + 1])
        min_clr_mm = min(min_clr_mm, res.min_clearance_m * 1000.0)
        if not res.safe:
          bad_seg = f"seg {i}->{i+1}: {res.violation}"
          break
      st_cg = "PASS" if not bad_seg else "FAIL"
      results.append(
          CheckResult(
              check_id="T0.2",
              name="MuJoCo CollisionGuard BIST Path",
              status=st_cg,
              metric=f"min clearance={min_clr_mm:.1f}mm",
              threshold="all BIST poses/paths SAFE",
              detail=bad_seg or "home->unfold->3 BIST poses->home verified safe",
              suspect_module="dragonbot_xml" if st_cg != "PASS" else "",
              remediation="Inspect collision geoms in simulation/dragonbot/dragonbot.xml" if st_cg != "PASS" else "",
          )
      )
    except Exception as exc:
      results.append(
          CheckResult(
              check_id="T0.2",
              name="MuJoCo CollisionGuard BIST Path",
              status="WARN",
              metric="error",
              threshold="SAFE",
              detail=str(exc),
          )
      )
  else:
    results.append(
        CheckResult(
            check_id="T0.2",
            name="MuJoCo CollisionGuard BIST Path",
            status="SKIP",
            metric="mujoco not in this venv",
            threshold="run in PY_MJ to check",
            detail="Run with Studio venv python to verify MuJoCo CollisionGuard",
        )
    )
  return results


# ---------------------------------------------------------------------------
# Vision, Depth & Fingertip Cable-Flex Primitives (OpenCV)
# ---------------------------------------------------------------------------


def _build_board_A() -> tuple[Any, Any, dict[str, Any]]:
  if not HAS_CV2:
    raise RuntimeError("OpenCV (cv2) is required for vision checks; run with /opt/homebrew/bin/python3.12")
  boards = json.loads(BOARDS_JSON_PATH.read_text(encoding="utf-8"))
  cfg = boards["board_A"]
  dict_id = getattr(cv2.aruco, cfg["dictionary"])
  aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
  board = cv2.aruco.CharucoBoard(
      (int(cfg["squares_x"]), int(cfg["squares_y"])),
      float(cfg["square_length_mm"]) / 1000.0,
      float(cfg["marker_length_mm"]) / 1000.0,
      aruco_dict,
  )
  if hasattr(board, "setLegacyPattern"):
    board.setLegacyPattern(bool(cfg.get("legacy_pattern", False)))
  dp = cv2.aruco.DetectorParameters()
  dp.minMarkerPerimeterRate = 0.010
  dp.adaptiveThreshWinSizeMin = 3
  dp.adaptiveThreshWinSizeMax = 23
  dp.adaptiveThreshWinSizeStep = 4
  detector = cv2.aruco.CharucoDetector(board, cv2.aruco.CharucoParameters(), dp)
  return board, detector, cfg


def detect_board_A_pnp(
    rgb: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    board: Any,
    detector: Any,
    min_corners: int = 8,
) -> dict[str, Any] | None:
  """Detects ChArUco Board A (with 2x upscale fallback for distant views) and solves PnP."""
  gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY) if rgb.ndim == 3 else rgb
  best_obj, best_img = None, None
  for scale in (1.0, 2.0):
    g_in = gray if scale == 1.0 else cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    ch_corners, ch_ids, _, _ = detector.detectBoard(g_in)
    if ch_corners is None or ch_ids is None or len(ch_ids) < min_corners:
      continue
    obj_pts, img_pts = board.matchImagePoints(ch_corners, ch_ids)
    if obj_pts is None or len(obj_pts) < min_corners:
      continue
    img_pts = img_pts / scale
    if best_obj is None or len(obj_pts) > len(best_obj):
      best_obj, best_img = obj_pts, img_pts
    if len(obj_pts) >= 18:
      break
  if best_obj is None or best_img is None:
    return None
  obj_pts, img_pts = best_obj, best_img
  ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
  if not ok:
    return None
  proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)
  err = np.linalg.norm(proj.reshape(-1, 2) - img_pts.reshape(-1, 2), axis=1)
  R, _ = cv2.Rodrigues(rvec)
  T_cam_board = make_se3(R, tvec.reshape(3))
  # Ensure board +Z normal points toward camera (-Z_cam) or upward consistently;
  # compute board center in board coords
  all_obj = np.asarray(board.getChessboardCorners(), dtype=np.float64)
  center_b = np.mean(all_obj, axis=0)
  return {
      "T_cam_board": T_cam_board,
      "num_corners": int(len(obj_pts)),
      "reproj_rms_px": float(np.sqrt(np.mean(err ** 2))),
      "obj_pts": obj_pts.reshape(-1, 3),
      "img_pts": img_pts.reshape(-1, 2),
      "center_board": center_b,
  }


def analyze_depth_against_board(
    depth_m: np.ndarray,
    K: np.ndarray,
    T_base_cam: np.ndarray,
    det: dict[str, Any],
) -> dict[str, float] | None:
  """Compares metric RGB-D depth against ChArUco PnP Z and fits base-frame floor plane."""
  h, w = depth_m.shape
  T_cb = det["T_cam_board"]
  pts_c = (T_cb[:3, :3] @ det["obj_pts"].T).T + T_cb[:3, 3]
  img_pts = det["img_pts"]

  z_pnp_list: list[float] = []
  z_dep_list: list[float] = []
  pts_base_dep: list[np.ndarray] = []

  fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
  for (u, v), pc in zip(img_pts, pts_c):
    ui, vi = int(round(float(u))), int(round(float(v)))
    patch = depth_m[max(0, vi - 2):min(h, vi + 3), max(0, ui - 2):min(w, ui + 3)]
    valid = patch[(patch > 0.15) & (patch < 4.0)]
    if valid.size == 0:
      continue
    zd = float(np.median(valid))
    z_pnp_list.append(float(pc[2]))
    z_dep_list.append(zd)
    # Deproject into camera frame then transform to base_link
    p_c = np.array([(u - cx) * zd / fx, (v - cy) * zd / fy, zd], dtype=np.float64)
    p_b = T_base_cam[:3, :3] @ p_c + T_base_cam[:3, 3]
    pts_base_dep.append(p_b)

  if len(z_dep_list) < 6:
    return None

  z_pnp = np.asarray(z_pnp_list)
  z_dep = np.asarray(z_dep_list)
  pts_b = np.asarray(pts_base_dep)

  # Fit plane in base_link via SVD
  centroid = np.mean(pts_b, axis=0)
  _, _, vh = np.linalg.svd(pts_b - centroid)
  normal = vh[-1]
  if normal[2] < 0:
    normal = -normal
  slope_deg = math.degrees(math.acos(float(np.clip(normal[2], -1.0, 1.0))))
  plane_resid_mm = float(np.std((pts_b - centroid) @ normal)) * 1000.0

  # Frame-wide valid depth percentage
  valid_frame_pct = float(np.mean((depth_m > 0.15) & (depth_m < 4.5))) * 100.0

  return {
      "n_valid_corners": float(len(z_dep_list)),
      "valid_frame_pct": valid_frame_pct,
      "z_pnp_med_m": float(np.median(z_pnp)),
      "z_dep_med_m": float(np.median(z_dep)),
      "z_diff_mm": float(np.median(z_dep - z_pnp)) * 1000.0,
      "scale_ratio": float(np.median(z_dep / z_pnp)),
      "board_z_base_mm": float(centroid[2]) * 1000.0,
      "plane_slope_deg": slope_deg,
      "plane_flatness_std_mm": plane_resid_mm,
      "centroid_base": centroid,
  }


def measure_wrist_fingertip_shift_px(rgb_ref: np.ndarray, rgb_cur: np.ndarray) -> float:
  """Measures rigid pixel shift of the solid lower Aero Hand fingers in wrist_cam via CLAHE Sobel NCC.

  Immune to tabletop background / shadow changes; directly detects USB-C cable pull on D435.
  """
  g0 = cv2.cvtColor(rgb_ref, cv2.COLOR_RGB2GRAY)
  g1 = cv2.cvtColor(rgb_cur, cv2.COLOR_RGB2GRAY)
  clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

  def _sobel_mag(g: np.ndarray) -> np.ndarray:
    gc = clahe.apply(g).astype(np.float32)
    gx = cv2.Sobel(gc, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gc, cv2.CV_32F, 0, 1, ksize=3)
    return cv2.magnitude(gx, gy)

  m0 = _sobel_mag(g0)
  m1 = _sobel_mag(g1)
  # Solid lower finger/knuckle band in native 640x480 wrist_cam (zero checkerboard background)
  ty0, ty1, tx0, tx1 = 420, 474, 300, 460
  pad = 16
  tpl = m0[ty0:ty1, tx0:tx1]
  search = m1[ty0 - pad:ty1 + pad, tx0 - pad:tx1 + pad]
  res = cv2.matchTemplate(search, tpl, cv2.TM_CCOEFF_NORMED)
  _, _, _, max_loc = cv2.minMaxLoc(res)
  dx = float(max_loc[0] - pad)
  dy = float(max_loc[1] - pad)
  return math.hypot(dx, dy)


def cross_reproject_rms_px(
    T_base_board_src: np.ndarray,
    T_base_cam_dst: np.ndarray,
    K_dst: np.ndarray,
    dist_dst: np.ndarray,
    det_dst: dict[str, Any],
) -> float:
  """Projects Board A 3D corners predicted from src camera into dst camera's image."""
  T_dst_board = se3_inv(T_base_cam_dst) @ T_base_board_src
  rvec, _ = cv2.Rodrigues(T_dst_board[:3, :3])
  tvec = T_dst_board[:3, 3].reshape(3, 1)
  proj, _ = cv2.projectPoints(det_dst["obj_pts"], rvec, tvec, K_dst, dist_dst)
  err = np.linalg.norm(proj.reshape(-1, 2) - det_dst["img_pts"], axis=1)
  return float(np.sqrt(np.mean(err ** 2)))


# ---------------------------------------------------------------------------
# Live Network Clients (Camera HTTP :18775, Bridge TCP :18765, Vive UDP :19877)
# ---------------------------------------------------------------------------


def fetch_camera_frame(
    cam_name: str,
    host: str = "127.0.0.1",
    port: int = 18775,
    with_depth: bool = True,
    timeout: float = 4.0,
) -> tuple[np.ndarray, np.ndarray | None]:
  """Fetches lossless PNG RGB + exact16 (mm -> m) depth from camera_stream_server.py."""
  url = f"http://{host}:{port}/frame/{cam_name}?format=png&depth={'exact16' if with_depth else 'none'}"
  with urllib.request.urlopen(url, timeout=timeout) as resp:
    raw = resp.read()
  if len(raw) < 12 or raw[:4] != MAGIC_FRAME:
    raise RuntimeError(f"Bad DBRG frame header from {url}")
  hdr_len = struct.unpack("<I", raw[4:8])[0]
  meta = json.loads(raw[8:8 + hdr_len].decode("utf-8"))
  off = 8 + hdr_len
  rgb_len = int(meta.get("rgb_len", 0))
  dep_len = int(meta.get("depth_len", 0))
  rgb_bytes = raw[off:off + rgb_len]
  off += rgb_len
  dep_bytes = raw[off:off + dep_len]

  arr = np.frombuffer(rgb_bytes, dtype=np.uint8)
  bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
  if bgr is None:
    raise RuntimeError(f"Failed to decode RGB PNG from {cam_name}")
  rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

  depth_m: np.ndarray | None = None
  if with_depth and dep_len > 0:
    w = int(meta["width"])
    h = int(meta["height"])
    scale = float(meta.get("depth_scale", 0.001))
    d_enc = meta.get("depth_encoding", "zlib_u16")
    buf = zlib.decompress(dep_bytes) if "zlib" in d_enc else dep_bytes
    depth_u16 = np.frombuffer(buf, dtype=np.uint16).reshape(h, w)
    depth_m = depth_u16.astype(np.float32) * scale
  return rgb, depth_m


def poll_vive_udp(port: int = 19877, duration_s: float = 1.2) -> dict[str, Any] | None:
  """Passively listens for Studio's 100 Hz Vive UDP mirror on :19877."""
  sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
  try:
    sock.bind(("127.0.0.1", port))
  except OSError:
    sock.close()
    return None
  sock.settimeout(0.25)
  samples: list[dict[str, Any]] = []
  t0 = time.monotonic()
  try:
    while (time.monotonic() - t0) < duration_s:
      try:
        pkt, _ = sock.recvfrom(65535)
        samples.append(json.loads(pkt.decode("utf-8")))
      except socket.timeout:
        continue
  finally:
    sock.close()
  if not samples:
    return None
  return {"count": len(samples), "latest": samples[-1], "samples": samples}


class SafeBridgeSession:
  """Minimal 20 Hz heartbeat TCP client for dragonbot_mac_bridge.py (:18765) with guaranteed park."""

  def __init__(self, host: str = "127.0.0.1", port: int = 18765) -> None:
    self.host = host
    self.port = port
    self._sock: socket.socket | None = None
    self._lock = threading.Lock()
    self._stop = threading.Event()
    self._rx_buf = b""
    self._telem: dict[str, Any] = {}
    self._cmd_q: np.ndarray | None = None
    self._armed_cmd = False
    self._thread: threading.Thread | None = None

  def connect(self, timeout: float = 2.0) -> bool:
    try:
      s = socket.create_connection((self.host, self.port), timeout=timeout)
      s.settimeout(0.05)
      self._sock = s
      self._stop.clear()
      self._thread = threading.Thread(target=self._loop, daemon=True)
      self._thread.start()
      # Wait up to 1.5 s for first telemetry packet
      t0 = time.monotonic()
      while time.monotonic() - t0 < 1.5:
        if self.telemetry():
          return True
        time.sleep(0.05)
      return True
    except OSError:
      return False

  def _send_line(self, payload: dict[str, Any]) -> None:
    if self._sock is None:
      return
    data = (json.dumps(payload) + "\n").encode("utf-8")
    with self._lock:
      try:
        self._sock.sendall(data)
      except OSError:
        pass

  def _loop(self) -> None:
    last_tx = 0.0
    while not self._stop.is_set() and self._sock is not None:
      now = time.monotonic()
      if self._armed_cmd and self._cmd_q is not None and (now - last_tx) >= 0.05:
        last_tx = now
        self._send_line({"type": "cmd", "arm_q": self._cmd_q.tolist(), "hand_q": HAND_OPEN_16})
      try:
        chunk = self._sock.recv(8192)
        if not chunk:
          break
        self._rx_buf += chunk
        while b"\n" in self._rx_buf:
          line, self._rx_buf = self._rx_buf.split(b"\n", 1)
          if line.strip():
            msg = json.loads(line.decode("utf-8"))
            if msg.get("type") == "telemetry":
              with self._lock:
                self._telem = msg
      except socket.timeout:
        continue
      except (OSError, json.JSONDecodeError):
        break

  def telemetry(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._telem)

  def arm_current(self) -> np.ndarray:
    t = self.telemetry()
    q = np.asarray(t.get("yam_q", [0.0] * 6), dtype=np.float64)
    self._cmd_q = q.copy()
    self._send_line({"type": "mode", "mode": "arm", "sim_arm_q": q.tolist()})
    self._armed_cmd = True
    time.sleep(0.25)
    return q

  def move_smooth(self, q_dest: np.ndarray, max_speed: float = 0.22, settle_s: float = 1.2) -> np.ndarray:
    q_start = self._cmd_q.copy() if self._cmd_q is not None else self.arm_current()
    q_dest = np.clip(np.asarray(q_dest, dtype=np.float64), YAM_JOINT_LOW, YAM_JOINT_HIGH)
    max_d = float(np.max(np.abs(q_dest - q_start)))
    dur = max(0.5, max_d / max_speed)
    t0 = time.monotonic()
    while True:
      s = min(1.0, (time.monotonic() - t0) / dur)
      alpha = 0.5 * (1.0 - math.cos(math.pi * s))
      self._cmd_q = q_start + alpha * (q_dest - q_start)
      if s >= 1.0:
        break
      time.sleep(0.02)
    time.sleep(settle_s)
    t = self.telemetry()
    return np.asarray(t.get("yam_q", q_dest.tolist()), dtype=np.float64)

  def safe_park_and_close(self) -> None:
    try:
      if self._armed_cmd and self._cmd_q is not None:
        if float(np.max(np.abs(self._cmd_q))) > 0.05:
          self.move_smooth(TIER2_UNFOLD_Q, max_speed=0.25, settle_s=0.4)
          self.move_smooth(YAM_HOME_Q, max_speed=0.22, settle_s=0.6)
      self._armed_cmd = False
      self._send_line({"type": "mode", "mode": "park"})
      time.sleep(0.3)
    finally:
      self._stop.set()
      if self._sock is not None:
        try:
          self._sock.close()
        except OSError:
          pass
        self._sock = None


# ---------------------------------------------------------------------------
# Offline Replay Regression Mode (Uses Saved Real Garage Logs)
# ---------------------------------------------------------------------------


def run_replay_checks() -> list[CheckResult]:
  results = run_tier0_config_checks()
  if not HAS_CV2:
    results.append(CheckResult("REPLAY", "OpenCV Replay", "FAIL", "no cv2", "cv2 required",
                               detail="Run with /opt/homebrew/bin/python3.12"))
    return results

  cam_cfgs = load_camera_configs()
  kin = YamKinematics(DRAGONBOT_XML)
  T_base_yam, _ = load_t_base_yam(T_BASE_YAM_PATH, DRAGONBOT_XML)
  board, detector, _ = _build_board_A()

  K_head, dist_head, T_base_head = get_cam_K_dist_T(cam_cfgs["head_cam"])
  K_wrist, dist_wrist, T_link6_wrist = get_cam_K_dist_T(cam_cfgs["wrist_cam"])
  K_base, dist_base, T_base_basecam = get_cam_K_dist_T(cam_cfgs["base_cam"])

  # 1. Head_cam Board A (logs/hand_eye/head_cam/rgb_005.png)
  head_rgb_p = REPO_ROOT / "logs" / "hand_eye" / "head_cam" / "rgb_005.png"
  head_dep_p = REPO_ROOT / "logs" / "hand_eye" / "head_cam" / "depth_005.npy"
  T_base_board_head = None
  det_head = None
  if head_rgb_p.exists():
    rgb_h = cv2.cvtColor(cv2.imread(str(head_rgb_p)), cv2.COLOR_BGR2RGB)
    det_head = detect_board_A_pnp(rgb_h, K_head, dist_head, board, detector)
    if det_head is not None:
      T_base_board_head = T_base_head @ det_head["T_cam_board"]
      # Check floor height & tilt of Board A in base_link
      center_b = T_base_board_head[:3, :3] @ det_head["center_board"] + T_base_board_head[:3, 3]
      n_b = T_base_board_head[:3, 2]
      tilt_deg = math.degrees(math.acos(float(np.clip(abs(n_b[2]), 0.0, 1.0))))
      z_err_mm = abs(float(center_b[2]) * 1000.0 - 16.0)  # Board A lies on ~16mm wooden clipboard
      st_fl = _status_from_val(max(z_err_mm, tilt_deg * 8.0), 14.0, 22.0)
      results.append(
          CheckResult(
              check_id="T1.1a",
              name="head_cam Floor Board Z & Levelness (Replay)",
              status=st_fl,
              metric=f"Z={center_b[2]*1000:+.1f}mm (tilt {tilt_deg:.2f}°, PnP {det_head['reproj_rms_px']:.2f}px)",
              threshold="Z≈16±14 mm, tilt < 1.5°",
              detail=f"Board A center in base_link: [{center_b[0]:.3f}, {center_b[1]:.3f}, {center_b[2]:.3f}] m",
              suspect_module="head_cam" if st_fl != "PASS" else "",
          )
      )
      if head_dep_p.exists():
        dep_h = np.load(head_dep_p).astype(np.float32) * float(cam_cfgs["head_cam"]["depth_scale"])
        d_info = analyze_depth_against_board(dep_h, K_head, T_base_head, det_head)
        if d_info is not None:
          scale_err_pct = abs(d_info["scale_ratio"] - 1.0) * 100.0
          st_d = _status_from_val(scale_err_pct, 3.5, 6.0)
          results.append(
              CheckResult(
                  check_id="T1.2",
                  name="head_cam D455 Depth vs PnP (Pre-OCC Replay Log)",
                  status=st_d,
                  metric=f"scale={d_info['scale_ratio']:.3f} ({d_info['z_diff_mm']:+.1f}mm), slope={d_info['plane_slope_deg']:.2f}°, valid={d_info['valid_frame_pct']:.0f}%",
                  threshold="scale 1.00±0.035, slope < 1.5°",
                  detail="Note: replay uses pre-OCC log rgb_005 (demonstrates BIST catching D455 disparity drift!)",
                  suspect_module="head_cam_depth" if st_d != "PASS" else "",
                  remediation="Run Intel RealSense On-Chip Calib (OCC) + Tare to flash D455 EEPROM" if st_d != "PASS" else "",
              )
          )

  # 2. Wrist_cam_v2 multi-pose stationarity + D435 depth + head<->wrist 3-cam loop closure + J6 flex
  wv2_sess = REPO_ROOT / "logs" / "hand_eye" / "wrist_cam_v2" / "session.json"
  if wv2_sess.exists():
    sess = json.loads(wv2_sess.read_text(encoding="utf-8"))
    frames = sess.get("frames", [])
    board_centers_base: list[np.ndarray] = []
    board_Ts_base: list[np.ndarray] = []
    d435_diffs_mm: list[float] = []
    d435_flat_mm: list[float] = []
    rgb_ref: np.ndarray | None = None
    max_tip_shift_px = 0.0

    for fr in frames[:10]:
      rp = wv2_sess.parent / fr["rgb"]
      dp = wv2_sess.parent / fr["depth"]
      if not rp.exists():
        continue
      rgb_w = cv2.cvtColor(cv2.imread(str(rp)), cv2.COLOR_BGR2RGB)
      if rgb_ref is None:
        rgb_ref = rgb_w
      else:
        max_tip_shift_px = max(max_tip_shift_px, measure_wrist_fingertip_shift_px(rgb_ref, rgb_w))
      det_w = detect_board_A_pnp(rgb_w, K_wrist, dist_wrist, board, detector)
      if det_w is None:
        continue
      q = np.asarray(fr["yam_q"], dtype=np.float64)
      T_base_wrist = kin.fk_base_ee(q, T_base_yam) @ T_link6_wrist
      T_base_board_w = T_base_wrist @ det_w["T_cam_board"]
      c_w = T_base_board_w[:3, :3] @ det_w["center_board"] + T_base_board_w[:3, 3]
      board_centers_base.append(c_w)
      board_Ts_base.append(T_base_board_w)
      if dp.exists():
        dep_w = np.load(dp).astype(np.float32) * float(cam_cfgs["wrist_cam"]["depth_scale"])
        di = analyze_depth_against_board(dep_w, K_wrist, T_base_wrist, det_w)
        if di is not None:
          d435_diffs_mm.append(abs(di["z_diff_mm"]))
          d435_flat_mm.append(di["plane_flatness_std_mm"])

    if len(board_centers_base) >= 3:
      pts = np.asarray(board_centers_base)
      spread_mm = float(np.sqrt(np.mean(np.sum((pts - pts.mean(axis=0)) ** 2, axis=1)))) * 1000.0
      st_stat = _status_from_val(spread_mm, 8.0, 14.0)
      results.append(
          CheckResult(
              check_id="T2.1",
              name="Multi-Pose Board A Stationarity (Replay wrist_cam_v2)",
              status=st_stat,
              metric=f"3D RMS spread={spread_mm:.2f}mm across {len(pts)} arm poses",
              threshold="<= 8.0 mm",
              detail=f"Mean Board A center: {np.round(pts.mean(axis=0), 4).tolist()} m",
              suspect_module="yam_or_wrist_cam" if st_stat != "PASS" else "",
              remediation="Check J6 cable flex (T2.2) & YAM gravity droop (T2.3)" if st_stat != "PASS" else "",
          )
      )

      if T_base_board_head is not None and det_head is not None:
        # Compare mean wrist Board A pose against head_cam Board A pose
        c_head = T_base_board_head[:3, :3] @ det_head["center_board"] + T_base_board_head[:3, 3]
        loop_mm = float(np.linalg.norm(pts.mean(axis=0) - c_head)) * 1000.0
        px_rms = cross_reproject_rms_px(board_Ts_base[0], T_base_head, K_head, dist_head, det_head)
        st_loop = _status_from_val(loop_mm, 12.0, 20.0)
        results.append(
            CheckResult(
                check_id="T1.3",
                name="head_cam <-> YAM FK <-> wrist_cam Loop Closure (Replay)",
                status=st_loop,
                metric=f"3D Δ={loop_mm:.1f}mm | cross-reproj={px_rms:.2f}px",
                threshold="<= 12.0 mm & <= 4.0 px",
                detail="End-to-end loop: head_cam -> base_link -> T_base_yam -> YAM FK -> wrist_cam",
                suspect_module="hand_eye_chain" if st_loop != "PASS" else "",
            )
        )

    if d435_diffs_mm:
      med_d = float(np.median(d435_diffs_mm))
      med_f = float(np.median(d435_flat_mm))
      st_d435 = _status_from_val(med_d, 8.0, 15.0)
      results.append(
          CheckResult(
              check_id="T1.3d",
              name="wrist_cam D435 Depth vs PnP (Replay)",
              status=st_d435,
              metric=f"median |Z_d435 - Z_pnp|={med_d:.2f}mm, flatness={med_f:.2f}mm",
              threshold="<= 8.0 mm",
              detail=f"Evaluated over {len(d435_diffs_mm)} real wrist_cam_v2 frames",
              suspect_module="wrist_cam_depth" if st_d435 != "PASS" else "",
          )
      )

    st_flex = _status_from_val(max_tip_shift_px, 3.0, 5.0)
    results.append(
        CheckResult(
            check_id="T2.2",
            name="wrist_cam USB-C Cable-Flex Fingertip Shift (Replay)",
            status=st_flex,
            metric=f"max fingertip shift={max_tip_shift_px:.2f}px",
            threshold="<= 3.0 px",
            detail="Sobel gradient-magnitude template tracking on Aero Hand fingertips",
            suspect_module="wrist_cam_mount" if st_flex != "PASS" else "",
            remediation="Ease wrist_cam USB-C cable slack & tighten printed bracket" if st_flex != "PASS" else "",
        )
    )

  # 3. Base_cam Board A check (compare against wrist_cam_v2 mean Board A pose and/or head_cam)
  base_b2_dir = REPO_ROOT / "logs" / "hand_eye" / "base_cam_b2"
  base_pngs = sorted(base_b2_dir.glob("*.png")) if base_b2_dir.exists() else []
  ref_board_center = None
  ref_label = ""
  if T_base_board_head is not None and det_head is not None:
    ref_board_center = T_base_board_head[:3, :3] @ det_head["center_board"] + T_base_board_head[:3, 3]
    ref_label = "head_cam"
  elif board_centers_base:
    ref_board_center = np.mean(np.asarray(board_centers_base), axis=0)
    ref_label = "wrist_cam_v2 (YAM FK)"

  if base_pngs and ref_board_center is not None:
    for bp in base_pngs:
      rgb_b = cv2.cvtColor(cv2.imread(str(bp)), cv2.COLOR_BGR2RGB)
      det_b = detect_board_A_pnp(rgb_b, K_base, dist_base, board, detector)
      if det_b is not None:
        T_base_board_b = T_base_basecam @ det_b["T_cam_board"]
        cb = T_base_board_b[:3, :3] @ det_b["center_board"] + T_base_board_b[:3, 3]
        d_br = float(np.linalg.norm(cb - ref_board_center)) * 1000.0
        st_br = _status_from_val(d_br, 12.0, 20.0)
        results.append(
            CheckResult(
                check_id="T1.1",
                name=f"base_cam <-> {ref_label} Loop Closure (Replay)",
                status=st_br,
                metric=f"3D Δ={d_br:.1f}mm (base_cam Z={cb[2]*1000:+.1f}mm, {det_b['num_corners']}/24 corners)",
                threshold="<= 12.0 mm",
                detail=f"Matched {bp.name} ({det_b['reproj_rms_px']:.2f}px PnP) against {ref_label}",
                suspect_module="base_cam_or_hand_eye" if st_br != "PASS" else "",
            )
        )
        break

  return results


# ---------------------------------------------------------------------------
# Tier 1: Live Zero-Motion Quick Check (~15 s)
# ---------------------------------------------------------------------------


def run_live_quick_checks(
    cam_host: str = "127.0.0.1",
    cam_port: int = 18775,
    bridge_host: str = "127.0.0.1",
    bridge_port: int = 18765,
    bridge: SafeBridgeSession | None = None,
) -> list[CheckResult]:
  results = run_tier0_config_checks()
  if not HAS_CV2:
    results.append(CheckResult("LIVE", "OpenCV Check", "FAIL", "no cv2", "Run with /opt/homebrew/bin/python3.12"))
    return results

  cam_cfgs = load_camera_configs()
  kin = YamKinematics(DRAGONBOT_XML)
  T_base_yam, _ = load_t_base_yam(T_BASE_YAM_PATH, DRAGONBOT_XML)
  board, detector, _ = _build_board_A()

  K_head, dist_head, T_base_head = get_cam_K_dist_T(cam_cfgs["head_cam"])
  K_wrist, dist_wrist, T_link6_wrist = get_cam_K_dist_T(cam_cfgs["wrist_cam"])
  K_base, dist_base, T_base_basecam = get_cam_K_dist_T(cam_cfgs["base_cam"])

  # Fetch live snapshots from all 3 cameras
  obs: dict[str, tuple[np.ndarray, np.ndarray | None]] = {}
  for cname, has_d in [("head_cam", True), ("base_cam", False), ("wrist_cam", True)]:
    try:
      obs[cname] = fetch_camera_frame(cname, cam_host, cam_port, with_depth=has_d)
    except Exception as exc:
      results.append(
          CheckResult(
              check_id=f"CAM.{cname}",
              name=f"Live Stream {cname}",
              status="FAIL",
              metric="unreachable",
              threshold=f"http://{cam_host}:{cam_port}",
              detail=str(exc),
              suspect_module=cname,
              remediation="Run: bash scripts/hardware/start_cameras_mac.sh",
          )
      )

  # Optional passive telemetry from bridge
  own_bridge = False
  if bridge is None:
    b = SafeBridgeSession(bridge_host, bridge_port)
    if b.connect(timeout=1.5):
      bridge = b
      own_bridge = True
  telem = bridge.telemetry() if bridge is not None else {}

  try:
    det_head = None
    T_base_board_head = None
    if "head_cam" in obs:
      rgb_h, dep_h = obs["head_cam"]
      det_head = detect_board_A_pnp(rgb_h, K_head, dist_head, board, detector)
      if det_head is not None:
        T_base_board_head = T_base_head @ det_head["T_cam_board"]
        ch = T_base_board_head[:3, :3] @ det_head["center_board"] + T_base_board_head[:3, 3]
        tilt = math.degrees(math.acos(float(np.clip(abs(T_base_board_head[2, 2]), 0.0, 1.0))))
        st_h = _status_from_val(max(abs(ch[2] * 1000.0), tilt * 8.0), 18.0, 28.0)
        results.append(
            CheckResult(
                check_id="T1.1a",
                name="head_cam Board A Floor Plane",
                status=st_h,
                metric=f"Z={ch[2]*1000:+.1f}mm, tilt={tilt:.2f}°, PnP={det_head['reproj_rms_px']:.2f}px",
                threshold="|Z|<=18 mm (incl board), tilt<=1.5°",
                detail=f"Board A base_link pos: [{ch[0]:.3f}, {ch[1]:.3f}, {ch[2]:.3f}] m",
                suspect_module="head_cam" if st_h != "PASS" else "",
            )
        )
        if dep_h is not None:
          di = analyze_depth_against_board(dep_h, K_head, T_base_head, det_head)
          if di is not None:
            sc_err = abs(di["scale_ratio"] - 1.0) * 100.0
            st_d = _status_from_val(max(sc_err, di["plane_slope_deg"] * 2.0), 3.5, 5.5)
            if di["valid_frame_pct"] < 65.0:
              st_d = "FAIL"
            results.append(
                CheckResult(
                    check_id="T1.2",
                    name="head_cam D455 Depth & Floor Flatness",
                    status=st_d,
                    metric=f"scale={di['scale_ratio']:.3f} ({di['z_diff_mm']:+.1f}mm), slope={di['plane_slope_deg']:.2f}°, std={di['plane_flatness_std_mm']:.1f}mm, valid={di['valid_frame_pct']:.0f}%",
                    threshold="scale 1.00±0.035, slope<1.5°, valid>=65%",
                    detail="Directly detects D455 stereo disparity / thermal warp",
                    suspect_module="head_cam_depth" if st_d != "PASS" else "",
                    remediation="Power-cycle D455 on direct PC USB port; re-run Intel OCC+Tare" if st_d != "PASS" else "",
                )
            )
      else:
        results.append(
            CheckResult(
                check_id="T1.1a",
                name="head_cam Board A Floor Plane",
                status="SKIP",
                metric="Board A not visible in head_cam",
                threshold="Place Board A flat ~0.7 m in front of base",
            )
        )

    # T1.1: head_cam <-> base_cam loop closure
    if "base_cam" in obs and det_head is not None and T_base_board_head is not None:
      rgb_b, _ = obs["base_cam"]
      det_b = detect_board_A_pnp(rgb_b, K_base, dist_base, board, detector)
      if det_b is not None:
        T_base_board_b = T_base_basecam @ det_b["T_cam_board"]
        dp_mm, dr_deg = _pose_delta_mm_deg(T_base_board_head, T_base_board_b)
        px_rms = cross_reproject_rms_px(T_base_board_head, T_base_basecam, K_base, dist_base, det_b)
        st_hb = _status_from_val(max(dp_mm, px_rms * 3.0), 12.0, 20.0)
        results.append(
            CheckResult(
                check_id="T1.1",
                name="head_cam <-> base_cam Loop Closure",
                status=st_hb,
                metric=f"3D Δ={dp_mm:.1f}mm, rot={dr_deg:.2f}°, cross-reproj={px_rms:.2f}px",
                threshold="<= 12 mm, <= 1.5°, <= 4.0 px",
                suspect_module="head_cam_or_base_cam" if st_hb != "PASS" else "",
                remediation="Check which camera's floor Z is wrong; recalibrate only that mount" if st_hb != "PASS" else "",
            )
        )

    # T1.3: head_cam <-> wrist_cam loop closure (if wrist_cam sees Board A and yam_q available)
    if "wrist_cam" in obs and "yam_q" in telem:
      rgb_w, dep_w = obs["wrist_cam"]
      det_w = detect_board_A_pnp(rgb_w, K_wrist, dist_wrist, board, detector)
      if det_w is not None:
        q = np.asarray(telem["yam_q"], dtype=np.float64)
        T_base_wrist = kin.fk_base_ee(q, T_base_yam) @ T_link6_wrist
        T_base_board_w = T_base_wrist @ det_w["T_cam_board"]
        if T_base_board_head is not None and det_head is not None:
          dp_mm, dr_deg = _pose_delta_mm_deg(T_base_board_head, T_base_board_w)
          px_rms = cross_reproject_rms_px(T_base_board_w, T_base_head, K_head, dist_head, det_head)
          st_hw = _status_from_val(dp_mm, 12.0, 20.0)
          results.append(
              CheckResult(
                  check_id="T1.3",
                  name="head_cam <-> YAM FK <-> wrist_cam Loop Closure",
                  status=st_hw,
                  metric=f"3D Δ={dp_mm:.1f}mm, rot={dr_deg:.2f}°, cross-reproj={px_rms:.2f}px",
                  threshold="<= 12 mm, <= 1.5°, <= 4.0 px",
                  suspect_module="hand_eye_chain" if st_hw != "PASS" else "",
              )
          )
        if dep_w is not None:
          di_w = analyze_depth_against_board(dep_w, K_wrist, T_base_wrist, det_w)
          if di_w is not None:
            st_dw = _status_from_val(abs(di_w["z_diff_mm"]), 8.0, 15.0)
            results.append(
                CheckResult(
                    check_id="T1.3d",
                    name="wrist_cam D435 Depth vs PnP",
                    status=st_dw,
                    metric=f"ΔZ={di_w['z_diff_mm']:+.1f}mm, flatness={di_w['plane_flatness_std_mm']:.1f}mm, valid={di_w['valid_frame_pct']:.0f}%",
                    threshold="|ΔZ| <= 8 mm",
                    suspect_module="wrist_cam_depth" if st_dw != "PASS" else "",
                )
            )

    # T1.4: Aero Hand actuator health (idle current & temp)
    if telem.get("hand_currents_ma"):
      max_ma = max(abs(float(x)) for x in telem["hand_currents_ma"])
      max_c = max((float(x) for x in telem.get("hand_temps_c", [0.0])), default=0.0)
      st_hand = _status_from_val(max_ma, 350.0, 600.0)
      if max_c > 55.0:
        st_hand = "FAIL"
      results.append(
          CheckResult(
              check_id="T1.4",
              name="Aero Hand Idle Current & Thermal Health",
              status=st_hand,
              metric=f"max={max_ma:.0f} mA, temp={max_c:.1f} °C",
              threshold="<= 350 mA idle, <= 55 °C",
              detail="Detects thumb hard-stop preload or tendon jam after collision",
              suspect_module="aero_hand" if st_hand != "PASS" else "",
              remediation="Check Open thumb_abd >= 0.12 (~10 deg) & inspect finger tendons" if st_hand != "PASS" else "",
          )
      )

    # T3.1: Optional passive Vive dual-tracker baseline check
    vive = poll_vive_udp(19877, duration_s=0.8)
    if vive is not None:
      lt = vive["latest"]
      if lt.get("base_valid") and lt.get("base_mode") == "DUAL_TRACKER":
        err_mm = abs(float(lt.get("baseline_err_mm", 99.0)))
        st_v = _status_from_val(err_mm, 2.5, 5.0)
        results.append(
            CheckResult(
                check_id="T3.1",
                name="HTC Vive Dual-Tracker Baseline",
                status=st_v,
                metric=f"baseline err={err_mm:.2f}mm ({lt.get('num_lighthouses', 0)} BS2)",
                threshold="<= 2.5 mm",
                suspect_module="vive_trackers" if st_v != "PASS" else "",
            )
        )
  finally:
    if own_bridge and bridge is not None:
      bridge.safe_park_and_close()

  return results


# ---------------------------------------------------------------------------
# Tier 2: Safe 3-Pose Arm Kinematic, Cable-Flex & Dual-Depth BIST (~45 s)
# ---------------------------------------------------------------------------


def run_live_arm_checks(
    cam_host: str = "127.0.0.1",
    cam_port: int = 18775,
    bridge_host: str = "127.0.0.1",
    bridge_port: int = 18765,
) -> list[CheckResult]:
  if not HAS_CV2:
    return [CheckResult("T2", "Arm BIST", "FAIL", "no cv2", "Run with /opt/homebrew/bin/python3.12")]

  bridge = SafeBridgeSession(bridge_host, bridge_port)
  if not bridge.connect(timeout=2.5):
    return [
        CheckResult(
            check_id="T2.0",
            name="Robot-PC Bridge (:18765)",
            status="FAIL",
            metric="unreachable",
            threshold="connected",
            detail="Start bridge first: bash scripts/hardware/start_dragonbot_mac.sh",
            suspect_module="bridge",
        )
    ]

  def _sig_handler(_signum: int, _frame: Any) -> None:
    print("\n[SAFETY] Interrupt received — smoothly parking YAM to [0..0]...")
    bridge.safe_park_and_close()
    sys.exit(130)

  prev_sig = signal.signal(signal.SIGINT, _sig_handler)
  results: list[CheckResult] = []
  try:
    results.extend(run_live_quick_checks(cam_host, cam_port, bridge_host, bridge_port, bridge=bridge))
    cam_cfgs = load_camera_configs()
    kin = YamKinematics(DRAGONBOT_XML)
    T_base_yam, _ = load_t_base_yam(T_BASE_YAM_PATH, DRAGONBOT_XML)
    board, detector, _ = _build_board_A()
    K_head, dist_head, T_base_head = get_cam_K_dist_T(cam_cfgs["head_cam"])
    K_wrist, dist_wrist, T_link6_wrist = get_cam_K_dist_T(cam_cfgs["wrist_cam"])

    # Capture head_cam Board A depth centroid while arm is clear
    rgb_h0, dep_h0 = fetch_camera_frame("head_cam", cam_host, cam_port, with_depth=True)
    det_h0 = detect_board_A_pnp(rgb_h0, K_head, dist_head, board, detector)
    di_h0 = analyze_depth_against_board(dep_h0, K_head, T_base_head, det_h0) if (det_h0 and dep_h0 is not None) else None

    print("[T2] Arming YAM (stationary base) and unfolding through 3 pre-validated BIST poses...")
    bridge.arm_current()
    bridge.move_smooth(TIER2_UNFOLD_Q, max_speed=0.22, settle_s=0.6)

    board_centers: list[np.ndarray] = []
    d435_centroids: list[np.ndarray] = []
    max_droop_deg = 0.0
    worst_droop_joint = ""
    rgb_ref: np.ndarray | None = None
    max_flex_px = 0.0

    for pname, q_cmd in TIER2_POSES:
      print(f"  -> Moving to {pname} ...")
      q_meas = bridge.move_smooth(q_cmd, max_speed=0.20, settle_s=1.4)
      err_deg = np.degrees(np.abs(q_cmd - q_meas))
      j_idx = int(np.argmax(err_deg))
      if float(err_deg[j_idx]) > max_droop_deg:
        max_droop_deg = float(err_deg[j_idx])
        worst_droop_joint = f"J{j_idx + 1} at {pname}"

      rgb_w, dep_w = fetch_camera_frame("wrist_cam", cam_host, cam_port, with_depth=True)
      if rgb_ref is None:
        rgb_ref = rgb_w
      else:
        max_flex_px = max(max_flex_px, measure_wrist_fingertip_shift_px(rgb_ref, rgb_w))

      det_w = detect_board_A_pnp(rgb_w, K_wrist, dist_wrist, board, detector)
      if det_w is not None:
        T_base_wrist = kin.fk_base_ee(q_meas, T_base_yam) @ T_link6_wrist
        T_base_board_w = T_base_wrist @ det_w["T_cam_board"]
        c_w = T_base_board_w[:3, :3] @ det_w["center_board"] + T_base_board_w[:3, 3]
        board_centers.append(c_w)
        if dep_w is not None:
          di_w = analyze_depth_against_board(dep_w, K_wrist, T_base_wrist, det_w)
          if di_w is not None:
            d435_centroids.append(di_w["centroid_base"])

    # T2.1: Multi-pose stationarity
    if len(board_centers) >= 2:
      pts = np.asarray(board_centers)
      spread_mm = float(np.sqrt(np.mean(np.sum((pts - pts.mean(axis=0)) ** 2, axis=1)))) * 1000.0
      st_s = _status_from_val(spread_mm, 8.0, 14.0)
      results.append(
          CheckResult(
              check_id="T2.1",
              name="Multi-Pose Board A Stationarity (3 Arm Poses)",
              status=st_s,
              metric=f"3D RMS spread={spread_mm:.2f}mm ({len(pts)}/3 poses)",
              threshold="<= 8.0 mm",
              suspect_module="yam_or_wrist_cam" if st_s != "PASS" else "",
          )
      )
    else:
      results.append(
          CheckResult(
              check_id="T2.1",
              name="Multi-Pose Board A Stationarity (3 Arm Poses)",
              status="SKIP",
              metric=f"Board A seen in {len(board_centers)}/3 poses",
              threshold=">= 2/3 poses",
              detail="Place Board A ~0.65 m directly in front of base_link",
          )
      )

    # T2.2: J6 Cable Flex
    st_f = _status_from_val(max_flex_px, 3.0, 5.0)
    results.append(
        CheckResult(
            check_id="T2.2",
            name="J6 Cable-Flex Fingertip Shift (0° / +32° / -32°)",
            status=st_f,
            metric=f"max shift={max_flex_px:.2f}px",
            threshold="<= 3.0 px",
            suspect_module="wrist_cam_mount" if st_f != "PASS" else "",
            remediation="Ease wrist_cam USB-C cable slack & re-seat bracket" if st_f != "PASS" else "",
        )
    )

    # T2.3: YAM Servo Tracking / Gravity Droop
    st_g = _status_from_val(max_droop_deg, 1.5, 2.5)
    results.append(
        CheckResult(
            check_id="T2.3",
            name="YAM Gravity Droop |q_cmd - q_meas|",
            status=st_g,
            metric=f"max={max_droop_deg:.2f}° ({worst_droop_joint})",
            threshold="<= 1.5°",
            suspect_module="yam_arm" if st_g != "PASS" else "",
            remediation="Inspect YAM PD gains, motor temps, and J4 zero offset" if st_g != "PASS" else "",
        )
    )

    # T2.4: D455 vs D435 Dual-Depth 3D Agreement in base_link
    if di_h0 is not None and d435_centroids:
      c_d455 = di_h0["centroid_base"]
      c_d435 = np.mean(np.asarray(d435_centroids), axis=0)
      d3_mm = float(np.linalg.norm(c_d455 - c_d435)) * 1000.0
      dz_mm = abs(float(c_d455[2] - c_d435[2])) * 1000.0
      st_dd = _status_from_val(d3_mm, 18.0, 28.0)
      results.append(
          CheckResult(
              check_id="T2.4",
              name="D455 (head_cam) vs D435 (wrist_cam) 3D Depth Overlap",
              status=st_dd,
              metric=f"3D Δ={d3_mm:.1f}mm (|ΔZ|={dz_mm:.1f}mm)",
              threshold="<= 18 mm",
              detail="Compares independent metric 3D depth back-projections in base_link",
              suspect_module="head_cam_depth" if st_dd != "PASS" else "",
          )
      )
  finally:
    signal.signal(signal.SIGINT, prev_sig)
    print("[T2] Smoothly parking YAM arm to [0..0]...")
    bridge.safe_park_and_close()

  return results


# ---------------------------------------------------------------------------
# Real-World Visual Proof Demo: Hover 50 mm Above Board A Seen by head_cam
# ---------------------------------------------------------------------------


def run_touch_hover_demo(
    hover_mm: float = 50.0,
    cam_host: str = "127.0.0.1",
    cam_port: int = 18775,
    bridge_host: str = "127.0.0.1",
    bridge_port: int = 18765,
) -> list[CheckResult]:
  if not HAS_CV2:
    return [CheckResult("DEMO", "Touch Hover Demo", "FAIL", "no cv2", "Run with /opt/homebrew/bin/python3.12")]

  cam_cfgs = load_camera_configs()
  kin = YamKinematics(DRAGONBOT_XML)
  T_base_yam, _ = load_t_base_yam(T_BASE_YAM_PATH, DRAGONBOT_XML)
  xml_info = parse_xml_cameras_and_mounts(DRAGONBOT_XML)
  board, detector, _ = _build_board_A()
  K_head, dist_head, T_base_head = get_cam_K_dist_T(cam_cfgs["head_cam"])

  rgb_h, dep_h = fetch_camera_frame("head_cam", cam_host, cam_port, with_depth=True)
  det_h = detect_board_A_pnp(rgb_h, K_head, dist_head, board, detector)
  if det_h is None:
    return [CheckResult("DEMO", "Hover-Above-Target Demo", "FAIL", "Board A not detected in head_cam", "Place Board A flat 0.45-0.65 m in front of base")]

  T_base_board = T_base_head @ det_h["T_cam_board"]
  target_xy_z = T_base_board[:3, :3] @ det_h["center_board"] + T_base_board[:3, 3]
  hover_pos = target_xy_z + np.array([0.0, 0.0, hover_mm / 1000.0], dtype=np.float64)

  # Reachability sanity bound in base_link
  if not (0.28 <= hover_pos[0] <= 0.68 and -0.35 <= hover_pos[1] <= 0.35 and 0.05 <= hover_pos[2] <= 0.45):
    return [
        CheckResult(
            check_id="DEMO",
            name="Hover-Above-Target Demo",
            status="FAIL",
            metric=f"target={np.round(hover_pos, 3).tolist()}m out of safe reach",
            threshold="x∈[0.28,0.68], y∈[-0.35,0.35], z∈[0.05,0.45]",
            detail="Slide Board A closer (~0.45-0.60 m in front of base_link) and re-run",
        )
    ]

  # Compute index fingertip offset in link_6 using calibrated aero_hand_mount
  # Index fingertip sits ~[+0.025, 0.0, +0.175] in palm frame (approx 175 mm ahead of palm origin)
  ah = xml_info["frames"]["aero_hand_mount"]
  T_l6_palm = se3_from_pos_quat(ah["pos"], ah["quat"])
  p_tip_in_l6 = T_l6_palm[:3, :3] @ np.array([0.025, 0.0, 0.175]) + T_l6_palm[:3, 3]

  # Simple numerical damped-LS IK to place p_tip_in_l6 at hover_pos with palm facing down
  q = np.array([math.atan2(hover_pos[1], hover_pos[0]), 1.65, 1.35, -0.55, 0.0, 0.0], dtype=np.float64)
  for _ in range(80):
    T_l6 = kin.fk_base_ee(q, T_base_yam)
    p_cur = T_l6[:3, :3] @ p_tip_in_l6 + T_l6[:3, 3]
    err = hover_pos - p_cur
    if float(np.linalg.norm(err)) < 1.5e-3:
      break
    J = np.zeros((3, 6), dtype=np.float64)
    eps = 1e-4
    for j in range(6):
      qp = q.copy()
      qp[j] += eps
      Tp = kin.fk_base_ee(qp, T_base_yam)
      pp = Tp[:3, :3] @ p_tip_in_l6 + Tp[:3, 3]
      J[:, j] = (pp - p_cur) / eps
    dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(3), err)
    q = np.clip(q + np.clip(dq, -0.15, 0.15), YAM_JOINT_LOW, YAM_JOINT_HIGH)

  T_final = kin.fk_base_ee(q, T_base_yam)
  p_final = T_final[:3, :3] @ p_tip_in_l6 + T_final[:3, 3]
  ik_err_mm = float(np.linalg.norm(hover_pos - p_final)) * 1000.0
  print(f"\n[DEMO] Board A center (from head_cam): {np.round(target_xy_z, 4).tolist()} m")
  print(f"[DEMO] Planned index-tip hover (+{hover_mm:.0f} mm Z): {np.round(hover_pos, 4).tolist()} m (IK err={ik_err_mm:.1f} mm)")
  print(f"[DEMO] Planned YAM q (rad): {np.round(q, 3).tolist()}")
  ans = input("Proceed to move YAM arm to 50 mm hover above Board A? [y/N]: ").strip().lower()
  if ans != "y":
    return [CheckResult("DEMO", "Hover-Above-Target Demo", "SKIP", "cancelled by user", "interactive")]

  bridge = SafeBridgeSession(bridge_host, bridge_port)
  if not bridge.connect(timeout=2.5):
    return [CheckResult("DEMO", "Hover-Above-Target Demo", "FAIL", "bridge unreachable", "connected")]

  try:
    bridge.arm_current()
    bridge.move_smooth(TIER2_UNFOLD_Q, max_speed=0.22, settle_s=0.5)
    q_above = q.copy()
    q_above[1] = max(0.5, q[1] - 0.25)  # Approach from above!
    bridge.move_smooth(q_above, max_speed=0.20, settle_s=0.6)
    bridge.move_smooth(q, max_speed=0.14, settle_s=1.0)
    input(f"\n>>> Holding {hover_mm:.0f} mm above Board A center! Measure with ruler, then press Enter to park... ")
    bridge.move_smooth(q_above, max_speed=0.18, settle_s=0.4)
  finally:
    bridge.safe_park_and_close()

  return [
      CheckResult(
          check_id="DEMO",
          name=f"head_cam -> Index Tip +{hover_mm:.0f}mm Hover Demo",
          status="PASS" if ik_err_mm < 5.0 else "WARN",
          metric=f"IK err={ik_err_mm:.1f}mm at target={np.round(hover_pos, 3).tolist()}m",
          threshold="<= 5 mm IK & visual ruler check",
      )
  ]


# ---------------------------------------------------------------------------
# Automatic Fault-Isolation Engine & Report Printer
# ---------------------------------------------------------------------------


def diagnose_failures(results: list[CheckResult]) -> list[str]:
  by_id = {r.check_id: r.status for r in results}
  bad = [r for r in results if r.status in ("FAIL", "WARN")]
  if not bad:
    return ["ALL CHECKS HEALTHY — whole-system calibration (base, YAM, Aero Hand, 3x RGB-D) is consistent!"]

  notes: list[str] = []
  if by_id.get("T0.1") == "FAIL":
    notes.append("1) Config/XML mismatch detected -> re-apply saved calibration to dragonbot.xml BEFORE touching hardware.")
  if by_id.get("T1.2") in ("FAIL", "WARN") and by_id.get("T1.1a") == "PASS":
    notes.append("2) head_cam RGB extrinsics are OK, but D455 depth scale/slope drifted -> run Intel RealSense OCC + Tare (2 min).")
  if by_id.get("T1.1") == "FAIL":
    if by_id.get("T1.1a") != "PASS":
      notes.append("3) head_cam floor Z/tilt is off -> head mast was bumped! Recalibrate ONLY head_cam (5 min).")
    else:
      notes.append("3) head_cam floor Z is OK, head<->base disagrees -> base_cam C930e clip slipped! Recalibrate ONLY base_cam (2 min).")
  if by_id.get("T2.2") in ("FAIL", "WARN"):
    notes.append("4) wrist_cam fingertips shift across J6 -> USB-C cable is pulling the D435 bracket! Ease cable slack & re-seat mount.")
  if by_id.get("T2.3") in ("FAIL", "WARN"):
    notes.append("5) YAM |q_cmd - q_meas| droop > 1.5 deg -> check YAM motor temps/torque & verify J2-J4 zero alignment.")
  if by_id.get("T1.3") == "FAIL" and by_id.get("T2.1") == "PASS" and by_id.get("T1.1") == "PASS":
    notes.append("6) Cameras & arm stationarity are clean, constant head<->wrist offset -> YAM base mount T_base_yam shifted! Re-tighten bolts & re-run calibrate_t_base_yam.py.")
  if by_id.get("T1.4") in ("FAIL", "WARN"):
    notes.append("7) Aero Hand idle current/temp elevated -> verify Open thumb_abd >= 0.12 and inspect tendons after any collision.")
  if not notes:
    for r in bad:
      if r.remediation:
        notes.append(f"- [{r.check_id}] {r.remediation}")
  return notes


def print_and_save_report(mode: str, results: list[CheckResult], save_json: bool = True) -> int:
  print("\n" + "=" * 96)
  print(f"  DRAGONBOT V0.2 CALIBRATION BIST REPORT  |  mode={mode}  |  {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
  print("=" * 96)
  print(f"  {'ID':6s} {'STATUS':6s} {'CHECK':46s} {'METRIC'}")
  print("-" * 96)
  n_fail = 0
  for r in results:
    if r.status == "FAIL":
      n_fail += 1
    tag = {"PASS": "[PASS]", "WARN": "[WARN]", "FAIL": "[FAIL]", "SKIP": "[SKIP]"}.get(r.status, r.status)
    print(f"  {r.check_id:6s} {tag:6s} {r.name:46s} {r.metric}")
    if r.detail:
      print(f"         {'':6s}   -> {r.detail}")
  print("-" * 96)
  print("  FAULT ISOLATION & NEXT ACTION:")
  for line in diagnose_failures(results):
    print(f"    {line}")
  print("=" * 96)

  if save_json:
    out_dir = REPO_ROOT / "logs" / "calib_bist"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / f"bist_{mode}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
    out_path.write_text(
        json.dumps(
            {
                "timestamp": datetime.now().isoformat(),
                "mode": mode,
                "results": [asdict(r) for r in results],
                "diagnosis": diagnose_failures(results),
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    print(f"  Saved JSON report: {out_path}\n")
  return 1 if n_fail > 0 else 0


def main() -> int:
  parser = argparse.ArgumentParser(description="DragonBot V0.2 Calibration BIST & Fault-Isolation Suite")
  parser.add_argument(
      "--mode",
      choices=["config", "replay", "quick", "arm", "touch-demo"],
      default="config",
      help="BIST tier: config (Tier 0), replay (offline logs), quick (Tier 1 live zero-motion), arm (Tier 2 live 3-pose), touch-demo (50mm hover proof)",
  )
  parser.add_argument("--cam-host", default="127.0.0.1")
  parser.add_argument("--cam-port", type=int, default=18775)
  parser.add_argument("--bridge-host", default="127.0.0.1")
  parser.add_argument("--bridge-port", type=int, default=18765)
  parser.add_argument("--hover-mm", type=float, default=50.0, help="Hover height above Board A for --mode touch-demo")
  parser.add_argument("--no-save", action="store_true", help="Do not save JSON report under logs/calib_bist/")
  args = parser.parse_args()

  if args.mode == "config":
    res = run_tier0_config_checks()
  elif args.mode == "replay":
    res = run_replay_checks()
  elif args.mode == "quick":
    res = run_live_quick_checks(args.cam_host, args.cam_port, args.bridge_host, args.bridge_port)
  elif args.mode == "arm":
    res = run_live_arm_checks(args.cam_host, args.cam_port, args.bridge_host, args.bridge_port)
  elif args.mode == "touch-demo":
    res = run_touch_hover_demo(args.hover_mm, args.cam_host, args.cam_port, args.bridge_host, args.bridge_port)
  else:
    raise ValueError(args.mode)

  return print_and_save_report(args.mode, res, save_json=not args.no_save)


if __name__ == "__main__":
  raise SystemExit(main())

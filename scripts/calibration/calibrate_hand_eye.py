#!/usr/bin/env python3
"""3-Camera ChArUco Intrinsics, Hand-Eye Calibration & MuJoCo Overlay Verifier for DragonBot V0.2.

Supports all 3 DragonBot V0.2 cameras (and any additional fixed camera):
  - `wrist_cam` : Intel RealSense RGB-D (eye-in-hand, mounted on `link_6`) -> `T_ee_cam_wrist`
  - `head_cam`  : Intel RealSense RGB-D (eye-to-hand, mounted on `base_link`) -> `T_base_cam_head`
  - `base_cam`  : Logitech webcam (eye-to-hand or floor-bridge on `base_link`) -> `T_base_cam_base`

Subcommands:
  1. `intrinsics`      : Read RealSense factory intrinsics OR calibrate Logitech/RGB via ChArUco.
  2. `capture`         : Interactive live capture (RealSense or V4L2/OpenCV webcam + YAM q_yam).
  3. `solve`           : Solve eye-in-hand or eye-to-hand extrinsics (OpenCV multi-method init
                         + 2D pixel reprojection bundle adjustment) -> `config/cameras.yaml`
                         and optional `--apply-xml` to `simulation/dragonbot/dragonbot.xml`.
  4. `bridge`          : Solve `base_cam` via floor ChArUco bridge from calibrated `wrist_cam` /
                         `head_cam`, OR verify 3-camera 3D agreement & floor Z = 0.
  5. `verify-overlay`  : Render MuJoCo `dragonbot.xml` from calibrated `<camera>` and overlay
                         rendered arm/hand/base edges onto real RGB frames (runs in Studio venv!).
  6. `mock`            : Full offline synthetic verification of all 3 cameras + bridge + XML math.

Examples:
  # Offline verification of all solvers & OpenCV<->MuJoCo camera frames:
  /opt/homebrew/bin/python3.12 scripts/calibration/calibrate_hand_eye.py mock

  # Read Intel RealSense factory intrinsics (on Robot-PC or host with camera attached):
  python3 scripts/calibration/calibrate_hand_eye.py intrinsics --cam wrist_cam --source realsense
  python3 scripts/calibration/calibrate_hand_eye.py intrinsics --cam head_cam  --source realsense

  # Calibrate Logitech base camera intrinsics (autofocus locked OFF):
  python3 scripts/calibration/calibrate_hand_eye.py intrinsics --cam base_cam \
      --source opencv --device /dev/v4l/by-id/usb-046d_Logitech_Webcam_C930e_881237AE-video-index0 \
      --width 640 --height 360 --focus 0

  # Capture & solve wrist camera (eye-in-hand, Board A stationary on table/floor):
  python3 scripts/calibration/calibrate_hand_eye.py capture --cam wrist_cam --board board_A \
      --source realsense --out-dir logs/hand_eye/wrist_cam
  python3 scripts/calibration/calibrate_hand_eye.py solve --cam wrist_cam --mode eye_in_hand \
      --board board_A --session-dir logs/hand_eye/wrist_cam --apply-xml

  # Capture & solve head & base cameras (eye-to-hand, Board B rigidly mounted to YAM wrist):
  python3 scripts/calibration/calibrate_hand_eye.py capture --cam head_cam --board board_B \
      --source realsense --out-dir logs/hand_eye/head_cam
  python3 scripts/calibration/calibrate_hand_eye.py solve --cam head_cam --mode eye_to_hand \
      --board board_B --session-dir logs/hand_eye/head_cam --apply-xml

  # Visual sim-to-real verification overlay (using MacBook Studio venv with MuJoCo):
  $STUDIO_PYTHON scripts/calibration/calibrate_hand_eye.py verify-overlay \
      --cam head_cam --session-dir logs/hand_eye/head_cam
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(REPO_ROOT))
if str(Path(__file__).resolve().parent) not in sys.path:
  sys.path.insert(0, str(Path(__file__).resolve().parent))

from calib_common import (  # noqa: E402
    CAMERAS_YAML_PATH,
    DRAGONBOT_XML,
    T_BASE_YAM_PATH,
    YamKinematics,
    average_se3,
    cv_cam_to_mj_cam,
    fovy_from_fy,
    load_t_base_yam,
    load_yaml_config,
    make_se3,
    pose_error_mm_deg,
    robust_least_squares,
    rot_to_euler_zyx_deg,
    save_yaml_config,
    se3_from_vec6,
    se3_inv,
    se3_to_pos_quat,
    so3_exp,
    so3_log,
    update_camera_in_xml,
)

BOARDS_JSON = REPO_ROOT / "config" / "calibration_boards" / "boards.json"

CAMERA_DEFAULT_PARENTS: dict[str, str] = {
    "wrist_cam": "link_6",
    "head_cam": "base_link",
    "base_cam": "base_link",
}


# ---------------------------------------------------------------------------
# Board Loading & OpenCV ChArUco Detection Helpers
# ---------------------------------------------------------------------------


def load_board_spec(board_name: str, boards_json: Path = BOARDS_JSON) -> dict[str, Any]:
  if not boards_json.exists():
    raise FileNotFoundError(
        f"Board manifest not found: {boards_json}. "
        "Run `python3 scripts/calibration/generate_charuco_boards.py` first."
    )
  all_boards = json.loads(boards_json.read_text(encoding="utf-8"))
  if board_name not in all_boards:
    raise KeyError(f"Unknown board '{board_name}'. Available: {list(all_boards.keys())}")
  return all_boards[board_name]


def build_cv_charuco(board_spec: dict[str, Any]):
  import cv2

  dict_id = getattr(cv2.aruco, board_spec.get("dictionary", "DICT_4X4_50"))
  aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
  board = cv2.aruco.CharucoBoard(
      (int(board_spec["squares_x"]), int(board_spec["squares_y"])),
      float(board_spec["square_length_mm"]) / 1000.0,
      float(board_spec["marker_length_mm"]) / 1000.0,
      aruco_dict,
  )
  if hasattr(board, "setLegacyPattern"):
    board.setLegacyPattern(bool(board_spec.get("legacy_pattern", False)))
  detector = cv2.aruco.CharucoDetector(board)
  return board, detector


def detect_charuco_corners(
    image_bgr_or_gray: np.ndarray,
    board,
    detector,
    min_corners: int = 6,
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
  """Detects ChArUco corners -> (obj_pts [N,3], img_pts [N,2], corner_ids [N]) or None."""
  import cv2

  gray = (
      cv2.cvtColor(image_bgr_or_gray, cv2.COLOR_BGR2GRAY)
      if image_bgr_or_gray.ndim == 3
      else image_bgr_or_gray
  )
  charuco_corners, charuco_ids, _, _ = detector.detectBoard(gray)
  scale_used = 1.0
  if charuco_ids is None or len(charuco_ids) < min_corners:
    # Try CLAHE + 2x upscale fallback for distant/small ChArUco boards (e.g. Board B in 640x480 D455)
    clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
    gray_eq = clahe.apply(gray)
    best_c, best_ids, best_s = charuco_corners, charuco_ids, 1.0
    for g_try in (gray, gray_eq):
      for sc in (1.0, 2.0):
        if g_try is gray and sc == 1.0:
          continue
        g_in = g_try if sc == 1.0 else cv2.resize(g_try, None, fx=sc, fy=sc, interpolation=cv2.INTER_CUBIC)
        cc, cids, _, _ = detector.detectBoard(g_in)
        if cids is not None and (best_ids is None or len(cids) > len(best_ids)):
          best_c, best_ids, best_s = cc, cids, sc
    charuco_corners, charuco_ids, scale_used = best_c, best_ids, best_s
  if charuco_ids is None or len(charuco_ids) < min_corners:
    return None

  if scale_used != 1.0:
    charuco_corners = (charuco_corners / float(scale_used)).astype(np.float32)

  # Sub-pixel corner refinement on original grayscale image
  term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-4)
  refined = cv2.cornerSubPix(gray, charuco_corners, (5, 5), (-1, -1), term)
  all_obj = board.getChessboardCorners()
  ids = charuco_ids.ravel().astype(np.int32)
  obj_pts = all_obj[ids].astype(np.float64)
  img_pts = refined.reshape(-1, 2).astype(np.float64)
  return obj_pts, img_pts, ids


def solve_board_pnp(
    obj_pts: np.ndarray,
    img_pts: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
    fisheye: bool = False,
) -> tuple[np.ndarray, float]:
  """Estimates `T_cam_board` (4x4) and 2D reprojection RMS (px) from detected ChArUco corners."""
  import cv2

  if fisheye:
    undist = cv2.fisheye.undistortPoints(img_pts.reshape(-1, 1, 2), K, D, P=K).reshape(-1, 2)
    ok, rvec, tvec = cv2.solvePnP(obj_pts, undist, K, np.zeros(5), flags=cv2.SOLVEPNP_ITERATIVE)
  else:
    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
  if not ok:
    raise RuntimeError("cv2.solvePnP failed")

  # Refine via Levenberg-Marquardt when available
  if not fisheye and hasattr(cv2, "solvePnPRefineLM"):
    rvec, tvec = cv2.solvePnPRefineLM(obj_pts, img_pts, K, D, rvec, tvec)

  R, _ = cv2.Rodrigues(rvec)
  T_cb = make_se3(R, tvec.ravel())
  proj = project_points_pinhole_or_fisheye(obj_pts, T_cb, K, D, fisheye=fisheye)
  rms_px = float(np.sqrt(np.mean(np.sum((proj - img_pts) ** 2, axis=1))))
  return T_cb, rms_px


def project_points_pinhole_or_fisheye(
    pts_3d: np.ndarray,
    T_cam_obj: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
    fisheye: bool = False,
) -> np.ndarray:
  """Projects Nx3 object points into Nx2 pixel coordinates (pure NumPy, fast & differentiable)."""
  pts_c = (T_cam_obj[:3, :3] @ pts_3d.T).T + T_cam_obj[:3, 3]
  z = np.maximum(pts_c[:, 2], 1e-6)
  x = pts_c[:, 0] / z
  y = pts_c[:, 1] / z

  D = np.asarray(D, dtype=np.float64).ravel()
  if fisheye:
    r = np.sqrt(x * x + y * y)
    theta = np.arctan(r)
    k1, k2, k3, k4 = (list(D) + [0.0] * 4)[:4]
    t2 = theta * theta
    theta_d = theta * (1.0 + k1 * t2 + k2 * t2 * t2 + k3 * t2 ** 3 + k4 * t2 ** 4)
    scale = np.where(r > 1e-9, theta_d / np.maximum(r, 1e-9), 1.0)
    xd = x * scale
    yd = y * scale
  else:
    k1, k2, p1, p2, k3 = (list(D) + [0.0] * 5)[:5]
    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y

  u = K[0, 0] * xd + K[0, 2]
  v = K[1, 1] * yd + K[1, 2]
  return np.column_stack([u, v])


# ---------------------------------------------------------------------------
# Camera Intrinsics Helpers (RealSense Factory + OpenCV ChArUco Calibration)
# ---------------------------------------------------------------------------


def _save_camera_entry(
    yaml_path: Path,
    cam_name: str,
    entry_updates: dict[str, Any],
) -> None:
  cfg = load_yaml_config(yaml_path)
  cameras = cfg.setdefault("cameras", {})
  cam_cfg = cameras.setdefault(cam_name, {})
  cam_cfg.update(entry_updates)
  save_yaml_config(yaml_path, cfg)
  # Companion JSON for trivial zero-dependency parsing if ever needed
  yaml_path.with_suffix(".json").write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")


def _load_camera_intrinsics(yaml_path: Path, cam_name: str) -> tuple[np.ndarray, np.ndarray, tuple[int, int], bool]:
  cfg = load_yaml_config(yaml_path)
  cam = cfg.get("cameras", {}).get(cam_name)
  if not cam or "intrinsics" not in cam:
    raise RuntimeError(
        f"No intrinsics found for '{cam_name}' in {yaml_path}. "
        f"Run `calibrate_hand_eye.py intrinsics --cam {cam_name} ...` first."
    )
  intr = cam["intrinsics"]
  K = np.array(
      [[intr["fx"], 0.0, intr["cx"]], [0.0, intr["fy"], intr["cy"]], [0.0, 0.0, 1.0]],
      dtype=np.float64,
  )
  D = np.asarray(intr["dist_coeffs"], dtype=np.float64).ravel()
  res = (int(intr["width"]), int(intr["height"]))
  fisheye = bool(intr.get("model", "pinhole") == "fisheye")
  return K, D, res, fisheye


def calibrate_intrinsics_from_images(
    images: list[np.ndarray],
    board_spec: dict[str, Any],
    fisheye: bool = False,
) -> dict[str, Any]:
  """Calibrates pinhole or fisheye camera intrinsics from ChArUco images."""
  import cv2

  board, detector = build_cv_charuco(board_spec)
  all_obj: list[np.ndarray] = []
  all_img: list[np.ndarray] = []
  img_size: tuple[int, int] | None = None

  for img in images:
    h, w = img.shape[:2]
    img_size = (w, h)
    det = detect_charuco_corners(img, board, detector, min_corners=6)
    if det is None:
      continue
    obj_pts, img_pts, _ = det
    all_obj.append(obj_pts.astype(np.float32))
    all_img.append(img_pts.astype(np.float32))

  if len(all_obj) < 6 or img_size is None:
    raise RuntimeError(f"Only {len(all_obj)} valid ChArUco views detected (need >= 6, recommended 20-30).")

  if fisheye:
    obj_fe = [p.reshape(-1, 1, 3).astype(np.float64) for p in all_obj]
    img_fe = [p.reshape(-1, 1, 2).astype(np.float64) for p in all_img]
    K = np.eye(3, dtype=np.float64)
    D = np.zeros((4, 1), dtype=np.float64)
    flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
    rms, K, D, _, _ = cv2.fisheye.calibrate(obj_fe, img_fe, img_size, K, D, flags=flags)
    dist_list = D.ravel().tolist()
    model_name = "fisheye"
  else:
    rms, K, D, _, _ = cv2.calibrateCamera(all_obj, all_img, img_size, None, None)
    dist_list = D.ravel().tolist()
    model_name = "pinhole"

  return {
      "model": model_name,
      "width": int(img_size[0]),
      "height": int(img_size[1]),
      "fx": round(float(K[0, 0]), 4),
      "fy": round(float(K[1, 1]), 4),
      "cx": round(float(K[0, 2]), 4),
      "cy": round(float(K[1, 2]), 4),
      "dist_coeffs": [round(float(x), 6) for x in dist_list],
      "fovy_deg": round(fovy_from_fy(float(K[1, 1]), img_size[1]), 4),
      "reproj_rms_px": round(float(rms), 4),
      "num_views": len(all_obj),
  }


def cmd_intrinsics(args: argparse.Namespace) -> None:
  if args.source == "realsense":
    import pyrealsense2 as rs  # type: ignore

    pipeline = rs.pipeline()
    config = rs.config()
    if args.serial:
      config.enable_device(args.serial)
    config.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, 30)
    profile = pipeline.start(config)
    try:
      dev = profile.get_device()
      serial = dev.get_info(rs.camera_info.serial_number)
      name = dev.get_info(rs.camera_info.name)
      vsp = profile.get_stream(rs.stream.color).as_video_stream_profile()
      intr = vsp.get_intrinsics()
      intr_dict = {
          "model": "pinhole",
          "source": "realsense_factory_eeprom",
          "device_name": name,
          "width": int(intr.width),
          "height": int(intr.height),
          "fx": round(float(intr.fx), 4),
          "fy": round(float(intr.fy), 4),
          "cx": round(float(intr.ppx), 4),
          "cy": round(float(intr.ppy), 4),
          "dist_coeffs": [round(float(x), 6) for x in intr.coeffs],
          "fovy_deg": round(fovy_from_fy(float(intr.fy), int(intr.height)), 4),
      }
    finally:
      pipeline.stop()

    _save_camera_entry(
        args.cameras_yaml,
        args.cam,
        {
            "type": "realsense_rgbd",
            "serial": serial,
            "parent_body": CAMERA_DEFAULT_PARENTS.get(args.cam, "base_link"),
            "intrinsics": intr_dict,
        },
    )
    print(f"[OK] Saved factory RealSense intrinsics for '{args.cam}' (serial={serial}) to {args.cameras_yaml}")
    print(f"     {intr_dict['width']}x{intr_dict['height']} fx={intr_dict['fx']} fy={intr_dict['fy']} fovy={intr_dict['fovy_deg']} deg")
    return

  if args.source == "server":
    from scripts.hardware.camera_client import DragonbotCameraClient

    cam_client = DragonbotCameraClient(host="127.0.0.1", port=args.camera_port)
    cams_info = cam_client.list_cameras()
    if args.cam not in cams_info:
      raise RuntimeError(f"Camera '{args.cam}' not found on server :{args.camera_port}. Available: {list(cams_info.keys())}")
    cinfo = cams_info[args.cam]
    # For RealSense cameras, pull verified factory EEPROM intrinsics directly unless --force-charuco
    if cinfo.get("type") == "realsense_rgbd" and not args.force_charuco and cinfo.get("intrinsics"):
      intr_dict = dict(cinfo["intrinsics"])
      _save_camera_entry(
          args.cameras_yaml,
          args.cam,
          {
              "type": "realsense_rgbd",
              "serial": cinfo.get("serial", ""),
              "parent_body": cinfo.get("parent_body", CAMERA_DEFAULT_PARENTS.get(args.cam, "base_link")),
              "intrinsics": intr_dict,
          },
      )
      print(f"[OK] Saved factory RealSense intrinsics from server for '{args.cam}' (S/N {cinfo.get('serial')}) to {args.cameras_yaml}")
      print(f"     {intr_dict['width']}x{intr_dict['height']} fx={intr_dict['fx']} fy={intr_dict['fy']} fovy={intr_dict['fovy_deg']} deg")
      return

  import cv2

  board_spec = load_board_spec(args.board)
  images: list[np.ndarray] = []

  if args.image_dir:
    paths = sorted(
        p for p in Path(args.image_dir).iterdir() if p.suffix.lower() in (".png", ".jpg", ".jpeg")
    )
    for p in paths:
      img = cv2.imread(str(p))
      if img is not None:
        images.append(img)
    print(f"Loaded {len(images)} images from {args.image_dir}")
  elif args.source == "server":
    from scripts.hardware.camera_client import DragonbotCameraClient

    board, detector = build_cv_charuco(board_spec)
    cam_client = DragonbotCameraClient(host="127.0.0.1", port=args.camera_port)
    cam_client.start_streaming(cams=[args.cam], include_depth=False, fps=12.0, scale=1.0, rgb_quality=75)
    cam_client.wait_ready(timeout=5.0)
    print(
        f"Capturing ChArUco views for '{args.cam}' over camera server :{args.camera_port}.\n"
        "Wave Board A across all 4 corners, near/far, tilted +-45 deg.\n"
        "Press [SPACE] to save a lossless PNG view (aim for 25-30), [q] to solve."
    )
    try:
      while True:
        obs = cam_client.get_obs(args.cam)
        if obs is None:
          time.sleep(0.02)
          continue
        frame = obs.bgr
        vis = frame.copy()
        det = detect_charuco_corners(frame, board, detector, min_corners=6)
        n_c = 0 if det is None else len(det[2])
        color = (0, 220, 0) if det is not None else (0, 0, 255)
        cv2.putText(
            vis,
            f"{args.cam} (server) | Captured: {len(images)} | Corners: {n_c} | [SPACE]=PNG [q]=solve",
            (10, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
        )
        cv2.imshow(f"Intrinsics - {args.cam}", vis)
        key = cv2.waitKey(15) & 0xFF
        if key == ord(" ") and det is not None:
          # Grab a fresh lossless PNG frame for exact sub-pixel ChArUco accuracy
          hi = cam_client.fetch_frame(args.cam, include_depth=False, scale=1.0, rgb_format="png")
          hi_bgr = hi.bgr
          hi_det = detect_charuco_corners(hi_bgr, board, detector, min_corners=6)
          if hi_det is not None:
            images.append(hi_bgr)
            print(f"  Captured lossless PNG view #{len(images):02d} ({len(hi_det[2])} corners)")
          else:
            print("  [SKIP] Board moved during PNG capture — hold steady and press [SPACE] again")
        elif key in (ord("q"), 27):
          break
    finally:
      cam_client.close()
      cv2.destroyAllWindows()
  else:
    cap = _open_opencv_camera(args.device, args.width, args.height, args.focus)
    board, detector = build_cv_charuco(board_spec)
    print(
        f"Capturing ChArUco views for '{args.cam}' ({args.width}x{args.height}, focus={args.focus}).\n"
        "Wave Board A across all 4 corners, near/far, tilted +-45 deg.\n"
        "Press [SPACE] to capture frame (aim for 25-30), [q] to solve."
    )
    try:
      while True:
        ok, frame = cap.read()
        if not ok:
          continue
        vis = frame.copy()
        det = detect_charuco_corners(frame, board, detector, min_corners=6)
        n_c = 0 if det is None else len(det[2])
        color = (0, 220, 0) if det is not None else (0, 0, 255)
        cv2.putText(
            vis,
            f"Captured: {len(images)} | Corners: {n_c} | [SPACE]=save [q]=solve",
            (10, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            color,
            2,
        )
        cv2.imshow(f"Intrinsics - {args.cam}", vis)
        key = cv2.waitKey(15) & 0xFF
        if key == ord(" ") and det is not None:
          images.append(frame.copy())
          print(f"  Captured view #{len(images):02d} ({n_c} corners)")
        elif key in (ord("q"), 27):
          break
    finally:
      cap.release()
      cv2.destroyAllWindows()

  intr_dict = calibrate_intrinsics_from_images(images, board_spec, fisheye=args.fisheye)
  intr_dict["calibrated"] = True
  intr_dict["source"] = "charuco_calibrated"
  intr_dict["focus_locked"] = args.focus
  existing_cam = load_yaml_config(args.cameras_yaml).get("cameras", {}).get(args.cam, {})
  updates: dict[str, Any] = {
      "parent_body": existing_cam.get("parent_body", CAMERA_DEFAULT_PARENTS.get(args.cam, "base_link")),
      "intrinsics": intr_dict,
  }
  if "type" not in existing_cam:
    updates["type"] = "logitech_rgb" if args.cam == "base_cam" else "opencv_rgb"
  if args.source != "server" and "device" not in existing_cam:
    updates["device"] = str(args.device)
  _save_camera_entry(args.cameras_yaml, args.cam, updates)
  print(f"[OK] Calibrated '{args.cam}' intrinsics -> {args.cameras_yaml}")
  print(
      f"     {intr_dict['width']}x{intr_dict['height']} ({intr_dict['model']}) "
      f"fx={intr_dict['fx']} fy={intr_dict['fy']} fovy={intr_dict['fovy_deg']} deg "
      f"RMS={intr_dict['reproj_rms_px']} px ({intr_dict['num_views']} views)"
  )


def _open_opencv_camera(device: str, width: int, height: int, focus: int):
  import cv2

  src: int | str = int(device) if device.isdigit() else device
  cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
  if not cap.isOpened():
    cap = cv2.VideoCapture(src)
  if not cap.isOpened():
    raise RuntimeError(f"Failed to open camera device: {device}")
  cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
  cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
  cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
  cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
  cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
  for _ in range(15):
    cap.read()
    cap.set(cv2.CAP_PROP_FOCUS, focus)
  return cap


# ---------------------------------------------------------------------------
# Hand-Eye & Eye-to-Hand Core Solvers (Multi-Method Init + 2D Bundle Adjustment)
# ---------------------------------------------------------------------------


@dataclass
class HandEyeObservation:
  frame_id: str
  yam_q: np.ndarray
  T_robot_ee: np.ndarray  # T_yam_ee (eye_in_hand) or T_base_ee (eye_to_hand)
  T_cam_board_pnp: np.ndarray
  obj_pts: np.ndarray
  img_pts: np.ndarray
  pnp_rms_px: float


@dataclass
class HandEyeSolution:
  mode: str  # "eye_in_hand" or "eye_to_hand"
  T_parent_cam_cv: np.ndarray  # T_ee_cam (eye_in_hand) or T_base_cam (eye_to_hand)
  T_parent_cam_mj: np.ndarray
  T_static_board: np.ndarray  # T_yam_board (eye_in_hand) or T_ee_board (eye_to_hand)
  best_init_method: str
  init_reproj_rms_px: float
  final_reproj_rms_px: float
  per_frame_rms_px: list[float]
  num_frames: int
  num_corners_total: int


def solve_hand_eye_with_ba(
    observations: list[HandEyeObservation],
    K: np.ndarray,
    D: np.ndarray,
    mode: str,
    fisheye: bool = False,
) -> HandEyeSolution:
  """Solves eye-in-hand (`T_ee_cam`) or eye-to-hand (`T_base_cam`) + 2D reprojection BA."""
  import cv2

  if mode not in ("eye_in_hand", "eye_to_hand"):
    raise ValueError(f"Unsupported mode: {mode}")
  if len(observations) < 5:
    raise ValueError(f"Need >= 5 valid ChArUco observations (recommended 15-20), got {len(observations)}")

  # Prepare OpenCV calibrateHandEye inputs:
  #   eye_in_hand : A_i = T_yam_ee(i),         B_i = T_cam_board(i)  -> solves X = T_ee_cam
  #   eye_to_hand : A_i = inv(T_base_ee(i)),   B_i = T_cam_board(i)  -> solves X = T_base_cam
  R_g2b, t_g2b, R_t2c, t_t2c = [], [], [], []
  for obs in observations:
    A = obs.T_robot_ee if mode == "eye_in_hand" else se3_inv(obs.T_robot_ee)
    B = obs.T_cam_board_pnp
    R_g2b.append(A[:3, :3])
    t_g2b.append(A[:3, 3].reshape(3, 1))
    R_t2c.append(B[:3, :3])
    t_t2c.append(B[:3, 3].reshape(3, 1))

  methods = [
      ("PARK", cv2.CALIB_HAND_EYE_PARK),
      ("DANIILIDIS", cv2.CALIB_HAND_EYE_DANIILIDIS),
      ("TSAI", cv2.CALIB_HAND_EYE_TSAI),
      ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
      ("ANDREFF", cv2.CALIB_HAND_EYE_ANDREFF),
  ]

  def eval_reproj_rms(X: np.ndarray, Z: np.ndarray) -> float:
    errs_sq = []
    for obs in observations:
      T_cb_pred = (
          se3_inv(obs.T_robot_ee @ X) @ Z
          if mode == "eye_in_hand"
          else se3_inv(X) @ obs.T_robot_ee @ Z
      )
      proj = project_points_pinhole_or_fisheye(obs.obj_pts, T_cb_pred, K, D, fisheye=fisheye)
      errs_sq.append(np.sum((proj - obs.img_pts) ** 2, axis=1))
    return float(np.sqrt(np.mean(np.concatenate(errs_sq))))

  best_name = ""
  best_rms = float("inf")
  best_X0 = np.eye(4)
  best_Z0 = np.eye(4)

  for name, flag in methods:
    try:
      R_x, t_x = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=flag)
      X_cand = make_se3(R_x, t_x.ravel())
      if not np.all(np.isfinite(X_cand)):
        continue
      # Compute consistent constant board transform Z_cand by SE(3) averaging:
      #   eye_in_hand: Z = T_yam_board = T_yam_ee @ T_ee_cam @ T_cam_board
      #   eye_to_hand: Z = T_ee_board  = inv(T_base_ee) @ T_base_cam @ T_cam_board
      z_samples = [
          (obs.T_robot_ee @ X_cand @ obs.T_cam_board_pnp)
          if mode == "eye_in_hand"
          else (se3_inv(obs.T_robot_ee) @ X_cand @ obs.T_cam_board_pnp)
          for obs in observations
      ]
      Z_cand = average_se3(z_samples)
      rms = eval_reproj_rms(X_cand, Z_cand)
      if rms < best_rms:
        best_rms = rms
        best_name = name
        best_X0 = X_cand
        best_Z0 = Z_cand
    except Exception:
      continue

  if not best_name:
    raise RuntimeError("All OpenCV hand-eye initializers failed — check pose diversity & PnP quality.")

  # Stage 2: Joint 2D Pixel Reprojection Bundle Adjustment over (X, Z) on SE(3) x SE(3)
  total_pts = sum(len(obs.obj_pts) for obs in observations)

  def ba_residual(params: np.ndarray) -> np.ndarray:
    X = best_X0 @ se3_from_vec6(params[0:6])
    Z = best_Z0 @ se3_from_vec6(params[6:12])
    out = np.empty(2 * total_pts, dtype=np.float64)
    offset = 0
    for obs in observations:
      T_cb_pred = (
          se3_inv(obs.T_robot_ee @ X) @ Z
          if mode == "eye_in_hand"
          else se3_inv(X) @ obs.T_robot_ee @ Z
      )
      proj = project_points_pinhole_or_fisheye(obs.obj_pts, T_cb_pred, K, D, fisheye=fisheye)
      diff = (proj - obs.img_pts).ravel()
      out[offset:offset + len(diff)] = diff
      offset += len(diff)
    return out

  opt_p, _ = robust_least_squares(ba_residual, np.zeros(12, dtype=np.float64), f_scale=2.0, max_nfev=250)
  X_opt = best_X0 @ se3_from_vec6(opt_p[0:6])
  Z_opt = best_Z0 @ se3_from_vec6(opt_p[6:12])

  per_frame_rms: list[float] = []
  all_sq = []
  for obs in observations:
    T_cb_pred = (
        se3_inv(obs.T_robot_ee @ X_opt) @ Z_opt
        if mode == "eye_in_hand"
        else se3_inv(X_opt) @ obs.T_robot_ee @ Z_opt
    )
    proj = project_points_pinhole_or_fisheye(obs.obj_pts, T_cb_pred, K, D, fisheye=fisheye)
    sq = np.sum((proj - obs.img_pts) ** 2, axis=1)
    per_frame_rms.append(float(np.sqrt(np.mean(sq))))
    all_sq.append(sq)

  final_rms = float(np.sqrt(np.mean(np.concatenate(all_sq))))
  return HandEyeSolution(
      mode=mode,
      T_parent_cam_cv=X_opt,
      T_parent_cam_mj=cv_cam_to_mj_cam(X_opt),
      T_static_board=Z_opt,
      best_init_method=best_name,
      init_reproj_rms_px=best_rms,
      final_reproj_rms_px=final_rms,
      per_frame_rms_px=per_frame_rms,
      num_frames=len(observations),
      num_corners_total=total_pts,
  )


# ---------------------------------------------------------------------------
# Live Synchronized Capture Subcommand
# ---------------------------------------------------------------------------


def cmd_capture(args: argparse.Namespace) -> None:
  import cv2
  from simulation.dragonbot_digital_twin.twin_client import TwinBridgeClient

  board_spec = load_board_spec(args.board)
  board, detector = build_cv_charuco(board_spec)

  out_dir = Path(args.out_dir)
  out_dir.mkdir(parents=True, exist_ok=True)
  session_file = out_dir / "session.json"

  bridge = TwinBridgeClient(port=args.bridge_port)
  bridge.request_connect()
  print(f"Connecting to Robot-PC bridge on 127.0.0.1:{args.bridge_port} (read-only telemetry)...")
  t0 = time.monotonic()
  while time.monotonic() - t0 < 4.0:
    tel = bridge.get_telemetry()
    if tel.connected and tel.yam_q is not None:
      break
    time.sleep(0.1)
  tel = bridge.get_telemetry()
  if not tel.connected or tel.yam_q is None:
    raise RuntimeError(
        "No live /yam/joint_states telemetry on 127.0.0.1:18765. "
        "Start `scripts/hardware/start_dragonbot_mac.sh` first."
    )
  print(f"[OK] Live YAM telemetry active: q = {[round(x, 3) for x in tel.yam_q]}")

  rs_pipeline = None
  rs_align = None
  cap = None
  cam_client = None
  if args.source == "realsense":
    import pyrealsense2 as rs  # type: ignore

    rs_pipeline = rs.pipeline()
    cfg = rs.config()
    if args.serial:
      cfg.enable_device(args.serial)
    cfg.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, 30)
    if args.save_depth:
      cfg.enable_stream(rs.stream.depth, args.width, args.height, rs.format.z16, 30)
      rs_align = rs.align(rs.stream.color)
    rs_pipeline.start(cfg)
  elif args.source == "server":
    from scripts.hardware.camera_client import DragonbotCameraClient

    cam_client = DragonbotCameraClient(host="127.0.0.1", port=args.camera_port)
    cam_client.start_streaming(cams=[args.cam], include_depth=False, fps=12.0, scale=1.0, rgb_quality=75)
    if not cam_client.wait_ready(timeout=5.0):
      raise RuntimeError(
          f"No frames from camera '{args.cam}' on 127.0.0.1:{args.camera_port}. "
          "Start `bash scripts/hardware/start_cameras_mac.sh` first."
      )
    print(f"[OK] Connected to camera server :{args.camera_port} for '{args.cam}' (captures lossless PNG on [SPACE])")
  else:
    cap = _open_opencv_camera(args.device, args.width, args.height, args.focus)

  frames_meta: list[dict[str, Any]] = []
  print(
      f"\n=== Hand-Eye Capture: {args.cam} ({args.board}) ===\n"
      "  Jog YAM arm via SpaceMouse / Studio to 15-20 diverse 3D poses (vary roll/pitch/yaw!).\n"
      "  Hold still, press [SPACE] to save synchronized (RGB, q_yam), [q] to finish."
  )
  try:
    while True:
      depth_u16 = None
      if rs_pipeline is not None:
        fs = rs_pipeline.wait_for_frames()
        if rs_align is not None:
          fs = rs_align.process(fs)
          df = fs.get_depth_frame()
          if df:
            depth_u16 = np.asanyarray(df.get_data())
        cf = fs.get_color_frame()
        if not cf:
          continue
        frame = np.asanyarray(cf.get_data())
      elif cam_client is not None:
        obs = cam_client.get_obs(args.cam)
        if obs is None:
          time.sleep(0.02)
          continue
        frame = obs.bgr
      else:
        assert cap is not None
        ok, frame = cap.read()
        if not ok:
          continue

      det = detect_charuco_corners(frame, board, detector, min_corners=6)
      n_c = 0 if det is None else len(det[2])
      tel = bridge.get_telemetry()
      vis = frame.copy()
      if det is not None:
        for pt in det[1]:
          cv2.circle(vis, (int(round(pt[0])), int(round(pt[1]))), 4, (0, 255, 0), -1)
      color = (0, 230, 0) if (det is not None and tel.yam_q is not None) else (0, 0, 255)
      cv2.putText(
          vis,
          f"{args.cam} | Saved: {len(frames_meta)} | Corners: {n_c} | [SPACE]=capture [q]=done",
          (10, 28),
          cv2.FONT_HERSHEY_SIMPLEX,
          0.6,
          color,
          2,
      )
      cv2.imshow(f"Capture - {args.cam}", vis)
      key = cv2.waitKey(15) & 0xFF
      if key == ord(" ") and det is not None and tel.yam_q is not None:
        save_frame = frame
        save_depth = depth_u16
        save_n_c = n_c
        if cam_client is not None:
          hi = cam_client.fetch_frame(
              args.cam,
              include_depth=bool(args.save_depth),
              scale=1.0,
              rgb_format="png",
              depth_mode="exact16",
          )
          tel = bridge.get_telemetry()
          save_frame = hi.bgr
          save_depth = hi.depth_u16
          hi_det = detect_charuco_corners(save_frame, board, detector, min_corners=6)
          if hi_det is None or tel.yam_q is None:
            print("  [SKIP] Board lost during lossless PNG capture — hold steady and press [SPACE] again")
            continue
          save_n_c = len(hi_det[2])
        idx = len(frames_meta)
        rgb_name = f"rgb_{idx:03d}.png"
        cv2.imwrite(str(out_dir / rgb_name), save_frame)
        depth_name = None
        if save_depth is not None:
          depth_name = f"depth_{idx:03d}.npy"
          np.save(out_dir / depth_name, save_depth)
        frames_meta.append({
            "id": f"{idx:03d}",
            "rgb": rgb_name,
            "depth": depth_name,
            "timestamp": time.time(),
            "yam_q": [float(x) for x in tel.yam_q[:6]],
            "num_corners": save_n_c,
        })
        print(f"  [OK] Saved frame {idx:03d} ({save_n_c} corners, q={[round(x, 2) for x in tel.yam_q[:6]]})")
      elif key in (ord("q"), 27):
        break
  finally:
    if rs_pipeline is not None:
      rs_pipeline.stop()
    if cam_client is not None:
      cam_client.close()
    if cap is not None:
      cap.release()
    cv2.destroyAllWindows()

  session = {
      "camera": args.cam,
      "board": args.board,
      "created_unix": time.time(),
      "frames": frames_meta,
  }
  session_file.write_text(json.dumps(session, indent=2) + "\n", encoding="utf-8")
  print(f"[OK] Wrote {len(frames_meta)} frames to {session_file}")


# ---------------------------------------------------------------------------
# Solve Subcommand
# ---------------------------------------------------------------------------


def cmd_solve(args: argparse.Namespace) -> None:
  import cv2

  session_dir = Path(args.session_dir)
  session_path = session_dir / "session.json"
  if not session_path.exists():
    raise FileNotFoundError(f"Missing {session_path}. Run `capture` first.")
  session = json.loads(session_path.read_text(encoding="utf-8"))

  board_name = args.board or session.get("board", "board_A")
  board_spec = load_board_spec(board_name)
  board, detector = build_cv_charuco(board_spec)

  xml_path = Path(args.xml)
  K, D, res, fisheye = _load_camera_intrinsics(args.cameras_yaml, args.cam)
  kin = YamKinematics(xml_path)
  T_base_yam, tby_src = load_t_base_yam(T_BASE_YAM_PATH, xml_path)
  print(f"Loaded intrinsics for '{args.cam}' ({res[0]}x{res[1]}), xml={xml_path.name}, T_base_yam from {tby_src}")

  observations: list[HandEyeObservation] = []
  for fr in session["frames"]:
    img_path = session_dir / fr["rgb"]
    img = cv2.imread(str(img_path))
    if img is None:
      continue
    det = detect_charuco_corners(img, board, detector, min_corners=args.min_corners)
    if det is None:
      print(f"  [SKIP] {fr['rgb']}: fewer than {args.min_corners} corners detected")
      continue
    obj_pts, img_pts, _ = det
    T_cb, pnp_rms = solve_board_pnp(obj_pts, img_pts, K, D, fisheye=fisheye)
    if pnp_rms > args.max_pnp_rms:
      print(f"  [SKIP] {fr['rgb']}: PnP RMS {pnp_rms:.2f} px > {args.max_pnp_rms:.2f} px")
      continue
    q = np.asarray(fr["yam_q"], dtype=np.float64)
    T_rob = kin.fk_yam_ee(q) if args.mode == "eye_in_hand" else kin.fk_base_ee(q, T_base_yam)
    observations.append(
        HandEyeObservation(
            frame_id=str(fr["id"]),
            yam_q=q,
            T_robot_ee=T_rob,
            T_cam_board_pnp=T_cb,
            obj_pts=obj_pts,
            img_pts=img_pts,
            pnp_rms_px=pnp_rms,
        )
    )

  sol = solve_hand_eye_with_ba(observations, K, D, mode=args.mode, fisheye=fisheye)
  parent_body = args.parent_body or (
      "link_6" if args.mode == "eye_in_hand" else CAMERA_DEFAULT_PARENTS.get(args.cam, "base_link")
  )
  pos_cv, quat_cv = se3_to_pos_quat(sol.T_parent_cam_cv)
  pos_mj, quat_mj = se3_to_pos_quat(sol.T_parent_cam_mj)
  rpy_cv = rot_to_euler_zyx_deg(sol.T_parent_cam_cv[:3, :3])
  fovy = fovy_from_fy(float(K[1, 1]), res[1])

  print(f"\n=== Hand-Eye Calibration Result: {args.cam} ({args.mode}) ===")
  print(f"  Parent body         : {parent_body}")
  print(f"  Frames / corners    : {sol.num_frames} frames, {sol.num_corners_total} ChArUco corners")
  print(f"  Best initializer    : {sol.best_init_method} (init RMS = {sol.init_reproj_rms_px:.2f} px)")
  print(f"  After 2D BA         : final RMS = {sol.final_reproj_rms_px:.2f} px (max frame = {max(sol.per_frame_rms_px):.2f} px)")
  print(f"  OpenCV T_parent_cam : pos={np.round(pos_cv, 5).tolist()} m, euler_zyx={np.round(rpy_cv, 2).tolist()} deg")
  print(f"  MuJoCo <camera>     : pos={np.round(pos_mj, 5).tolist()}, quat={np.round(quat_mj, 6).tolist()}, fovy={fovy:.3f}")

  _save_camera_entry(
      args.cameras_yaml,
      args.cam,
      {
          "mode": args.mode,
          "parent_body": parent_body,
          "extrinsics_opencv": {
              "pos": [round(float(x), 6) for x in pos_cv],
              "quat_wxyz": [round(float(x), 6) for x in quat_cv],
              "T_parent_cam": sol.T_parent_cam_cv.tolist(),
          },
          "extrinsics_mujoco": {
              "pos": [round(float(x), 6) for x in pos_mj],
              "quat_wxyz": [round(float(x), 6) for x in quat_mj],
              "fovy_deg": round(fovy, 4),
              "resolution": [res[0], res[1]],
          },
          "calibration_metrics": {
              "init_method": sol.best_init_method,
              "init_reproj_rms_px": round(sol.init_reproj_rms_px, 4),
              "final_reproj_rms_px": round(sol.final_reproj_rms_px, 4),
              "num_frames": sol.num_frames,
              "num_corners": sol.num_corners_total,
          },
      },
  )
  print(f"  [OK] Updated {args.cameras_yaml}")

  if args.apply_xml:
    old_tag, new_tag = update_camera_in_xml(
        cam_name=args.cam,
        parent_body=parent_body,
        T_parent_cam_cv=sol.T_parent_cam_cv,
        fovy_deg=fovy,
        resolution=res,
        xml_path=xml_path,
    )
    print(f"  [OK] Updated {xml_path}:")
    print(f"       OLD: {old_tag}")
    print(f"       NEW: {new_tag}")


# ---------------------------------------------------------------------------
# Floor-Bridge & 3-Camera Consistency Subcommand
# ---------------------------------------------------------------------------


def solve_camera_via_bridge(
    ref_T_base_cam: np.ndarray,
    ref_T_cam_board_list: list[np.ndarray],
    target_T_cam_board_list: list[np.ndarray],
    target_obj_pts_list: list[np.ndarray],
    target_img_pts_list: list[np.ndarray],
    K_target: np.ndarray,
    D_target: np.ndarray,
    fisheye_target: bool = False,
) -> tuple[np.ndarray, float]:
  """Calibrates a fixed camera (`base_cam`) from shared views of a floor ChArUco board."""
  T_base_boards = [ref_T_base_cam @ T_rb for T_rb in ref_T_cam_board_list]
  T_base_target_samples = [
      T_bb @ se3_inv(T_tb) for T_bb, T_tb in zip(T_base_boards, target_T_cam_board_list)
  ]
  T0 = average_se3(T_base_target_samples)

  total_pts = sum(len(p) for p in target_obj_pts_list)

  def res_fn(dx: np.ndarray) -> np.ndarray:
    T_bt = T0 @ se3_from_vec6(dx)
    T_tb_inv_base = se3_inv(T_bt)
    out = np.empty(2 * total_pts, dtype=np.float64)
    off = 0
    for T_bb, obj_p, img_p in zip(T_base_boards, target_obj_pts_list, target_img_pts_list):
      proj = project_points_pinhole_or_fisheye(obj_p, T_tb_inv_base @ T_bb, K_target, D_target, fisheye=fisheye_target)
      diff = (proj - img_p).ravel()
      out[off:off + len(diff)] = diff
      off += len(diff)
    return out

  opt_dx, final_r = robust_least_squares(res_fn, np.zeros(6, dtype=np.float64), f_scale=2.0, max_nfev=150)
  T_opt = T0 @ se3_from_vec6(opt_dx)
  rms_px = float(np.sqrt(np.mean(np.sum(final_r.reshape(-1, 2) ** 2, axis=1))))
  return T_opt, rms_px


def cmd_bridge(args: argparse.Namespace) -> None:
  import cv2

  bridge_file = Path(args.bridge_json)
  spec_data = json.loads(bridge_file.read_text(encoding="utf-8"))
  board_spec = load_board_spec(spec_data.get("board", args.board))
  board, detector = build_cv_charuco(board_spec)
  xml_path = Path(args.xml)
  cfg = load_yaml_config(args.cameras_yaml)
  kin = YamKinematics(xml_path)
  T_base_yam, _ = load_t_base_yam(T_BASE_YAM_PATH, xml_path)

  def get_T_base_cam(cam_name: str, q_yam: list[float] | None) -> np.ndarray:
    cam = cfg["cameras"][cam_name]
    T_pc = np.asarray(cam["extrinsics_opencv"]["T_parent_cam"], dtype=np.float64).reshape(4, 4)
    if cam.get("parent_body") == "link_6":
      assert q_yam is not None, f"Need yam_q to evaluate eye-in-hand camera {cam_name}"
      return kin.fk_base_ee(q_yam, T_base_yam) @ T_pc
    return T_pc

  if args.verify_only:
    print("=== 3-Camera Floor Board Agreement Check (in base_link) ===")
    for idx, sample in enumerate(spec_data["samples"]):
      q = sample.get("yam_q")
      board_origins: dict[str, np.ndarray] = {}
      for cam_name, img_rel in sample["images"].items():
        K, D, _, fe = _load_camera_intrinsics(args.cameras_yaml, cam_name)
        img = cv2.imread(str(bridge_file.parent / img_rel))
        det = detect_charuco_corners(img, board, detector, min_corners=6)
        if det is None:
          print(f"  Sample {idx} [{cam_name}]: board not detected")
          continue
        T_cb, rms = solve_board_pnp(det[0], det[1], K, D, fisheye=fe)
        T_bb = get_T_base_cam(cam_name, q) @ T_cb
        board_origins[cam_name] = T_bb[:3, 3]
        print(
            f"  Sample {idx} [{cam_name:9s}]: board_origin_base = {np.round(T_bb[:3, 3], 4).tolist()} m "
            f"(z_floor = {T_bb[2, 3] * 1000.0:+.1f} mm, pnp={rms:.2f} px)"
        )
      names = list(board_origins.keys())
      for i in range(len(names)):
        for j in range(i + 1, len(names)):
          d_mm = float(np.linalg.norm(board_origins[names[i]] - board_origins[names[j]])) * 1000.0
          print(f"    -> Pairwise delta ({names[i]} vs {names[j]}): {d_mm:.2f} mm")
    return

  # Solve target camera from reference camera across all shared board placements
  ref_cam = args.ref_cam
  target_cam = args.target_cam
  K_ref, D_ref, _, fe_ref = _load_camera_intrinsics(args.cameras_yaml, ref_cam)
  K_tgt, D_tgt, res_tgt, fe_tgt = _load_camera_intrinsics(args.cameras_yaml, target_cam)

  ref_base_cams, ref_cbs, tgt_cbs, tgt_objs, tgt_imgs = [], [], [], [], []
  for sample in spec_data["samples"]:
    q = sample.get("yam_q")
    T_b_ref = get_T_base_cam(ref_cam, q)
    img_r = cv2.imread(str(bridge_file.parent / sample["images"][ref_cam]))
    img_t = cv2.imread(str(bridge_file.parent / sample["images"][target_cam]))
    det_r = detect_charuco_corners(img_r, board, detector, min_corners=6)
    det_t = detect_charuco_corners(img_t, board, detector, min_corners=6)
    if det_r is None or det_t is None:
      continue
    T_rb, _ = solve_board_pnp(det_r[0], det_r[1], K_ref, D_ref, fisheye=fe_ref)
    T_tb, _ = solve_board_pnp(det_t[0], det_t[1], K_tgt, D_tgt, fisheye=fe_tgt)
    ref_base_cams.append(T_b_ref)
    ref_cbs.append(T_rb)
    tgt_cbs.append(T_tb)
    tgt_objs.append(det_t[0])
    tgt_imgs.append(det_t[1])

  # Support stationary or moving reference camera per sample
  T_b_boards = [T_br @ T_rb for T_br, T_rb in zip(ref_base_cams, ref_cbs)]
  T_opt, rms_px = solve_camera_via_bridge(
      np.eye(4), T_b_boards, tgt_cbs, tgt_objs, tgt_imgs, K_tgt, D_tgt, fisheye_target=fe_tgt
  )
  T_mj = cv_cam_to_mj_cam(T_opt)
  pos_cv, quat_cv = se3_to_pos_quat(T_opt)
  pos_mj, quat_mj = se3_to_pos_quat(T_mj)
  fovy = fovy_from_fy(float(K_tgt[1, 1]), res_tgt[1])
  print(f"[OK] Bridged '{target_cam}' from '{ref_cam}' ({len(tgt_cbs)} placements, RMS={rms_px:.2f} px)")
  print(f"     pos={np.round(pos_cv, 5).tolist()} m, MuJoCo quat={np.round(quat_mj, 6).tolist()}")

  _save_camera_entry(
      args.cameras_yaml,
      target_cam,
      {
          "mode": f"bridge_from_{ref_cam}",
          "parent_body": "base_link",
          "extrinsics_opencv": {
              "pos": [round(float(x), 6) for x in pos_cv],
              "quat_wxyz": [round(float(x), 6) for x in quat_cv],
              "T_parent_cam": T_opt.tolist(),
          },
          "extrinsics_mujoco": {
              "pos": [round(float(x), 6) for x in pos_mj],
              "quat_wxyz": [round(float(x), 6) for x in quat_mj],
              "fovy_deg": round(fovy, 4),
              "resolution": [res_tgt[0], res_tgt[1]],
          },
          "calibration_metrics": {"bridge_reproj_rms_px": round(rms_px, 4), "num_placements": len(tgt_cbs)},
      },
  )
  if args.apply_xml:
    update_camera_in_xml(target_cam, "base_link", T_opt, fovy, res_tgt, xml_path)
    print(f"  [OK] Updated <camera name=\"{target_cam}\"> in {xml_path}")


# ---------------------------------------------------------------------------
# MuJoCo-on-RGB Visual Verification Overlay (Runs in Studio venv: mujoco+PIL!)
# ---------------------------------------------------------------------------


def cmd_verify_overlay(args: argparse.Namespace) -> None:
  """Renders calibrated MuJoCo `dragonbot.xml` camera & overlays edges onto real RGB."""
  import mujoco  # type: ignore
  from PIL import Image  # type: ignore

  session_dir = Path(args.session_dir)
  session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
  frames = session["frames"][: args.max_frames]
  if not frames:
    raise RuntimeError(f"No frames in {session_dir / 'session.json'}")

  model = mujoco.MjModel.from_xml_path(str(args.xml))
  data = mujoco.MjData(model)
  cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, args.cam)
  if cam_id < 0:
    raise ValueError(f"Camera '{args.cam}' not found in {args.xml}. Run `solve --apply-xml` first.")

  first_rgb = np.asarray(Image.open(session_dir / frames[0]["rgb"]).convert("RGB"))
  h, w = first_rgb.shape[:2]
  renderer = mujoco.Renderer(model, height=h, width=w)

  out_dir = Path(args.out_dir or (session_dir / "verify_overlays"))
  out_dir.mkdir(parents=True, exist_ok=True)

  for fr in frames:
    real_rgb = np.asarray(Image.open(session_dir / fr["rgb"]).convert("RGB"), dtype=np.float32)
    data.qpos[:] = 0.0
    data.qpos[3:9] = np.asarray(fr["yam_q"][:6], dtype=np.float64)
    mujoco.mj_forward(model, data)

    renderer.update_scene(data, camera=args.cam)
    sim_rgb = renderer.render().astype(np.float32)

    # Segmentation mask (robot foreground vs sky background)
    renderer.enable_segmentation_rendering()
    renderer.update_scene(data, camera=args.cam)
    seg = renderer.render()
    renderer.disable_segmentation_rendering()
    fg = (seg[:, :, 0] >= 0).astype(np.float32)

    # Simple Sobel edge detector on MuJoCo luminance + foreground silhouette
    lum = 0.299 * sim_rgb[:, :, 0] + 0.587 * sim_rgb[:, :, 1] + 0.114 * sim_rgb[:, :, 2]
    gx = np.abs(np.diff(lum, axis=1, prepend=lum[:, :1])) + 255.0 * np.abs(np.diff(fg, axis=1, prepend=fg[:, :1]))
    gy = np.abs(np.diff(lum, axis=0, prepend=lum[:1, :])) + 255.0 * np.abs(np.diff(fg, axis=0, prepend=fg[:1, :]))
    edges = (gx + gy) > 28.0

    # Alpha-blend rendered robot onto real RGB + neon-green edges
    overlay = real_rgb.copy()
    mask3 = fg[:, :, None]
    overlay = overlay * (1.0 - 0.35 * mask3) + sim_rgb * (0.35 * mask3)
    overlay[edges] = np.array([30.0, 255.0, 90.0], dtype=np.float32)

    # Side-by-side: [Real | Overlay | MuJoCo Render]
    combined = np.concatenate([real_rgb, overlay, sim_rgb], axis=1).clip(0, 255).astype(np.uint8)
    out_path = out_dir / f"verify_{args.cam}_{fr['id']}.png"
    Image.fromarray(combined).save(out_path)
    print(f"  [OK] Wrote {out_path}")

  renderer.close()
  print(f"[DONE] Inspect overlays in {out_dir} (target: green robot edges align within <= 3-5 px).")


# ---------------------------------------------------------------------------
# Full Offline Synthetic Verification (`mock` subcommand)
# ---------------------------------------------------------------------------


def cmd_mock(_args: argparse.Namespace) -> None:
  """Proves all 3 camera solvers, floor bridge, and OpenCV<->MuJoCo conversions on synthetic data."""
  import cv2

  print("=== Running Offline Synthetic Verification for calibrate_hand_eye.py ===")
  rng = np.random.default_rng(123)
  kin = YamKinematics(DRAGONBOT_XML)
  T_base_yam = kin.T_base_yam_xml.copy()

  board_A = load_board_spec("board_A")
  board_B = load_board_spec("board_B")
  cv_bA, _ = build_cv_charuco(board_A)
  cv_bB, _ = build_cv_charuco(board_B)
  obj_A = cv_bA.getChessboardCorners().astype(np.float64)
  obj_B = cv_bB.getChessboardCorners().astype(np.float64)

  # Realistic intrinsics (RealSense 640x480 and Logitech 640x360 with radial distortion)
  K_rs = np.array([[605.0, 0.0, 322.0], [0.0, 604.5, 241.0], [0.0, 0.0, 1.0]], dtype=np.float64)
  D_rs = np.array([-0.04, 0.02, 0.0, 0.0, 0.0], dtype=np.float64)
  K_logi = np.array([[520.0, 0.0, 318.0], [0.0, 519.0, 182.0], [0.0, 0.0, 1.0]], dtype=np.float64)
  D_logi = np.array([-0.12, 0.08, 0.001, -0.001, 0.0], dtype=np.float64)

  # 16 diverse YAM poses
  waypoints = [
      [0.00, 0.55, 0.85, 0.00, 0.00, 0.00],
      [0.35, 0.65, 0.95, 0.40, 0.35, 0.50],
      [-0.35, 0.65, 0.95, -0.40, -0.35, -0.50],
      [0.50, 0.85, 1.15, 0.55, -0.45, 0.85],
      [-0.50, 0.85, 1.15, -0.55, 0.45, -0.85],
      [0.20, 1.05, 1.40, -0.50, 0.50, 1.10],
      [-0.20, 1.05, 1.40, 0.50, -0.50, -1.10],
      [0.65, 0.70, 0.85, -0.35, 0.60, -0.60],
      [-0.65, 0.70, 0.85, 0.35, -0.60, 0.60],
      [0.05, 1.20, 1.65, 0.65, 0.25, 0.95],
      [0.40, 1.15, 1.60, -0.65, -0.55, -0.95],
      [-0.40, 1.15, 1.60, 0.65, 0.55, 0.95],
      [0.15, 0.90, 1.10, 0.80, -0.65, 0.30],
      [-0.15, 0.90, 1.10, -0.80, 0.65, -0.30],
      [0.55, 0.95, 1.30, 0.25, 0.70, -1.20],
      [-0.55, 0.95, 1.30, -0.25, -0.70, 1.20],
  ]

  # ---- Test 1: Wrist RealSense (Eye-in-Hand) ----
  # Board A fixed on a table in front of YAM; wrist camera mounted on link_6
  T_ee_cam_gt = make_se3(so3_exp(np.radians([-12.0, 2.5, -1.8])), [0.003, -0.072, 0.018])
  T_yam_boardA_gt = make_se3(so3_exp(np.radians([165.0, 8.0, 12.0])), [0.58, -0.04, 0.02])

  wrist_obs: list[HandEyeObservation] = []
  for idx, wp in enumerate(waypoints):
    T_ye = kin.fk_yam_ee(wp)
    T_cb_gt = se3_inv(T_ye @ T_ee_cam_gt) @ T_yam_boardA_gt
    # Ensure board sits comfortably in front of camera for synthetic projection
    if T_cb_gt[2, 3] < 0.15:
      continue
    uv = project_points_pinhole_or_fisheye(obj_A, T_cb_gt, K_rs, D_rs) + rng.normal(0.0, 0.25, size=(len(obj_A), 2))
    T_cb_pnp, rms = solve_board_pnp(obj_A, uv, K_rs, D_rs)
    wrist_obs.append(HandEyeObservation(f"{idx:02d}", np.array(wp), T_ye, T_cb_pnp, obj_A, uv, rms))

  sol_wrist = solve_hand_eye_with_ba(wrist_obs, K_rs, D_rs, mode="eye_in_hand")
  w_mm, w_deg = pose_error_mm_deg(sol_wrist.T_parent_cam_cv, T_ee_cam_gt)
  print(
      f"  [PASS] wrist_cam (eye_in_hand, {sol_wrist.num_frames} views, init={sol_wrist.best_init_method}): "
      f"err vs GT = {w_mm:.3f} mm, {w_deg:.4f} deg | BA RMS = {sol_wrist.final_reproj_rms_px:.3f} px"
  )
  assert w_mm < 1.5 and w_deg < 0.25

  # ---- Test 2: Head RealSense (Eye-to-Hand) ----
  # Head camera high on mast looking forward & down (+Z_cv forward-down toward workspace)
  R_head_cv = np.array([[0.0, -0.5, 0.8660254], [-1.0, 0.0, 0.0], [0.0, -0.8660254, -0.5]], dtype=np.float64)
  R_head_cv = R_head_cv @ so3_exp(np.radians([2.0, -1.5, 3.0]))
  T_base_head_gt = make_se3(R_head_cv, [0.04, 0.01, 1.05])
  T_ee_boardB_gt = make_se3(so3_exp(np.radians([95.0, -14.0, 172.0])), [0.025, 0.035, 0.090])

  head_obs: list[HandEyeObservation] = []
  for idx, wp in enumerate(waypoints):
    T_be = kin.fk_base_ee(wp, T_base_yam)
    T_cb_gt = se3_inv(T_base_head_gt) @ T_be @ T_ee_boardB_gt
    if T_cb_gt[2, 3] < 0.20:
      continue
    uv = project_points_pinhole_or_fisheye(obj_B, T_cb_gt, K_rs, D_rs) + rng.normal(0.0, 0.25, size=(len(obj_B), 2))
    T_cb_pnp, rms = solve_board_pnp(obj_B, uv, K_rs, D_rs)
    head_obs.append(HandEyeObservation(f"{idx:02d}", np.array(wp), T_be, T_cb_pnp, obj_B, uv, rms))

  sol_head = solve_hand_eye_with_ba(head_obs, K_rs, D_rs, mode="eye_to_hand")
  h_mm, h_deg = pose_error_mm_deg(sol_head.T_parent_cam_cv, T_base_head_gt)
  print(
      f"  [PASS] head_cam  (eye_to_hand, {sol_head.num_frames} views, init={sol_head.best_init_method}): "
      f"err vs GT = {h_mm:.3f} mm, {h_deg:.4f} deg | BA RMS = {sol_head.final_reproj_rms_px:.3f} px"
  )
  assert h_mm < 2.0 and h_deg < 0.25

  # ---- Test 3: Base Logitech via Floor ChArUco Bridge from Head Camera ----
  R_base_cv = np.array([[0.0, -0.7071068, 0.7071068], [-1.0, 0.0, 0.0], [0.0, -0.7071068, -0.7071068]], dtype=np.float64)
  T_base_logi_gt = make_se3(R_base_cv @ so3_exp(np.radians([-1.2, 2.4, -0.8])), [0.285, 0.004, 0.385])

  floor_placements = [
      make_se3(so3_exp(np.radians([0.0, 0.0, yaw])), [x, y, 0.0])
      for x, y, yaw in [(0.75, 0.00, 0.0), (0.85, 0.18, 20.0), (0.70, -0.16, -25.0), (0.95, -0.05, 10.0)]
  ]
  ref_cbs, tgt_cbs, tgt_objs, tgt_imgs = [], [], [], []
  for T_b_floor in floor_placements:
    T_hc_gt = se3_inv(T_base_head_gt) @ T_b_floor
    T_lc_gt = se3_inv(T_base_logi_gt) @ T_b_floor
    uv_h = project_points_pinhole_or_fisheye(obj_A, T_hc_gt, K_rs, D_rs) + rng.normal(0.0, 0.25, size=(len(obj_A), 2))
    uv_l = project_points_pinhole_or_fisheye(obj_A, T_lc_gt, K_logi, D_logi) + rng.normal(0.0, 0.30, size=(len(obj_A), 2))
    T_hb, _ = solve_board_pnp(obj_A, uv_h, K_rs, D_rs)
    T_lb, _ = solve_board_pnp(obj_A, uv_l, K_logi, D_logi)
    ref_cbs.append(T_hb)
    tgt_cbs.append(T_lb)
    tgt_objs.append(obj_A)
    tgt_imgs.append(uv_l)

  T_base_logi_est, br_rms = solve_camera_via_bridge(
      sol_head.T_parent_cam_cv, ref_cbs, tgt_cbs, tgt_objs, tgt_imgs, K_logi, D_logi
  )
  b_mm, b_deg = pose_error_mm_deg(T_base_logi_est, T_base_logi_gt)
  print(
      f"  [PASS] base_cam  (floor bridge from head_cam, 4 placements): "
      f"err vs GT = {b_mm:.3f} mm, {b_deg:.4f} deg | BA RMS = {br_rms:.3f} px"
  )
  assert b_mm < 2.5 and b_deg < 0.35

  # ---- Test 4: OpenCV <-> MuJoCo Optical Frame Round-Trip ----
  # A point directly in front of camera in OpenCV is [0, 0, +1]; in MuJoCo camera frame it must be [0, 0, -1].
  T_mj = cv_cam_to_mj_cam(T_base_head_gt)
  p_world = T_base_head_gt[:3, 3] + T_base_head_gt[:3, :3] @ np.array([0.1, -0.2, 1.0])
  p_in_mj = T_mj[:3, :3].T @ (p_world - T_mj[:3, 3])
  assert np.allclose(p_in_mj, [0.1, 0.2, -1.0], atol=1e-12), f"Bad CV->MJ axis conversion: {p_in_mj}"
  print("  [PASS] OpenCV (+X right, +Y down, +Z fwd) <-> MuJoCo (+X right, +Y up, -Z fwd) axis check exact!")
  print("ALL 3-CAMERA HAND-EYE & BRIDGE SYNTHETIC CHECKS PASSED!")


# ---------------------------------------------------------------------------
# CLI Entrypoint
# ---------------------------------------------------------------------------


def main() -> None:
  parser = argparse.ArgumentParser(description="DragonBot V0.2 3-camera ChArUco hand-eye toolkit.")
  sub = parser.add_subparsers(dest="cmd", required=True)

  # intrinsics
  p_intr = sub.add_parser("intrinsics", help="Read RealSense factory intrinsics or calibrate RGB camera")
  p_intr.add_argument("--cam", required=True, help="Camera name (wrist_cam, head_cam, base_cam)")
  p_intr.add_argument("--source", choices=("realsense", "opencv", "server"), required=True)
  p_intr.add_argument("--camera-port", type=int, default=18775, help="Robot-PC camera server tunnel port")
  p_intr.add_argument("--force-charuco", action="store_true", help="Force ChArUco intrinsics even for RealSense")
  p_intr.add_argument("--serial", type=str, default=None, help="RealSense serial number (optional)")
  p_intr.add_argument("--device", type=str, default="0", help="OpenCV device path or index")
  p_intr.add_argument("--image-dir", type=Path, default=None, help="Offline folder of ChArUco images")
  p_intr.add_argument("--board", type=str, default="board_A")
  p_intr.add_argument("--width", type=int, default=640)
  p_intr.add_argument("--height", type=int, default=480)
  p_intr.add_argument("--focus", type=int, default=0, help="Fixed focus for Logitech webcam")
  p_intr.add_argument("--fisheye", action="store_true", help="Use OpenCV fisheye camera model")
  p_intr.add_argument("--cameras-yaml", type=Path, default=CAMERAS_YAML_PATH)
  p_intr.set_defaults(func=cmd_intrinsics)

  # capture
  p_cap = sub.add_parser("capture", help="Capture synchronized camera RGB(+depth) & YAM joint states")
  p_cap.add_argument("--cam", required=True)
  p_cap.add_argument("--board", type=str, default="board_A")
  p_cap.add_argument("--source", choices=("realsense", "opencv", "server"), required=True)
  p_cap.add_argument("--camera-port", type=int, default=18775, help="Robot-PC camera server tunnel port")
  p_cap.add_argument("--serial", type=str, default=None)
  p_cap.add_argument("--device", type=str, default="0")
  p_cap.add_argument("--width", type=int, default=640)
  p_cap.add_argument("--height", type=int, default=480)
  p_cap.add_argument("--focus", type=int, default=0)
  p_cap.add_argument("--save-depth", action="store_true")
  p_cap.add_argument("--bridge-port", type=int, default=18765)
  p_cap.add_argument("--out-dir", type=Path, required=True)
  p_cap.set_defaults(func=cmd_capture)

  # solve
  p_sol = sub.add_parser("solve", help="Solve eye-in-hand or eye-to-hand extrinsics + 2D BA")
  p_sol.add_argument("--cam", required=True)
  p_sol.add_argument("--mode", choices=("eye_in_hand", "eye_to_hand"), required=True)
  p_sol.add_argument("--session-dir", type=Path, required=True)
  p_sol.add_argument("--board", type=str, default=None)
  p_sol.add_argument("--parent-body", type=str, default=None)
  p_sol.add_argument("--min-corners", type=int, default=6)
  p_sol.add_argument("--max-pnp-rms", type=float, default=3.5)
  p_sol.add_argument("--cameras-yaml", type=Path, default=CAMERAS_YAML_PATH)
  p_sol.add_argument("--xml", type=Path, default=DRAGONBOT_XML, help="Robot MJCF XML (e.g. simulation/dragonbot/dragonbot_v03.xml)")
  p_sol.add_argument("--apply-xml", action="store_true", help="Update <camera> in target XML")
  p_sol.set_defaults(func=cmd_solve)

  # bridge
  p_br = sub.add_parser("bridge", help="Floor ChArUco bridge solver or 3-camera agreement check")
  p_br.add_argument("--bridge-json", type=Path, required=True)
  p_br.add_argument("--board", type=str, default="board_A")
  p_br.add_argument("--ref-cam", type=str, default="head_cam")
  p_br.add_argument("--target-cam", type=str, default="base_cam")
  p_br.add_argument("--verify-only", action="store_true")
  p_br.add_argument("--cameras-yaml", type=Path, default=CAMERAS_YAML_PATH)
  p_br.add_argument("--xml", type=Path, default=DRAGONBOT_XML, help="Robot MJCF XML")
  p_br.add_argument("--apply-xml", action="store_true")
  p_br.set_defaults(func=cmd_bridge)

  # verify-overlay
  p_ov = sub.add_parser("verify-overlay", help="Overlay MuJoCo rendered arm/hand onto real RGB")
  p_ov.add_argument("--cam", required=True)
  p_ov.add_argument("--session-dir", type=Path, required=True)
  p_ov.add_argument("--xml", type=Path, default=DRAGONBOT_XML)
  p_ov.add_argument("--out-dir", type=Path, default=None)
  p_ov.add_argument("--max-frames", type=int, default=6)
  p_ov.set_defaults(func=cmd_verify_overlay)

  # mock
  p_mk = sub.add_parser("mock", help="Run full offline synthetic verification")
  p_mk.set_defaults(func=cmd_mock)

  args = parser.parse_args()
  args.func(args)


if __name__ == "__main__":
  main()

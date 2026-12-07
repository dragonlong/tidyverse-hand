#!/usr/bin/env python3
"""DragonBot V0.2 Multi-Camera RGB-D Streaming Server (runs on Robot PC).

Reads the camera registry from `config/cameras.yaml` (or `config/cameras.json`),
locks Intel RealSense RGB-D cameras strictly by serial number and V4L2 webcams by
`/dev/v4l/by-id/...`, aligns depth to color, and serves:

  1. Live dark-mode web dashboard:
       http://127.0.0.1:18775/
  2. Standard MJPEG video streams (browser / VLC / OpenCV):
       /stream/<cam>/rgb?fps=15
       /stream/<cam>/depth?fps=15&max_m=4.0
  3. High-speed lossless RGB-D binary API for MacBook Python clients:
       GET /api/cameras                      -> registry, intrinsics, live stats
       GET /api/health                       -> lightweight liveness JSON
       GET /api/frame/<cam>?depth=1          -> single DBRG packet (JPEG RGB + zlib uint16 depth)
       GET /api/frames?cams=a,b,c&depth=1    -> multi-cam DBMB bundle in 1 round-trip
       GET /stream/<cam>/rgbd?depth=1&fps=15 -> continuous DBRG binary stream

Bind defaults to 127.0.0.1:18775 for secure access over SSH port-forward:
    ssh -L 18775:127.0.0.1:18775 dragonx@dragonx-MINI-S.local

Usage:
    python3 scripts/hardware/camera_stream_server.py --check
    python3 scripts/hardware/camera_stream_server.py --port 18775
    python3 scripts/hardware/camera_stream_server.py --cams head_cam,wrist_cam,base_cam
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import sys
import threading
import time
from typing import Any, Optional
from urllib.parse import parse_qs, urlparse
import zlib

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG_PATH = REPO_ROOT / "config" / "cameras.yaml"

MAGIC_FRAME = b"DBRG"  # DragonBot RGB-D single frame packet
MAGIC_BUNDLE = b"DBMB"  # DragonBot Multi-camera Bundle
INV8_SCALE_MM = 38400.0  # Disparity-8bit scale: val = round(38400 / d_mm), 0.15m..5m (<2mm @ 0.4m)


# ---------------------------------------------------------------------------
# Zero-Dependency Camera Registry Loader
# ---------------------------------------------------------------------------


def load_camera_registry(config_path: Path = DEFAULT_CONFIG_PATH) -> dict[str, Any]:
  """Loads `config/cameras.yaml` (using PyYAML if available, else JSON sidecar)."""
  config_path = Path(config_path)
  if config_path.suffix == ".json" and config_path.exists():
    return json.loads(config_path.read_text(encoding="utf-8"))

  if config_path.exists():
    try:
      import yaml  # type: ignore

      return yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    except ImportError:
      pass

  json_sidecar = config_path.with_suffix(".json")
  if json_sidecar.exists():
    return json.loads(json_sidecar.read_text(encoding="utf-8"))

  # Fallback to calib_common simple YAML parser if present
  calib_dir = REPO_ROOT / "scripts" / "calibration"
  if str(calib_dir) not in sys.path:
    sys.path.insert(0, str(calib_dir))
  from calib_common import load_yaml_config  # noqa: E402

  return load_yaml_config(config_path)


# ---------------------------------------------------------------------------
# Binary Framing Helpers
# ---------------------------------------------------------------------------


def pack_rgbd_packet(
    cam_name: str,
    seq: int,
    timestamp: float,
    width: int,
    height: int,
    rgb_bytes_data: bytes,
    rgb_format: str,
    depth_zlib: Optional[bytes],
    depth_format: Optional[str],
    depth_scale: Optional[float],
    intrinsics: dict[str, Any],
) -> bytes:
  """Packs one camera frame into a compact binary DBRG packet."""
  header: dict[str, Any] = {
      "cam": cam_name,
      "seq": int(seq),
      "timestamp": float(timestamp),
      "width": int(width),
      "height": int(height),
      "rgb_format": rgb_format,
      "rgb_bytes": len(rgb_bytes_data),
      "has_depth": depth_zlib is not None,
      "depth_format": depth_format if depth_zlib is not None else None,
      "depth_bytes": len(depth_zlib) if depth_zlib is not None else 0,
      "depth_scale": float(depth_scale) if depth_scale is not None else None,
      "intrinsics": intrinsics,
  }
  if depth_zlib is not None and depth_format == "zlib_inv8":
    header["depth_inv8_scale"] = INV8_SCALE_MM
  hdr_bytes = json.dumps(header, separators=(",", ":")).encode("utf-8")
  parts = [MAGIC_FRAME, struct.pack(">I", len(hdr_bytes)), hdr_bytes, rgb_bytes_data]
  if depth_zlib:
    parts.append(depth_zlib)
  return b"".join(parts)


def colorize_depth(depth_u16: np.ndarray, depth_scale: float, max_m: float = 4.0) -> np.ndarray:
  """Converts uint16 metric depth into a high-contrast Turbo BGR visualization."""
  max_raw = max(max_m / max(depth_scale, 1e-6), 1.0)
  scaled = np.clip(depth_u16.astype(np.float32) * (255.0 / max_raw), 0, 255).astype(np.uint8)
  vis = cv2.applyColorMap(scaled, cv2.COLORMAP_TURBO)
  vis[depth_u16 == 0] = (18, 18, 22)
  return vis


# ---------------------------------------------------------------------------
# Per-Camera Worker Threads
# ---------------------------------------------------------------------------


@dataclass
class FrameCache:
  seq: int = 0
  timestamp: float = 0.0
  bgr: Optional[np.ndarray] = None
  depth_u16: Optional[np.ndarray] = None
  # Lazily populated caches keyed by (seq, param)
  rgb_jpeg_seq: int = -1
  rgb_jpeg_q: int = -1
  rgb_jpeg: bytes = b""
  depth_zlib_seq: int = -1
  depth_zlib: bytes = b""
  depth_vis_seq: int = -1
  depth_vis_max_m: float = -1.0
  depth_vis_jpeg: bytes = b""


class CameraWorker:
  """Base resilient per-camera capture thread with lazy encoding caches."""

  def __init__(self, name: str, cfg: dict[str, Any], jpeg_quality: int = 85) -> None:
    self.name = name
    self.cfg = cfg
    stream_cfg = cfg.get("stream", {}) or {}
    self.req_width = int(stream_cfg.get("width", 640))
    self.req_height = int(stream_cfg.get("height", 480))
    self.req_fps = int(stream_cfg.get("fps", 30))
    self.fallback_fps = int(stream_cfg.get("fallback_fps", 15))
    self.jpeg_quality = int(stream_cfg.get("jpeg_quality", jpeg_quality))

    self._lock = threading.Lock()
    self._cond = threading.Condition(self._lock)
    self._stop_evt = threading.Event()
    self._cache = FrameCache()

    # Live runtime metadata
    self.online: bool = False
    self.last_error: str = ""
    self.actual_width: int = self.req_width
    self.actual_height: int = self.req_height
    self.actual_fps_cfg: int = self.req_fps
    self.measured_fps: float = 0.0
    self.usb_type: str = str(cfg.get("usb_type_detected", "unknown"))
    self.depth_scale: Optional[float] = cfg.get("depth_scale")
    self.intrinsics: dict[str, Any] = dict(cfg.get("intrinsics", {}) or {})
    self._fps_times: list[float] = []
    # Demand tracking: skip expensive CPU depth alignment when no client requested depth recently
    self._last_depth_demand_ts: float = 0.0
    self._depth_demand_hold_s: float = 3.0
    self.depth_align_active: bool = False

    self._thread = threading.Thread(target=self._run_loop, name=f"cam-{name}", daemon=True)

  def touch_depth_demand(self, wait_ready: bool = False, timeout: float = 1.2) -> None:
    """Marks depth as actively needed and optionally waits for the next aligned frame."""
    if not self.cfg.get("has_depth", False):
      return
    self._last_depth_demand_ts = time.monotonic()
    if not wait_ready:
      return
    deadline = time.monotonic() + timeout
    with self._cond:
      while not self._stop_evt.is_set() and self._cache.depth_u16 is None:
        rem = deadline - time.monotonic()
        if rem <= 0:
          break
        self._cond.wait(timeout=rem)

  def start(self) -> None:
    self._thread.start()

  def stop(self) -> None:
    self._stop_evt.set()
    with self._cond:
      self._cond.notify_all()
    self._thread.join(timeout=3.0)

  def _publish_frame(self, bgr: np.ndarray, depth_u16: Optional[np.ndarray], ts: float) -> None:
    now_mono = time.monotonic()
    with self._cond:
      self._cache.seq += 1
      self._cache.timestamp = ts
      self._cache.bgr = bgr
      self._cache.depth_u16 = depth_u16
      self.online = True
      self.last_error = ""
      self._fps_times.append(now_mono)
      cutoff = now_mono - 2.0
      while self._fps_times and self._fps_times[0] < cutoff:
        self._fps_times.pop(0)
      if len(self._fps_times) >= 2:
        dt = self._fps_times[-1] - self._fps_times[0]
        self.measured_fps = (len(self._fps_times) - 1) / max(dt, 1e-3)
      self._cond.notify_all()

  def _set_offline(self, err: str) -> None:
    with self._cond:
      self.online = False
      self.last_error = err
      self.measured_fps = 0.0
      self._cond.notify_all()

  def get_status(self) -> dict[str, Any]:
    with self._lock:
      age_s = (time.time() - self._cache.timestamp) if self._cache.timestamp > 0 else -1.0
      return {
          "name": self.name,
          "role": self.cfg.get("role", ""),
          "type": self.cfg.get("type", ""),
          "model": self.cfg.get("model", ""),
          "serial": self.cfg.get("serial", ""),
          "device": self.cfg.get("device"),
          "parent_body": self.cfg.get("parent_body", "base_link"),
          "has_depth": bool(self.cfg.get("has_depth", False)),
          "depth_scale": self.depth_scale,
          "mount_note": self.cfg.get("mount_note", ""),
          "online": self.online and (0.0 <= age_s < 3.0),
          "seq": self._cache.seq,
          "age_s": round(age_s, 3) if age_s >= 0 else -1.0,
          "fps": round(self.measured_fps, 1),
          "width": self.actual_width,
          "height": self.actual_height,
          "configured_fps": self.actual_fps_cfg,
          "usb_type": self.usb_type,
          "depth_align_active": self.depth_align_active,
          "error": self.last_error,
          "intrinsics": self.intrinsics,
      }

  def wait_for_seq(self, last_seq: int, timeout: float = 1.0) -> int:
    deadline = time.monotonic() + timeout
    with self._cond:
      while not self._stop_evt.is_set() and self._cache.seq <= last_seq:
        rem = deadline - time.monotonic()
        if rem <= 0:
          break
        self._cond.wait(timeout=rem)
      return self._cache.seq

  def get_rgb_jpeg(self, quality: Optional[int] = None, scale: float = 1.0) -> tuple[int, bytes]:
    q = int(quality if quality is not None else self.jpeg_quality)
    q = max(30, min(98, q))
    sc = max(0.25, min(1.0, float(scale)))
    with self._lock:
      seq = self._cache.seq
      bgr = self._cache.bgr
      if bgr is None:
        return 0, b""
      if sc >= 0.999 and self._cache.rgb_jpeg_seq == seq and self._cache.rgb_jpeg_q == q:
        return seq, self._cache.rgb_jpeg
    img = bgr
    if sc < 0.999:
      nw = max(16, int(round(bgr.shape[1] * sc)))
      nh = max(16, int(round(bgr.shape[0] * sc)))
      img = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_AREA)
    ok, enc = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), q])
    data = enc.tobytes() if ok else b""
    if sc >= 0.999:
      with self._lock:
        if self._cache.seq == seq:
          self._cache.rgb_jpeg_seq = seq
          self._cache.rgb_jpeg_q = q
          self._cache.rgb_jpeg = data
    return seq, data

  def get_depth_vis_jpeg(self, max_m: float = 4.0, quality: int = 80, scale: float = 1.0) -> tuple[int, bytes]:
    self.touch_depth_demand(wait_ready=True, timeout=0.6)
    sc = max(0.25, min(1.0, float(scale)))
    with self._lock:
      seq = self._cache.seq
      depth = self._cache.depth_u16
      dscale = self.depth_scale or 0.001
      if depth is None:
        return 0, b""
      if sc >= 0.999 and self._cache.depth_vis_seq == seq and abs(self._cache.depth_vis_max_m - max_m) < 1e-3:
        return seq, self._cache.depth_vis_jpeg
    d_in = depth
    if sc < 0.999:
      nw = max(16, int(round(depth.shape[1] * sc)))
      nh = max(16, int(round(depth.shape[0] * sc)))
      d_in = cv2.resize(depth, (nw, nh), interpolation=cv2.INTER_NEAREST)
    vis = colorize_depth(d_in, dscale, max_m=max_m)
    ok, enc = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    data = enc.tobytes() if ok else b""
    if sc >= 0.999:
      with self._lock:
        if self._cache.seq == seq:
          self._cache.depth_vis_seq = seq
          self._cache.depth_vis_max_m = max_m
          self._cache.depth_vis_jpeg = data
    return seq, data

  def get_rgbd_packet(
      self,
      include_depth: bool = True,
      rgb_quality: Optional[int] = None,
      scale: float = 1.0,
      rgb_format: str = "jpeg",
      depth_mode: str = "exact16",
  ) -> tuple[int, bytes]:
    q = int(rgb_quality if rgb_quality is not None else self.jpeg_quality)
    q = max(30, min(98, q))
    sc = max(0.25, min(1.0, float(scale)))
    rgb_fmt = "png" if str(rgb_format).lower() == "png" else "jpeg"
    d_mode = "inv8" if str(depth_mode).lower() == "inv8" else "exact16"

    if include_depth and self.cfg.get("has_depth", False):
      self.touch_depth_demand(wait_ready=True, timeout=1.0)

    with self._lock:
      seq = self._cache.seq
      ts = self._cache.timestamp
      bgr = self._cache.bgr
      depth = self._cache.depth_u16
      dscale = self.depth_scale
      intr = dict(self.intrinsics)
      if bgr is None:
        return 0, b""
      cached_rgb = (
          self._cache.rgb_jpeg
          if (rgb_fmt == "jpeg" and sc >= 0.999 and self._cache.rgb_jpeg_seq == seq and self._cache.rgb_jpeg_q == q)
          else None
      )
      cached_depth = (
          self._cache.depth_zlib
          if (d_mode == "exact16" and sc >= 0.999 and self._cache.depth_zlib_seq == seq)
          else None
      )

    h0, w0 = bgr.shape[:2]
    if sc < 0.999:
      w = max(16, int(round(w0 * sc)))
      h = max(16, int(round(h0 * sc)))
      sx = w / float(w0)
      sy = h / float(h0)
      bgr_use = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA)
      depth_use = cv2.resize(depth, (w, h), interpolation=cv2.INTER_NEAREST) if (include_depth and depth is not None) else None
      if intr:
        intr = dict(intr)
        intr["width"] = w
        intr["height"] = h
        if "fx" in intr:
          intr["fx"] = round(float(intr["fx"]) * sx, 4)
        if "fy" in intr:
          intr["fy"] = round(float(intr["fy"]) * sy, 4)
        if "cx" in intr:
          intr["cx"] = round(float(intr["cx"]) * sx, 4)
        if "cy" in intr:
          intr["cy"] = round(float(intr["cy"]) * sy, 4)
    else:
      w, h = w0, h0
      bgr_use = bgr
      depth_use = depth if include_depth else None

    if cached_rgb is None:
      if rgb_fmt == "png":
        ok, enc = cv2.imencode(".png", bgr_use, [int(cv2.IMWRITE_PNG_COMPRESSION), 1])
      else:
        ok, enc = cv2.imencode(".jpg", bgr_use, [int(cv2.IMWRITE_JPEG_QUALITY), q])
      cached_rgb = enc.tobytes() if ok else b""
      if rgb_fmt == "jpeg" and sc >= 0.999:
        with self._lock:
          if self._cache.seq == seq:
            self._cache.rgb_jpeg_seq = seq
            self._cache.rgb_jpeg_q = q
            self._cache.rgb_jpeg = cached_rgb

    depth_bytes: Optional[bytes] = None
    depth_fmt: Optional[str] = None
    if include_depth and depth_use is not None:
      if d_mode == "inv8":
        # Disparity-quantized 8-bit (~3.8x smaller; <2mm @ 0.4m, ~15mm @ 1.5m)
        d_mm = depth_use.astype(np.float32) * (float(dscale or 0.001) * 1000.0)
        inv = np.where(d_mm > 0.0, np.clip(np.round(INV8_SCALE_MM / np.maximum(d_mm, 150.0)), 1, 255), 0).astype(np.uint8)
        depth_bytes = zlib.compress(np.ascontiguousarray(inv).tobytes(), level=1)
        depth_fmt = "zlib_inv8"
      else:
        if cached_depth is None:
          raw_le = np.ascontiguousarray(depth_use, dtype="<u2").tobytes()
          cached_depth = zlib.compress(raw_le, level=1)
          if sc >= 0.999:
            with self._lock:
              if self._cache.seq == seq:
                self._cache.depth_zlib_seq = seq
                self._cache.depth_zlib = cached_depth
        depth_bytes = cached_depth
        depth_fmt = "zlib_u16_le"

    pkt = pack_rgbd_packet(
        cam_name=self.name,
        seq=seq,
        timestamp=ts,
        width=w,
        height=h,
        rgb_bytes_data=cached_rgb,
        rgb_format=rgb_fmt,
        depth_zlib=depth_bytes,
        depth_format=depth_fmt,
        depth_scale=dscale,
        intrinsics=intr,
    )
    return seq, pkt

  def _run_loop(self) -> None:
    raise NotImplementedError


class RealSenseCameraWorker(CameraWorker):
  """Serial-locked Intel RealSense RGB-D worker with color-aligned depth."""

  def _run_loop(self) -> None:
    import pyrealsense2 as rs  # type: ignore

    serial = str(self.cfg.get("serial", "")).strip()
    if not serial:
      self._set_offline("Missing 'serial' in config/cameras.yaml")
      return

    stream_cfg = self.cfg.get("stream", {}) or {}
    align_to_color = bool(stream_cfg.get("align_depth_to_color", True))

    while not self._stop_evt.is_set():
      pipe = None
      try:
        # Check live USB speed before picking profile
        ctx = rs.context()
        dev_match = None
        for d in ctx.query_devices():
          try:
            if d.get_info(rs.camera_info.serial_number) == serial:
              dev_match = d
              break
          except Exception:
            continue
        if dev_match is None:
          self._set_offline(f"RealSense serial {serial} not connected")
          self._stop_evt.wait(2.0)
          continue

        try:
          self.usb_type = dev_match.get_info(rs.camera_info.usb_type_descriptor)
        except Exception:
          self.usb_type = "unknown"

        # Try requested (W, H, fps), then fallback fps, then lower resolution if USB 2.1 constrained
        candidates = [
            (self.req_width, self.req_height, self.req_fps),
            (self.req_width, self.req_height, self.fallback_fps),
            (640, 480, 15),
            (424, 240, 15),
        ]
        # On USB 2.1, prefer fallback_fps if requested > 15 and 30 fails; try requested first
        prof = None
        last_exc: Optional[Exception] = None
        for w, h, fps in candidates:
          if self._stop_evt.is_set():
            return
          pipe = rs.pipeline()
          cfg = rs.config()
          cfg.enable_device(serial)
          cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
          cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
          try:
            prof = pipe.start(cfg)
            self.actual_width = w
            self.actual_height = h
            self.actual_fps_cfg = fps
            break
          except Exception as exc:
            last_exc = exc
            try:
              pipe.stop()
            except Exception:
              pass
            pipe = None

        if prof is None or pipe is None:
          self._set_offline(f"RealSense {serial} start failed: {last_exc}")
          self._stop_evt.wait(2.0)
          continue

        # Extract live EEPROM intrinsics & depth scale from active stream
        dev = prof.get_device()
        depth_sensor = dev.first_depth_sensor()
        visual_preset = stream_cfg.get("visual_preset")
        if visual_preset is not None and depth_sensor.supports(rs.option.visual_preset):
          try:
            depth_sensor.set_option(rs.option.visual_preset, float(visual_preset))
          except Exception:
            pass
        laser_power = stream_cfg.get("laser_power")
        if laser_power is not None and depth_sensor.supports(rs.option.laser_power):
          try:
            rng = depth_sensor.get_option_range(rs.option.laser_power)
            lp = max(rng.min, min(rng.max, float(laser_power)))
            depth_sensor.set_option(rs.option.laser_power, lp)
          except Exception:
            pass
        self.depth_scale = float(depth_sensor.get_depth_scale())
        cvsp = prof.get_stream(rs.stream.color).as_video_stream_profile()
        ci = cvsp.get_intrinsics()
        fovy_deg = math.degrees(2.0 * math.atan2(0.5 * float(ci.height), float(ci.fy)))
        self.intrinsics = {
            "model": "pinhole",
            "source": "realsense_factory_eeprom",
            "calibrated": True,
            "device_name": dev.get_info(rs.camera_info.name),
            "width": int(ci.width),
            "height": int(ci.height),
            "fx": round(float(ci.fx), 4),
            "fy": round(float(ci.fy), 4),
            "cx": round(float(ci.ppx), 4),
            "cy": round(float(ci.ppy), 4),
            "dist_coeffs": [round(float(x), 6) for x in ci.coeffs],
            "fovy_deg": round(fovy_deg, 4),
        }

        align = rs.align(rs.stream.color) if align_to_color else None
        usb_note = " [WARNING: USB 2.1 — move to USB 3.x for HD]" if self.usb_type.startswith("2") else ""
        print(
            f"[OK] {self.name}: {self.intrinsics['device_name']} (S/N {serial}, USB {self.usb_type}) "
            f"streaming {self.actual_width}x{self.actual_height}@{self.actual_fps_cfg}fps "
            f"depth_scale={self.depth_scale:.6f}{usb_note}",
            flush=True,
        )

        # Warm up 5 frames for auto-exposure settling
        for _ in range(5):
          if self._stop_evt.is_set():
            break
          pipe.wait_for_frames(3000)

        while not self._stop_evt.is_set():
          fs = pipe.wait_for_frames(2500)
          need_depth = (time.monotonic() - self._last_depth_demand_ts) < self._depth_demand_hold_s
          self.depth_align_active = need_depth
          if need_depth and align is not None:
            fs = align.process(fs)
          cf = fs.get_color_frame()
          if not cf:
            continue
          ts = time.time()
          bgr = np.asanyarray(cf.get_data()).copy()
          depth_u16: Optional[np.ndarray] = None
          if need_depth:
            df = fs.get_depth_frame()
            if df:
              depth_u16 = np.asanyarray(df.get_data()).copy()
          self._publish_frame(bgr, depth_u16, ts)

      except Exception as exc:
        self._set_offline(f"RealSense error: {exc}")
        print(f"[WARN] {self.name} ({serial}): {exc} — reconnecting in 1.5s", flush=True)
        self._stop_evt.wait(1.5)
      finally:
        if pipe is not None:
          try:
            pipe.stop()
          except Exception:
            pass


class V4L2CameraWorker(CameraWorker):
  """By-ID locked V4L2 webcam worker (e.g., Logitech C930e base_cam)."""

  def _run_loop(self) -> None:
    dev_path = str(self.cfg.get("device", "")).strip()
    stream_cfg = self.cfg.get("stream", {}) or {}
    fourcc = str(stream_cfg.get("fourcc", "MJPG"))
    autofocus = bool(stream_cfg.get("autofocus", False))
    focus = int(stream_cfg.get("focus", 0))

    while not self._stop_evt.is_set():
      cap = None
      try:
        if not dev_path or not os.path.exists(dev_path):
          self._set_offline(f"V4L2 device not found: {dev_path}")
          self._stop_evt.wait(2.0)
          continue

        cap = cv2.VideoCapture(dev_path, cv2.CAP_V4L2)
        if not cap.isOpened():
          cap = cv2.VideoCapture(dev_path)
        if not cap.isOpened():
          self._set_offline(f"Failed to open V4L2 device: {dev_path}")
          self._stop_evt.wait(2.0)
          continue

        if len(fourcc) == 4:
          cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.req_width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.req_height)
        cap.set(cv2.CAP_PROP_FPS, self.req_fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 1 if autofocus else 0)
        if not autofocus:
          for _ in range(10):
            cap.read()
            cap.set(cv2.CAP_PROP_FOCUS, focus)

        self.actual_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or self.req_width
        self.actual_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or self.req_height
        self.actual_fps_cfg = int(round(cap.get(cv2.CAP_PROP_FPS) or self.req_fps))
        print(
            f"[OK] {self.name}: {self.cfg.get('model', 'V4L2')} ({dev_path}) "
            f"streaming {self.actual_width}x{self.actual_height}@{self.actual_fps_cfg}fps "
            f"(AF={'on' if autofocus else 'off'}, focus={focus})",
            flush=True,
        )

        fail_count = 0
        while not self._stop_evt.is_set():
          ok, frame = cap.read()
          if not ok or frame is None:
            fail_count += 1
            if fail_count >= 15:
              raise RuntimeError("V4L2 read timed out (15 consecutive failures)")
            time.sleep(0.02)
            continue
          fail_count = 0
          self._publish_frame(frame, None, time.time())

      except Exception as exc:
        self._set_offline(f"V4L2 error: {exc}")
        print(f"[WARN] {self.name}: {exc} — reconnecting in 1.5s", flush=True)
        self._stop_evt.wait(1.5)
      finally:
        if cap is not None:
          try:
            cap.release()
          except Exception:
            pass


# ---------------------------------------------------------------------------
# Dark-Mode Live Browser Dashboard HTML
# ---------------------------------------------------------------------------

DASHBOARD_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>DragonBot V0.2 — Live RGB-D Cameras</title>
<style>
  :root {
    --bg: #0d1117; --card: #161b22; --border: #30363d;
    --text: #e6edf3; --muted: #8b949e; --ok: #3fb950;
    --warn: #d29922; --err: #f85149; --accent: #58a6ff;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
         background: var(--bg); color: var(--text); padding: 16px 20px; }
  header { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
           gap: 12px; border-bottom: 1px solid var(--border); padding-bottom: 12px; margin-bottom: 16px; }
  h1 { margin: 0; font-size: 1.25rem; font-weight: 600; display: flex; align-items: center; gap: 10px; }
  .pill { font-size: 0.75rem; padding: 2px 8px; border-radius: 999px; font-weight: 600;
          border: 1px solid var(--border); background: #21262d; }
  .pill.ok { color: var(--ok); border-color: rgba(63,185,80,.4); }
  .pill.warn { color: var(--warn); border-color: rgba(210,153,34,.4); }
  .pill.err { color: var(--err); border-color: rgba(248,81,73,.4); }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(460px, 1fr)); gap: 16px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 10px; overflow: hidden; }
  .card-head { display: flex; justify-content: space-between; align-items: center; padding: 10px 14px;
               border-bottom: 1px solid var(--border); gap: 8px; }
  .card-title { font-weight: 600; font-size: 0.98rem; }
  .card-sub { color: var(--muted); font-size: 0.78rem; margin-top: 2px; }
  .streams { display: grid; grid-template-columns: 1fr 1fr; gap: 2px; background: #010409; }
  .streams.single { grid-template-columns: 1fr; }
  .pane { position: relative; background: #000; aspect-ratio: 4 / 3; overflow: hidden; }
  .pane img { width: 100%; height: 100%; object-fit: contain; display: block; transition: transform .15s; }
  .pane img.rot180 { transform: rotate(180deg); }
  .tag { position: absolute; top: 6px; left: 6px; font-size: 0.7rem; padding: 2px 6px; border-radius: 4px;
         background: rgba(13,17,23,.78); color: var(--text); border: 1px solid rgba(255,255,255,.15); }
  .meta { padding: 10px 14px; font-size: 0.78rem; color: var(--muted); display: flex; flex-direction: column; gap: 4px; }
  .meta code { color: var(--accent); font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }
  .controls { display: flex; gap: 6px; align-items: center; }
  button { background: #21262d; color: var(--text); border: 1px solid var(--border);
           border-radius: 6px; padding: 4px 8px; font-size: 0.75rem; cursor: pointer; }
  button:hover { border-color: var(--accent); }
  button.active { background: #1f6feb; border-color: #388bfd; color: #fff; }
</style>
</head>
<body>
<header>
  <h1>DragonBot V0.2 — Live Multi-Camera RGB-D Stream <span id="global-status" class="pill">Connecting...</span></h1>
  <div class="controls">
    <span style="color:var(--muted);font-size:0.8rem">Res:</span>
    <select id="scale-select" style="background:#21262d;color:var(--text);border:1px solid var(--border);border-radius:6px;padding:4px 6px;">
      <option value="0.5" selected>320×240 (Fast WiFi)</option>
      <option value="0.75">480×360</option>
      <option value="1.0">640×480 (Full)</option>
    </select>
    <span style="color:var(--muted);font-size:0.8rem">FPS:</span>
    <select id="fps-select" style="background:#21262d;color:var(--text);border:1px solid var(--border);border-radius:6px;padding:4px 6px;">
      <option value="5">5 fps</option>
      <option value="10" selected>10 fps</option>
      <option value="15">15 fps</option>
      <option value="30">30 fps</option>
    </select>
    <a href="/api/cameras" target="_blank" style="color:var(--accent);font-size:0.8rem;text-decoration:none;">/api/cameras JSON</a>
  </div>
</header>
<div id="grid" class="grid"></div>
<script>
const rotState = {};
let built = false;

function toggleRot(cam) {
  rotState[cam] = !rotState[cam];
  document.querySelectorAll(`[data-cam-img="${cam}"]`).forEach(el => {
    el.classList.toggle('rot180', !!rotState[cam]);
  });
  const btn = document.getElementById(`rot-btn-${cam}`);
  if (btn) btn.classList.toggle('active', !!rotState[cam]);
}

function buildCards(cams, fps, scale) {
  const grid = document.getElementById('grid');
  grid.innerHTML = '';
  Object.values(cams).forEach(c => {
    const card = document.createElement('div');
    card.className = 'card';
    const hasDepth = c.has_depth;
    card.innerHTML = `
      <div class="card-head">
        <div>
          <div class="card-title">${c.name} <span class="pill" id="badge-${c.name}">...</span></div>
          <div class="card-sub">${c.model} &middot; S/N <code>${c.serial || 'n/a'}</code> &middot; parent: <code>${c.parent_body}</code></div>
        </div>
        <div class="controls">
          <button id="rot-btn-${c.name}" onclick="toggleRot('${c.name}')" title="Display-only 180° flip (raw stream stays native)">Flip 180°</button>
        </div>
      </div>
      <div class="streams ${hasDepth ? '' : 'single'}">
        <div class="pane">
          <img data-cam-img="${c.name}" src="/stream/${c.name}/rgb?fps=${fps}&scale=${scale}&quality=72" alt="${c.name} RGB"/>
          <span class="tag">RGB</span>
        </div>
        ${hasDepth ? `
        <div class="pane">
          <img data-cam-img="${c.name}" src="/stream/${c.name}/depth?fps=${fps}&scale=${scale}&quality=72&max_m=4.0" alt="${c.name} Depth"/>
          <span class="tag">Aligned Depth (0–4.0 m)</span>
        </div>` : ''}
      </div>
      <div class="meta" id="meta-${c.name}"></div>
    `;
    grid.appendChild(card);
  });
  built = true;
}

async function poll() {
  try {
    const res = await fetch('/api/cameras');
    const data = await res.json();
    const cams = data.cameras || {};
    const fps = document.getElementById('fps-select').value;
    const scale = document.getElementById('scale-select').value;
    if (!built) buildCards(cams, fps, scale);
    let nOnline = 0, nTotal = 0;
    Object.values(cams).forEach(c => {
      nTotal++;
      if (c.online) nOnline++;
      const b = document.getElementById(`badge-${c.name}`);
      if (b) {
        b.textContent = c.online ? `${c.fps} fps · ${c.width}×${c.height}` : 'OFFLINE';
        b.className = 'pill ' + (c.online ? 'ok' : 'err');
      }
      const m = document.getElementById(`meta-${c.name}`);
      if (m) {
        const intr = c.intrinsics || {};
        const usbWarn = (c.type === 'realsense_rgbd' && String(c.usb_type).startsWith('2'))
          ? ` <span class="pill warn">USB ${c.usb_type}</span>` : ` <span>USB ${c.usb_type}</span>`;
        m.innerHTML = `
          <div>Role: <code>${c.role}</code> &middot;${usbWarn} &middot; Intrinsics: <code>fx=${intr.fx || '?'} fy=${intr.fy || '?'} fovy=${intr.fovy_deg || '?'}°</code> (${intr.source || 'n/a'})</div>
          <div>${c.mount_note || ''}</div>
          ${c.error ? `<div style="color:var(--err)">Error: ${c.error}</div>` : ''}
        `;
      }
    });
    const gs = document.getElementById('global-status');
    gs.textContent = `${nOnline}/${nTotal} Cameras Online`;
    gs.className = 'pill ' + (nOnline === nTotal ? 'ok' : (nOnline > 0 ? 'warn' : 'err'));
  } catch (e) {
    const gs = document.getElementById('global-status');
    gs.textContent = 'Server Disconnected';
    gs.className = 'pill err';
  }
}

document.getElementById('fps-select').addEventListener('change', () => {
  built = false;
  poll();
});
document.getElementById('scale-select').addEventListener('change', () => {
  built = false;
  poll();
});
poll();
setInterval(poll, 2000);
</script>
</body>
</html>
"""


# ---------------------------------------------------------------------------
# Threaded HTTP Server
# ---------------------------------------------------------------------------


class CameraHTTPServer(ThreadingHTTPServer):
  allow_reuse_address = True
  daemon_threads = True

  def __init__(self, addr: tuple[str, int], workers: dict[str, CameraWorker]) -> None:
    self.workers = workers
    super().__init__(addr, CameraRequestHandler)


class CameraRequestHandler(BaseHTTPRequestHandler):
  protocol_version = "HTTP/1.1"

  def log_message(self, format: str, *args: Any) -> None:
    # Keep stdout clean for hardware health logs
    return

  def _send_bytes(self, body: bytes, content_type: str, status: int = HTTPStatus.OK) -> None:
    self.send_response(status)
    self.send_header("Content-Type", content_type)
    self.send_header("Content-Length", str(len(body)))
    self.send_header("Cache-Control", "no-store")
    self.end_headers()
    self.wfile.write(body)

  def _send_json(self, obj: Any, status: int = HTTPStatus.OK) -> None:
    body = json.dumps(obj, indent=2).encode("utf-8")
    self._send_bytes(body, "application/json; charset=utf-8", status=status)

  def do_GET(self) -> None:
    parsed = urlparse(self.path)
    path = parsed.path
    qs = parse_qs(parsed.query)
    workers: dict[str, CameraWorker] = self.server.workers  # type: ignore[attr-defined]

    if path == "/" or path == "/index.html":
      self._send_bytes(DASHBOARD_HTML.encode("utf-8"), "text/html; charset=utf-8")
      return

    if path == "/api/health":
      cams = {}
      for name, w in workers.items():
        st = w.get_status()
        cams[name] = {
            "online": st["online"],
            "fps": st["fps"],
            "seq": st["seq"],
            "age_s": st["age_s"],
            "error": st["error"],
        }
      self._send_json({"ok": all(c["online"] for c in cams.values()), "ts": time.time(), "cameras": cams})
      return

    if path == "/api/cameras":
      self._send_json({
          "ts": time.time(),
          "cameras": {name: w.get_status() for name, w in workers.items()},
      })
      return

    if path.startswith("/api/frame/"):
      cam = path[len("/api/frame/"):].strip("/")
      w = workers.get(cam)
      if w is None:
        self._send_json({"error": f"Unknown camera '{cam}'", "available": list(workers.keys())}, HTTPStatus.NOT_FOUND)
        return
      include_depth = qs.get("depth", ["1"])[0] not in ("0", "false", "False")
      q = int(qs.get("rgb_quality", [str(w.jpeg_quality)])[0])
      scale = float(qs.get("scale", ["1.0"])[0])
      rgb_format = qs.get("rgb_format", ["jpeg"])[0]
      depth_mode = qs.get("depth_mode", ["exact16"])[0]
      seq, pkt = w.get_rgbd_packet(
          include_depth=include_depth,
          rgb_quality=q,
          scale=scale,
          rgb_format=rgb_format,
          depth_mode=depth_mode,
      )
      if seq == 0 or not pkt:
        self._send_json({"error": f"Camera '{cam}' has no frame yet"}, HTTPStatus.SERVICE_UNAVAILABLE)
        return
      self._send_bytes(pkt, "application/octet-stream")
      return

    if path == "/api/frames":
      cams_param = qs.get("cams", [""])[0]
      cam_list = [c.strip() for c in cams_param.split(",") if c.strip()] if cams_param else list(workers.keys())
      include_depth = qs.get("depth", ["1"])[0] not in ("0", "false", "False")
      q_str = qs.get("rgb_quality", [""])[0]
      scale = float(qs.get("scale", ["1.0"])[0])
      rgb_format = qs.get("rgb_format", ["jpeg"])[0]
      depth_mode = qs.get("depth_mode", ["exact16"])[0]
      # Pre-trigger depth alignment on all requested RGB-D cams in parallel before waiting
      if include_depth:
        for cam in cam_list:
          w = workers.get(cam)
          if w is not None:
            w.touch_depth_demand(wait_ready=False)
      packets: list[bytes] = []
      for cam in cam_list:
        w = workers.get(cam)
        if w is None:
          continue
        q = int(q_str) if q_str else w.jpeg_quality
        seq, pkt = w.get_rgbd_packet(
            include_depth=include_depth,
            rgb_quality=q,
            scale=scale,
            rgb_format=rgb_format,
            depth_mode=depth_mode,
        )
        if seq > 0 and pkt:
          packets.append(pkt)
      body = MAGIC_BUNDLE + struct.pack(">I", len(packets)) + b"".join(packets)
      self._send_bytes(body, "application/octet-stream")
      return

    if path.startswith("/stream/"):
      parts = [p for p in path.split("/") if p]
      if len(parts) != 3:
        self._send_json({"error": "Expected /stream/<cam>/(rgb|depth|rgbd)"}, HTTPStatus.NOT_FOUND)
        return
      _, cam, kind = parts
      w = workers.get(cam)
      if w is None:
        self._send_json({"error": f"Unknown camera '{cam}'"}, HTTPStatus.NOT_FOUND)
        return
      max_fps = float(qs.get("fps", ["15"])[0])
      scale = float(qs.get("scale", ["1.0"])[0])
      min_dt = 1.0 / max(min(max_fps, 60.0), 0.5)

      if kind == "rgbd":
        include_depth = qs.get("depth", ["1"])[0] not in ("0", "false", "False")
        q = int(qs.get("rgb_quality", [str(w.jpeg_quality)])[0])
        rgb_format = qs.get("rgb_format", ["jpeg"])[0]
        depth_mode = qs.get("depth_mode", ["exact16"])[0]
        self._stream_rgbd(
            w,
            include_depth=include_depth,
            rgb_quality=q,
            scale=scale,
            rgb_format=rgb_format,
            depth_mode=depth_mode,
            min_dt=min_dt,
        )
        return

      if kind in ("rgb", "depth"):
        max_m = float(qs.get("max_m", ["4.0"])[0])
        q = int(qs.get("quality", [str(w.jpeg_quality)])[0])
        self._stream_mjpeg(w, kind=kind, max_m=max_m, quality=q, scale=scale, min_dt=min_dt)
        return

    self._send_json({"error": f"Not found: {path}"}, HTTPStatus.NOT_FOUND)

  def _stream_mjpeg(
      self,
      w: CameraWorker,
      kind: str,
      max_m: float,
      quality: int,
      scale: float,
      min_dt: float,
  ) -> None:
    self.send_response(HTTPStatus.OK)
    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
    self.send_header("Cache-Control", "no-store")
    self.send_header("Connection", "close")
    self.end_headers()
    try:
      self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError:
      pass

    last_seq = 0
    last_tx = 0.0
    try:
      while True:
        now = time.monotonic()
        wait_s = min_dt - (now - last_tx)
        if wait_s > 0:
          time.sleep(wait_s)
        seq = w.wait_for_seq(last_seq, timeout=1.0)
        if seq <= last_seq:
          continue
        if kind == "rgb":
          seq, jpg = w.get_rgb_jpeg(quality=quality, scale=scale)
        else:
          seq, jpg = w.get_depth_vis_jpeg(max_m=max_m, quality=quality, scale=scale)
        if not jpg:
          continue
        last_seq = seq
        last_tx = time.monotonic()
        chunk = (
            b"--frame\r\n"
            b"Content-Type: image/jpeg\r\n"
            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
            + jpg
            + b"\r\n"
        )
        self.wfile.write(chunk)
        self.wfile.flush()
    except (BrokenPipeError, ConnectionResetError, OSError):
      return

  def _stream_rgbd(
      self,
      w: CameraWorker,
      include_depth: bool,
      rgb_quality: int,
      scale: float,
      rgb_format: str,
      depth_mode: str,
      min_dt: float,
  ) -> None:
    self.send_response(HTTPStatus.OK)
    self.send_header("Content-Type", "application/x-dragonbot-rgbd")
    self.send_header("Cache-Control", "no-store")
    self.send_header("Connection", "close")
    self.end_headers()
    try:
      self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError:
      pass

    last_seq = 0
    last_tx = 0.0
    try:
      while True:
        if include_depth:
          w.touch_depth_demand(wait_ready=False)
        now = time.monotonic()
        wait_s = min_dt - (now - last_tx)
        if wait_s > 0:
          time.sleep(wait_s)
        seq = w.wait_for_seq(last_seq, timeout=1.0)
        if seq <= last_seq:
          continue
        seq, pkt = w.get_rgbd_packet(
            include_depth=include_depth,
            rgb_quality=rgb_quality,
            scale=scale,
            rgb_format=rgb_format,
            depth_mode=depth_mode,
        )
        if not pkt:
          continue
        last_seq = seq
        last_tx = time.monotonic()
        self.wfile.write(pkt)
        self.wfile.flush()
    except (BrokenPipeError, ConnectionResetError, OSError):
      return


# ---------------------------------------------------------------------------
# Passive Hardware Verification (--check)
# ---------------------------------------------------------------------------


def run_hardware_check(reg: dict[str, Any]) -> int:
  """Verifies every registered camera in config/cameras.yaml is physically attached."""
  rs_found: dict[str, dict[str, str]] = {}
  try:
    import pyrealsense2 as rs  # type: ignore

    ctx = rs.context()
    for d in ctx.query_devices():
      sn = d.get_info(rs.camera_info.serial_number)
      rs_found[sn] = {
          "name": d.get_info(rs.camera_info.name),
          "usb": d.get_info(rs.camera_info.usb_type_descriptor),
          "fw": d.get_info(rs.camera_info.firmware_version),
      }
  except Exception as exc:
    print(f"[WARN] pyrealsense2 query failed: {exc}")

  print("=== DragonBot V0.2 Camera Registry Preflight Check ===")
  all_ok = True
  registered_rs_serials: set[str] = set()
  for name, cfg in (reg.get("cameras", {}) or {}).items():
    ctype = cfg.get("type", "")
    if ctype == "realsense_rgbd":
      sn = str(cfg.get("serial", ""))
      registered_rs_serials.add(sn)
      info = rs_found.get(sn)
      if info:
        usb_note = " (WARN: USB 2.1, move to USB 3.x for HD)" if info["usb"].startswith("2") else ""
        print(f"  [OK] {name:10s} | {info['name']} | S/N {sn} | FW {info['fw']} | USB {info['usb']}{usb_note}")
      else:
        print(f"  [MISSING] {name:10s} | expected RealSense S/N {sn}")
        all_ok = False
    else:
      dev = str(cfg.get("device", ""))
      if dev and os.path.exists(dev):
        real = os.path.realpath(dev)
        print(f"  [OK] {name:10s} | {cfg.get('model', 'V4L2')} | {dev} -> {real}")
      else:
        print(f"  [MISSING] {name:10s} | expected V4L2 device {dev}")
        all_ok = False

  # Report any extra unregistered RealSense devices
  for sn, info in rs_found.items():
    if sn not in registered_rs_serials:
      print(f"  [UNREGISTERED] RealSense {info['name']} S/N {sn} (USB {info['usb']}) — add to config/cameras.yaml")

  return 0 if all_ok else 1


# ---------------------------------------------------------------------------
# Entrypoint
# ---------------------------------------------------------------------------


def main() -> int:
  parser = argparse.ArgumentParser(description="DragonBot V0.2 Robot-PC RGB-D Camera Streaming Server")
  parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH, help="Path to config/cameras.yaml")
  parser.add_argument("--host", default=None, help="Bind host (default from config: 127.0.0.1)")
  parser.add_argument("--port", type=int, default=None, help="Bind port (default from config: 18775)")
  parser.add_argument("--cams", default=None, help="Comma-separated subset of cameras to start")
  parser.add_argument("--check", action="store_true", help="Passive check of physical cameras vs registry")
  args = parser.parse_args()

  reg = load_camera_registry(args.config)
  if args.check:
    return run_hardware_check(reg)

  server_cfg = reg.get("server", {}) or {}
  host = args.host or str(server_cfg.get("host", "127.0.0.1"))
  port = int(args.port or server_cfg.get("port", 18775))

  all_cams = reg.get("cameras", {}) or {}
  if args.cams:
    selected = [c.strip() for c in args.cams.split(",") if c.strip()]
    cam_configs = {k: all_cams[k] for k in selected if k in all_cams}
  else:
    cam_configs = all_cams

  if not cam_configs:
    print("ERROR: No cameras configured in", args.config, file=sys.stderr)
    return 1

  workers: dict[str, CameraWorker] = {}
  for name, cfg in cam_configs.items():
    ctype = cfg.get("type", "")
    if ctype == "realsense_rgbd":
      workers[name] = RealSenseCameraWorker(name, cfg)
    else:
      workers[name] = V4L2CameraWorker(name, cfg)
    workers[name].start()

  httpd = CameraHTTPServer((host, port), workers)

  def _shutdown(signum: int, _frame: Any) -> None:
    print(f"\nReceived signal {signum}; shutting down camera server...", flush=True)
    threading.Thread(target=httpd.shutdown, daemon=True).start()

  signal.signal(signal.SIGINT, _shutdown)
  signal.signal(signal.SIGTERM, _shutdown)

  print(
      f"=== DragonBot V0.2 Camera Stream Server ===\n"
      f"  Dashboard : http://{host}:{port}/\n"
      f"  API       : http://{host}:{port}/api/cameras\n"
      f"  SSH Tunnel: ssh -L {port}:127.0.0.1:{port} dragonx@dragonx-MINI-S.local\n"
      f"  Cameras   : {', '.join(workers.keys())}",
      flush=True,
  )

  try:
    httpd.serve_forever(poll_interval=0.5)
  finally:
    httpd.server_close()
    for w in workers.values():
      w.stop()
    print("[OK] All cameras stopped cleanly.", flush=True)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())

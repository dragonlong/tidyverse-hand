#!/usr/bin/env python3
"""MacBook RGB-D Observation Client & CLI for DragonBot V0.2 Cameras.

Connects to the Robot-PC camera server over the local SSH tunnel (127.0.0.1:18775)
started by `bash scripts/hardware/start_cameras_mac.sh`.

Python usage (works in any MacBook Python with numpy + opencv-python):
    from scripts.hardware.camera_client import DragonbotCameraClient

    # 1) One-shot synchronized RGB-D snapshot of all cameras:
    client = DragonbotCameraClient()
    obs = client.fetch_all()
    head = obs["head_cam"]          # head.rgb (H,W,3 uint8 RGB), head.depth_m (H,W float32 m)
    xyz = head.deproject_pixel(320, 240)
    pts, colors = head.to_pointcloud(stride=2)

    # 2) Continuous low-latency background streaming (sub-ms get_obs()):
    with DragonbotCameraClient(stream=True, fps=15) as cams:
        cams.wait_ready(timeout=5.0)
        obs = cams.get_obs()

CLI usage:
    python3 scripts/hardware/camera_client.py --list
    python3 scripts/hardware/camera_client.py --snapshot logs/cam_snap
    python3 scripts/hardware/camera_client.py --view
    python3 scripts/hardware/camera_client.py --bench --seconds 5
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import http.client
import json
from pathlib import Path
import struct
import sys
import threading
import time
from typing import Any, Optional
import urllib.request
import zlib

import cv2
import numpy as np

MAGIC_FRAME = b"DBRG"
MAGIC_BUNDLE = b"DBMB"


# ---------------------------------------------------------------------------
# Camera Observation Data Class
# ---------------------------------------------------------------------------


@dataclass
class CameraObs:
  """Single synchronized RGB (and optional aligned metric Depth) observation."""

  cam: str
  seq: int
  timestamp: float
  rx_monotonic: float
  width: int
  height: int
  rgb: np.ndarray  # (H, W, 3) uint8 in RGB order
  depth_u16: Optional[np.ndarray]  # (H, W) uint16 aligned to RGB, or None
  depth_scale: Optional[float]  # meters per uint16 unit (typically 0.001)
  intrinsics: dict[str, Any]
  wire_bytes: int = 0

  @property
  def bgr(self) -> np.ndarray:
    """OpenCV BGR view of the RGB frame."""
    return cv2.cvtColor(self.rgb, cv2.COLOR_RGB2BGR)

  @property
  def has_depth(self) -> bool:
    return self.depth_u16 is not None and self.depth_scale is not None

  @property
  def depth_m(self) -> Optional[np.ndarray]:
    """Aligned metric depth in meters as (H, W) float32 (0.0 = invalid)."""
    if self.depth_u16 is None or self.depth_scale is None:
      return None
    return self.depth_u16.astype(np.float32) * float(self.depth_scale)

  @property
  def K(self) -> np.ndarray:
    """3x3 float64 pinhole camera intrinsic matrix."""
    fx = float(self.intrinsics.get("fx", 500.0))
    fy = float(self.intrinsics.get("fy", 500.0))
    cx = float(self.intrinsics.get("cx", self.width * 0.5))
    cy = float(self.intrinsics.get("cy", self.height * 0.5))
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)

  @property
  def dist_coeffs(self) -> np.ndarray:
    return np.asarray(self.intrinsics.get("dist_coeffs", [0.0] * 5), dtype=np.float64)

  def deproject_pixel(self, u: float, v: float, patch_radius: int = 2) -> Optional[np.ndarray]:
    """Deprojects pixel (u, v) to 3D [X, Y, Z] meters in OpenCV optical frame.

    Uses the median of valid non-zero depths in a `(2*patch_radius+1)` window
    around `(int(round(u)), int(round(v)))` to reject single-pixel dropouts.
    """
    if self.depth_u16 is None or self.depth_scale is None:
      return None
    ui = int(round(u))
    vi = int(round(v))
    if not (0 <= ui < self.width and 0 <= vi < self.height):
      return None
    r = max(0, int(patch_radius))
    patch = self.depth_u16[
        max(0, vi - r):min(self.height, vi + r + 1),
        max(0, ui - r):min(self.width, ui + r + 1),
    ]
    valid = patch[patch > 0]
    if valid.size == 0:
      return None
    z = float(np.median(valid)) * float(self.depth_scale)
    K = self.K
    x = (float(u) - K[0, 2]) * z / K[0, 0]
    y = (float(v) - K[1, 2]) * z / K[1, 1]
    return np.array([x, y, z], dtype=np.float64)

  def to_pointcloud(
      self,
      stride: int = 2,
      min_m: float = 0.10,
      max_m: float = 4.0,
  ) -> tuple[np.ndarray, np.ndarray]:
    """Back-projects aligned RGB-D into `(points_xyz [N,3] float32, colors_rgb [N,3] uint8)`."""
    if self.depth_u16 is None or self.depth_scale is None:
      return np.empty((0, 3), dtype=np.float32), np.empty((0, 3), dtype=np.uint8)
    s = max(1, int(stride))
    d = self.depth_u16[::s, ::s].astype(np.float32) * float(self.depth_scale)
    rgb = self.rgb[::s, ::s]
    mask = (d >= min_m) & (d <= max_m)
    if not np.any(mask):
      return np.empty((0, 3), dtype=np.float32), np.empty((0, 3), dtype=np.uint8)
    hs, ws = d.shape
    u = np.arange(0, self.width, s, dtype=np.float32)[:ws]
    v = np.arange(0, self.height, s, dtype=np.float32)[:hs]
    uu, vv = np.meshgrid(u, v)
    K = self.K
    z = d[mask]
    x = (uu[mask] - float(K[0, 2])) * z / float(K[0, 0])
    y = (vv[mask] - float(K[1, 2])) * z / float(K[1, 1])
    pts = np.column_stack([x, y, z]).astype(np.float32)
    cols = rgb[mask].astype(np.uint8)
    return pts, cols

  def depth_colormap(self, max_m: float = 4.0) -> Optional[np.ndarray]:
    """Returns a Turbo BGR colorized visualization of depth for display/saving."""
    if self.depth_u16 is None or self.depth_scale is None:
      return None
    max_raw = max(max_m / max(float(self.depth_scale), 1e-6), 1.0)
    scaled = np.clip(self.depth_u16.astype(np.float32) * (255.0 / max_raw), 0, 255).astype(np.uint8)
    vis = cv2.applyColorMap(scaled, cv2.COLORMAP_TURBO)
    vis[self.depth_u16 == 0] = (18, 18, 22)
    return vis


# ---------------------------------------------------------------------------
# Binary Packet Decoder
# ---------------------------------------------------------------------------


def decode_rgbd_packet(buf: bytes, offset: int = 0) -> tuple[CameraObs, int]:
  """Decodes one `DBRG` packet from `buf[offset:]` -> `(CameraObs, next_offset)`."""
  if buf[offset:offset + 4] != MAGIC_FRAME:
    raise ValueError(f"Bad DBRG magic at offset {offset}: {buf[offset:offset + 4]!r}")
  hdr_len = struct.unpack(">I", buf[offset + 4:offset + 8])[0]
  hdr_start = offset + 8
  hdr_end = hdr_start + hdr_len
  hdr = json.loads(buf[hdr_start:hdr_end].decode("utf-8"))

  rgb_len = int(hdr["rgb_bytes"])
  depth_len = int(hdr.get("depth_bytes", 0))
  rgb_start = hdr_end
  rgb_end = rgb_start + rgb_len
  depth_end = rgb_end + depth_len

  bgr = cv2.imdecode(np.frombuffer(buf[rgb_start:rgb_end], dtype=np.uint8), cv2.IMREAD_COLOR)
  if bgr is None:
    raise ValueError(f"Failed to decode JPEG for {hdr.get('cam')}")
  rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
  h, w = rgb.shape[:2]

  depth_u16: Optional[np.ndarray] = None
  if hdr.get("has_depth") and depth_len > 0:
    raw_depth = zlib.decompress(buf[rgb_end:depth_end])
    d_fmt = hdr.get("depth_format", "zlib_u16_le")
    if d_fmt == "zlib_inv8":
      inv = np.frombuffer(raw_depth, dtype=np.uint8).reshape((h, w))
      inv_scale = float(hdr.get("depth_inv8_scale", 38400.0))
      dscale_mm = float(hdr.get("depth_scale") or 0.001) * 1000.0
      d_units = np.where(inv > 0, np.round((inv_scale / np.maximum(inv.astype(np.float32), 1.0)) / max(dscale_mm, 1e-6)), 0)
      depth_u16 = np.clip(d_units, 0, 65535).astype(np.uint16)
    else:
      depth_u16 = np.frombuffer(raw_depth, dtype="<u2").reshape((h, w)).copy()

  obs = CameraObs(
      cam=str(hdr["cam"]),
      seq=int(hdr["seq"]),
      timestamp=float(hdr["timestamp"]),
      rx_monotonic=time.monotonic(),
      width=w,
      height=h,
      rgb=rgb,
      depth_u16=depth_u16,
      depth_scale=float(hdr["depth_scale"]) if hdr.get("depth_scale") is not None else None,
      intrinsics=dict(hdr.get("intrinsics", {}) or {}),
      wire_bytes=depth_end - offset,
  )
  return obs, depth_end


def decode_bundle(buf: bytes) -> dict[str, CameraObs]:
  """Decodes a `DBMB` multi-camera bundle into `{cam_name: CameraObs}`."""
  if buf[:4] != MAGIC_BUNDLE:
    raise ValueError(f"Bad DBMB magic: {buf[:4]!r}")
  count = struct.unpack(">I", buf[4:8])[0]
  offset = 8
  out: dict[str, CameraObs] = {}
  for _ in range(count):
    obs, offset = decode_rgbd_packet(buf, offset)
    out[obs.cam] = obs
  return out


def _read_exact(stream, n: int) -> bytes:
  chunks = []
  rem = n
  while rem > 0:
    data = stream.read(rem)
    if not data:
      raise EOFError("Stream closed by server")
    chunks.append(data)
    rem -= len(data)
  return b"".join(chunks)


# ---------------------------------------------------------------------------
# MacBook Camera Client (Snapshot + Continuous Background Streaming)
# ---------------------------------------------------------------------------


class DragonbotCameraClient:
  """Client for Robot-PC `camera_stream_server.py` (default `127.0.0.1:18775`)."""

  def __init__(
      self,
      host: str = "127.0.0.1",
      port: int = 18775,
      cams: Optional[list[str]] = None,
      stream: bool = False,
      include_depth: bool = True,
      fps: float = 15.0,
      scale: float = 1.0,
      rgb_quality: int = 80,
      rgb_format: str = "jpeg",
      depth_mode: str = "exact16",
      timeout: float = 5.0,
  ) -> None:
    self.host = host
    self.port = int(port)
    self.base_url = f"http://{self.host}:{self.port}"
    self.timeout = float(timeout)
    self._include_depth = bool(include_depth)
    self._fps = float(fps)
    self._scale = float(scale)
    self._rgb_quality = int(rgb_quality)
    self._rgb_format = str(rgb_format)
    self._depth_mode = str(depth_mode)

    self._lock = threading.Lock()
    self._latest: dict[str, CameraObs] = {}
    self._rx_counts: dict[str, int] = {}
    self._rx_bytes: dict[str, int] = {}
    self._stop_evt = threading.Event()
    self._threads: list[threading.Thread] = []
    self._stream_cams: list[str] = list(cams) if cams else []

    if stream:
      self.start_streaming(
          cams=cams,
          include_depth=include_depth,
          fps=fps,
          scale=scale,
          rgb_quality=rgb_quality,
          rgb_format=rgb_format,
          depth_mode=depth_mode,
      )

  def __enter__(self) -> "DragonbotCameraClient":
    return self

  def __exit__(self, *_exc: Any) -> None:
    self.close()

  # ── Metadata & Snapshot API ───────────────────────────────────────────────

  def list_cameras(self) -> dict[str, Any]:
    with urllib.request.urlopen(f"{self.base_url}/api/cameras", timeout=self.timeout) as resp:
      return json.loads(resp.read().decode("utf-8")).get("cameras", {})

  def health(self) -> dict[str, Any]:
    with urllib.request.urlopen(f"{self.base_url}/api/health", timeout=self.timeout) as resp:
      return json.loads(resp.read().decode("utf-8"))

  def fetch_frame(
      self,
      cam: str,
      include_depth: bool = True,
      scale: Optional[float] = None,
      rgb_quality: Optional[int] = None,
      rgb_format: Optional[str] = None,
      depth_mode: Optional[str] = None,
  ) -> CameraObs:
    """Synchronously fetches the latest RGB-D observation for one camera."""
    q = rgb_quality if rgb_quality is not None else self._rgb_quality
    sc = scale if scale is not None else self._scale
    rf = rgb_format if rgb_format is not None else self._rgb_format
    dm = depth_mode if depth_mode is not None else self._depth_mode
    d = 1 if include_depth else 0
    url = (
        f"{self.base_url}/api/frame/{cam}?depth={d}&scale={sc:.3f}"
        f"&rgb_quality={q}&rgb_format={rf}&depth_mode={dm}"
    )
    with urllib.request.urlopen(url, timeout=self.timeout) as resp:
      raw = resp.read()
    obs, _ = decode_rgbd_packet(raw, 0)
    return obs

  def fetch_all(
      self,
      cams: Optional[list[str]] = None,
      include_depth: bool = True,
      scale: Optional[float] = None,
      rgb_quality: Optional[int] = None,
      rgb_format: Optional[str] = None,
      depth_mode: Optional[str] = None,
  ) -> dict[str, CameraObs]:
    """Synchronously fetches a multi-camera RGB-D bundle in one HTTP round-trip."""
    q = rgb_quality if rgb_quality is not None else self._rgb_quality
    sc = scale if scale is not None else self._scale
    rf = rgb_format if rgb_format is not None else self._rgb_format
    dm = depth_mode if depth_mode is not None else self._depth_mode
    d = 1 if include_depth else 0
    qs = f"depth={d}&scale={sc:.3f}&rgb_quality={q}&rgb_format={rf}&depth_mode={dm}"
    if cams:
      qs += "&cams=" + ",".join(cams)
    url = f"{self.base_url}/api/frames?{qs}"
    with urllib.request.urlopen(url, timeout=self.timeout) as resp:
      raw = resp.read()
    return decode_bundle(raw)

  # ── Continuous Background Streaming API ───────────────────────────────────

  def start_streaming(
      self,
      cams: Optional[list[str]] = None,
      include_depth: bool = True,
      fps: float = 15.0,
      scale: Optional[float] = None,
      rgb_quality: Optional[int] = None,
      rgb_format: Optional[str] = None,
      depth_mode: Optional[str] = None,
  ) -> None:
    if self._threads:
      return
    self._stop_evt.clear()
    self._include_depth = bool(include_depth)
    self._fps = float(fps)
    if scale is not None:
      self._scale = float(scale)
    if rgb_quality is not None:
      self._rgb_quality = int(rgb_quality)
    if rgb_format is not None:
      self._rgb_format = str(rgb_format)
    if depth_mode is not None:
      self._depth_mode = str(depth_mode)
    if cams is None:
      cams = list(self.list_cameras().keys())
    self._stream_cams = list(cams)
    for cam in self._stream_cams:
      t = threading.Thread(target=self._stream_worker, args=(cam,), name=f"rx-{cam}", daemon=True)
      t.start()
      self._threads.append(t)

  def _stream_worker(self, cam: str) -> None:
    d = 1 if self._include_depth else 0
    path = (
        f"/stream/{cam}/rgbd?depth={d}&fps={self._fps:.1f}"
        f"&scale={self._scale:.3f}&rgb_quality={self._rgb_quality}"
        f"&rgb_format={self._rgb_format}&depth_mode={self._depth_mode}"
    )
    while not self._stop_evt.is_set():
      conn: Optional[http.client.HTTPConnection] = None
      try:
        conn = http.client.HTTPConnection(self.host, self.port, timeout=self.timeout)
        conn.request("GET", path)
        resp = conn.getresponse()
        if resp.status != 200:
          raise RuntimeError(f"HTTP {resp.status} for {path}")
        while not self._stop_evt.is_set():
          prefix = _read_exact(resp, 8)
          if prefix[:4] != MAGIC_FRAME:
            raise ValueError(f"Stream desync on {cam}: {prefix[:4]!r}")
          hdr_len = struct.unpack(">I", prefix[4:8])[0]
          hdr_bytes = _read_exact(resp, hdr_len)
          hdr = json.loads(hdr_bytes.decode("utf-8"))
          payload_len = int(hdr["rgb_bytes"]) + int(hdr.get("depth_bytes", 0))
          payload = _read_exact(resp, payload_len)
          full_pkt = prefix + hdr_bytes + payload
          obs, _ = decode_rgbd_packet(full_pkt, 0)
          with self._lock:
            self._latest[cam] = obs
            self._rx_counts[cam] = self._rx_counts.get(cam, 0) + 1
            self._rx_bytes[cam] = self._rx_bytes.get(cam, 0) + len(full_pkt)
      except Exception:
        if not self._stop_evt.is_set():
          self._stop_evt.wait(0.5)
      finally:
        if conn is not None:
          try:
            conn.close()
          except Exception:
            pass

  def wait_ready(self, timeout: float = 5.0, cams: Optional[list[str]] = None) -> bool:
    """Blocks until every streaming camera has received at least one frame."""
    target = set(cams or self._stream_cams)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
      with self._lock:
        if target.issubset(self._latest.keys()):
          return True
      time.sleep(0.02)
    return False

  def get_obs(self, cam: Optional[str] = None) -> Any:
    """Returns latest cached observation(s) from background streams (non-blocking)."""
    with self._lock:
      if cam is not None:
        return self._latest.get(cam)
      return dict(self._latest)

  def close(self) -> None:
    self._stop_evt.set()
    for t in self._threads:
      t.join(timeout=1.5)
    self._threads.clear()


# ---------------------------------------------------------------------------
# CLI Helpers (--list, --snapshot, --view, --bench)
# ---------------------------------------------------------------------------


def cmd_list(client: DragonbotCameraClient) -> int:
  cams = client.list_cameras()
  print(f"Connected to DragonBot Camera Server at {client.base_url} ({len(cams)} cameras):")
  print(f"{'CAMERA':10s} {'STATE':8s} {'FPS':6s} {'RES':9s} {'USB':5s} {'DEPTH':6s} {'SERIAL':14s} {'MODEL'}")
  print("-" * 92)
  for name, c in cams.items():
    st = "ONLINE" if c.get("online") else "OFFLINE"
    res = f"{c.get('width', 0)}x{c.get('height', 0)}"
    depth = f"{c.get('depth_scale', 0):.3f}" if c.get("has_depth") else "RGB"
    print(
        f"{name:10s} {st:8s} {c.get('fps', 0):5.1f}  {res:9s} "
        f"{str(c.get('usb_type', '-')):5s} {depth:6s} {str(c.get('serial', '-')):14s} {c.get('model', '')}"
    )
    intr = c.get("intrinsics") or {}
    if intr:
      print(
          f"           parent={c.get('parent_body')} role={c.get('role')} | "
          f"fx={intr.get('fx')} fy={intr.get('fy')} cx={intr.get('cx')} cy={intr.get('cy')} "
          f"fovy={intr.get('fovy_deg')}° ({intr.get('source', '')})"
      )
  return 0


def save_snapshot(obs_map: dict[str, CameraObs], out_dir: Path) -> Path:
  out_dir.mkdir(parents=True, exist_ok=True)
  meta: dict[str, Any] = {"saved_unix": time.time(), "cameras": {}}
  for name, obs in obs_map.items():
    rgb_path = out_dir / f"{name}_rgb.png"
    cv2.imwrite(str(rgb_path), obs.bgr)
    entry: dict[str, Any] = {
        "seq": obs.seq,
        "timestamp": obs.timestamp,
        "width": obs.width,
        "height": obs.height,
        "rgb_file": rgb_path.name,
        "has_depth": obs.has_depth,
        "depth_scale": obs.depth_scale,
        "intrinsics": obs.intrinsics,
    }
    if obs.depth_u16 is not None and obs.depth_scale is not None:
      d_m = obs.depth_m
      assert d_m is not None
      d_npy = out_dir / f"{name}_depth_m.npy"
      d_u16 = out_dir / f"{name}_depth_u16.png"
      d_vis = out_dir / f"{name}_depth_vis.png"
      np.save(d_npy, d_m)
      cv2.imwrite(str(d_u16), obs.depth_u16)
      vis = obs.depth_colormap(max_m=4.0)
      if vis is not None:
        cv2.imwrite(str(d_vis), vis)
      valid = d_m[d_m > 0]
      entry.update({
          "depth_m_npy": d_npy.name,
          "depth_u16_png": d_u16.name,
          "depth_vis_png": d_vis.name,
          "depth_valid_pct": round(100.0 * valid.size / d_m.size, 1),
          "depth_median_m": round(float(np.median(valid)), 3) if valid.size else 0.0,
      })
    meta["cameras"][name] = entry
  (out_dir / "metadata.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
  return out_dir


def cmd_snapshot(client: DragonbotCameraClient, out_dir: Path, cams: Optional[list[str]]) -> int:
  obs_map = client.fetch_all(cams=cams, include_depth=True)
  if not obs_map:
    print("ERROR: No frames received from server.", file=sys.stderr)
    return 1
  save_snapshot(obs_map, out_dir)
  print(f"[OK] Saved synchronized RGB-D snapshot ({len(obs_map)} cameras) to {out_dir}:")
  for name, obs in obs_map.items():
    if obs.depth_m is not None:
      valid = obs.depth_m[obs.depth_m > 0]
      med = float(np.median(valid)) if valid.size else 0.0
      pct = 100.0 * valid.size / obs.depth_m.size
      print(f"  - {name:10s}: RGB {obs.width}x{obs.height} + aligned Depth (valid={pct:.1f}%, med={med:.3f} m, wire={obs.wire_bytes/1024:.1f} KB)")
    else:
      print(f"  - {name:10s}: RGB {obs.width}x{obs.height} (RGB-only, wire={obs.wire_bytes/1024:.1f} KB)")
  return 0


def cmd_bench(client: DragonbotCameraClient, cams: Optional[list[str]], seconds: float, fps: float, include_depth: bool = True) -> int:
  mode_str = f"RGB+{client._depth_mode}" if include_depth else "RGB-only"
  print(f"Benchmarking {mode_str} ({client._rgb_format}, scale={client._scale}) from {client.base_url} for {seconds:.1f}s (target {fps:.0f} fps)...")
  client.start_streaming(cams=cams, include_depth=include_depth, fps=fps)
  if not client.wait_ready(timeout=5.0):
    print("WARNING: Not all cameras delivered a frame within 5s.")
  with client._lock:
    c0 = dict(client._rx_counts)
    b0 = dict(client._rx_bytes)
  t0 = time.monotonic()
  time.sleep(seconds)
  dt = time.monotonic() - t0
  with client._lock:
    c1 = dict(client._rx_counts)
    b1 = dict(client._rx_bytes)
    latest = dict(client._latest)
  client.close()

  total_mb_s = 0.0
  for name in client._stream_cams:
    n = c1.get(name, 0) - c0.get(name, 0)
    mb = (b1.get(name, 0) - b0.get(name, 0)) / (1024.0 * 1024.0)
    mb_s = mb / max(dt, 1e-3)
    total_mb_s += mb_s
    obs = latest.get(name)
    d_info = ""
    if obs and obs.depth_m is not None:
      valid = obs.depth_m[obs.depth_m > 0]
      med = float(np.median(valid)) if valid.size else 0.0
      d_info = f" | depth valid={100.0*valid.size/obs.depth_m.size:.1f}% med={med:.2f}m"
    print(f"  {name:10s}: {n/dt:5.1f} fps | {mb_s:5.2f} MB/s ({n} frames in {dt:.2f}s){d_info}")
  print(f"  TOTAL bandwidth over SSH tunnel: {total_mb_s:.2f} MB/s")
  return 0


def cmd_view(client: DragonbotCameraClient, cams: Optional[list[str]], fps: float) -> int:
  client.start_streaming(cams=cams, include_depth=True, fps=fps)
  print("Waiting for camera streams... (Press [s]=snapshot, [r]=flip wrist_cam 180°, [q]=quit)")
  client.wait_ready(timeout=5.0)
  flip_wrist = False
  tile_w, tile_h = 480, 360
  try:
    while True:
      obs_map = client.get_obs()
      rows = []
      for name in client._stream_cams:
        obs = obs_map.get(name)
        if obs is None:
          blank = np.zeros((tile_h, tile_w * 2, 3), dtype=np.uint8)
          cv2.putText(blank, f"{name}: waiting...", (16, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 255), 2)
          rows.append(blank)
          continue
        rgb_vis = cv2.resize(obs.bgr, (tile_w, tile_h))
        if name == "wrist_cam" and flip_wrist:
          rgb_vis = cv2.rotate(rgb_vis, cv2.ROTATE_180)
        cv2.putText(rgb_vis, f"{name} RGB #{obs.seq}", (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
        if obs.has_depth:
          d_vis = obs.depth_colormap(max_m=4.0)
          assert d_vis is not None
          d_vis = cv2.resize(d_vis, (tile_w, tile_h))
          if name == "wrist_cam" and flip_wrist:
            d_vis = cv2.rotate(d_vis, cv2.ROTATE_180)
          xyz = obs.deproject_pixel(obs.width // 2, obs.height // 2)
          label = f"{name} Depth center={xyz[2]:.2f}m" if xyz is not None else f"{name} Depth"
          cv2.putText(d_vis, label, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
        else:
          d_vis = np.full((tile_h, tile_w, 3), 20, dtype=np.uint8)
          cv2.putText(d_vis, f"{name}: RGB-only", (120, tile_h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (140, 140, 140), 2)
        rows.append(np.hstack([rgb_vis, d_vis]))
      if rows:
        grid = np.vstack(rows)
        cv2.imshow("DragonBot V0.2 — Live RGB-D (MacBook)", grid)
      key = cv2.waitKey(20) & 0xFF
      if key in (ord("q"), 27):
        break
      if key == ord("r"):
        flip_wrist = not flip_wrist
      if key == ord("s"):
        ts = time.strftime("%Y%m%d_%H%M%S")
        out = save_snapshot(obs_map, Path("logs/camera_snapshots") / ts)
        print(f"[OK] Saved snapshot to {out}")
  finally:
    client.close()
    cv2.destroyAllWindows()
  return 0


def main() -> int:
  parser = argparse.ArgumentParser(description="DragonBot V0.2 MacBook RGB-D Camera Client")
  parser.add_argument("--host", default="127.0.0.1")
  parser.add_argument("--port", type=int, default=18775)
  parser.add_argument("--cams", default=None, help="Comma-separated camera subset (e.g. head_cam,wrist_cam)")
  parser.add_argument("--fps", type=float, default=15.0, help="Target stream FPS for --view / --bench")
  parser.add_argument("--scale", type=float, default=None, help="Resolution scale (0.5=320x240 fast WiFi, 1.0=640x480 full)")
  parser.add_argument("--quality", type=int, default=80, help="JPEG quality 30..98 (default 80)")
  parser.add_argument("--rgb-format", choices=("jpeg", "png"), default="jpeg", help="RGB wire format (png=lossless for calibration)")
  parser.add_argument("--depth-mode", choices=("exact16", "inv8"), default="exact16", help="Depth encoding (exact16=1mm lossless, inv8=fast WiFi disparity 8-bit)")
  parser.add_argument("--no-depth", action="store_true", help="Stream RGB-only (fastest for VLA policies)")
  parser.add_argument("--list", action="store_true", help="List registered cameras and live stats")
  parser.add_argument("--snapshot", type=Path, default=None, help="Save synchronized RGB-D snapshot to directory")
  parser.add_argument("--view", action="store_true", help="Open live OpenCV RGB-D viewer on MacBook")
  parser.add_argument("--bench", action="store_true", help="Benchmark RGB-D streaming FPS and bandwidth")
  parser.add_argument("--seconds", type=float, default=5.0, help="Benchmark duration in seconds")
  args = parser.parse_args()

  cam_list = [c.strip() for c in args.cams.split(",") if c.strip()] if args.cams else None
  default_scale = 0.5 if (args.view and args.scale is None) else (args.scale if args.scale is not None else 1.0)
  client = DragonbotCameraClient(
      host=args.host,
      port=args.port,
      scale=default_scale,
      rgb_quality=args.quality,
      rgb_format=args.rgb_format,
      depth_mode=args.depth_mode,
  )

  if args.snapshot is not None:
    return cmd_snapshot(client, args.snapshot, cam_list)
  if args.bench:
    return cmd_bench(client, cam_list, args.seconds, args.fps, include_depth=not args.no_depth)
  if args.view:
    return cmd_view(client, cam_list, args.fps)
  return cmd_list(client)


if __name__ == "__main__":
  raise SystemExit(main())

"""Background offscreen calibrated camera streamer for DragonBot V0.3 Studio PiP feeds.

Renders the calibrated V0.3 cameras (``wrist_cam``, ``base_cam``, optional ``head_cam``)
directly from ``dragonbot_v03.xml`` intrinsics/extrinsics on a dedicated background
thread so neither the 500 Hz physics loop nor the Studio UI thread ever blocks.
"""

from __future__ import annotations

from dataclasses import dataclass
import io
import json
import struct
import threading
import time
from typing import Sequence
import urllib.request

import mujoco
import numpy as np
try:
  from PIL import Image as _PILImage
except ImportError:
  _PILImage = None

from scene_builder import build_digital_twin_spec


@dataclass
class CameraFrame:
  """Latest rendered RGBA frame for a single calibrated robot camera."""

  name: str
  width: int
  height: int
  rgba_bytes: bytes
  seq: int
  fovy_deg: float
  fps: float


class CalibratedCameraStreamer:
  """Asynchronous offscreen renderer for calibrated DragonBot V0.3 cameras."""

  def __init__(
      self,
      *,
      width: int = 240,
      height: int = 180,
      target_hz: float = 15.0,
      cameras: Sequence[str] = ("wrist_cam", "base_cam"),
  ) -> None:
    self._width = int(width)
    self._height = int(height)
    self._target_hz = float(max(2.0, min(30.0, target_hz)))

    self._lock = threading.Lock()
    self._stop_event = threading.Event()
    self._thread: threading.Thread | None = None

    self._enabled: bool = True
    self._source_mode: str = "sim"  # "sim" | "real"
    self._real_base_url: str = "http://127.0.0.1:18775"
    self._active_cameras: list[str] = list(cameras)
    self._latest_qpos: np.ndarray | None = None
    self._qpos_seq: int = 0

    self._frames: dict[str, CameraFrame] = {}
    self._fovy_map: dict[str, float] = {}
    self._last_error: str = ""
    self._render_fps: float = 0.0

  @property
  def last_error(self) -> str:
    with self._lock:
      return self._last_error

  @property
  def render_fps(self) -> float:
    with self._lock:
      return self._render_fps

  def start(self) -> None:
    if self._thread is not None and self._thread.is_alive():
      return
    self._stop_event.clear()
    self._thread = threading.Thread(
        target=self._run_loop, daemon=True, name="dragonbot-cam-pip"
    )
    self._thread.start()

  def stop(self) -> None:
    self._stop_event.set()
    th = self._thread
    if th is not None and th.is_alive():
      th.join(timeout=2.0)
    self._thread = None

  def set_enabled(self, enabled: bool) -> None:
    with self._lock:
      self._enabled = bool(enabled)

  def set_cameras(self, cameras: Sequence[str]) -> None:
    with self._lock:
      self._active_cameras = list(cameras)

  def set_target_hz(self, target_hz: float) -> None:
    with self._lock:
      self._target_hz = float(max(1.0, min(15.0, target_hz)))

  def set_source_mode(self, mode: str, real_base_url: str | None = None) -> None:
    with self._lock:
      self._source_mode = "real" if str(mode).lower() == "real" else "sim"
      if real_base_url:
        self._real_base_url = str(real_base_url).rstrip("/")
      self._last_error = ""

  @property
  def source_mode(self) -> str:
    with self._lock:
      return self._source_mode

  def _fetch_real_bundle(
      self, base_url: str, cams: list[str], seq_map: dict[str, int], fps: float
  ) -> None:
    if _PILImage is None:
      raise RuntimeError("Pillow (PIL) required for Real (:18775) JPEG decode")
    cams_q = ",".join(cams)
    url = f"{base_url}/api/frames?cams={cams_q}&depth=0&scale=0.5&rgb_quality=72"
    req = urllib.request.Request(url, headers={"Accept": "application/octet-stream"})
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(req, timeout=1.5) as resp:
      buf = resp.read()
    if len(buf) < 8 or buf[:4] != b"DBMB":
      raise RuntimeError("Invalid DBMB camera bundle from :18775")
    count = struct.unpack(">I", buf[4:8])[0]
    offset = 8
    for _ in range(count):
      if offset + 8 > len(buf) or buf[offset : offset + 4] != b"DBRG":
        break
      hdr_len = struct.unpack(">I", buf[offset + 4 : offset + 8])[0]
      hdr_start = offset + 8
      hdr_end = hdr_start + hdr_len
      hdr = json.loads(buf[hdr_start:hdr_end].decode("utf-8"))
      rgb_len = int(hdr.get("rgb_bytes", 0))
      depth_len = int(hdr.get("depth_bytes", 0))
      rgb_bytes = buf[hdr_end : hdr_end + rgb_len]
      offset = hdr_end + rgb_len + depth_len
      cname = str(hdr.get("cam", ""))
      if not cname or not rgb_bytes:
        continue
      img = _PILImage.open(io.BytesIO(rgb_bytes)).convert("RGBA")
      if img.size != (self._width, self._height):
        img = img.resize((self._width, self._height), _PILImage.BILINEAR)
      next_seq = seq_map.get(cname, 0) + 1
      seq_map[cname] = next_seq
      frame = CameraFrame(
          name=cname,
          width=self._width,
          height=self._height,
          rgba_bytes=img.tobytes(),
          seq=next_seq,
          fovy_deg=float(self._fovy_map.get(cname, 0.0)),
          fps=fps,
      )
      with self._lock:
        self._frames[cname] = frame
        self._render_fps = fps
        self._last_error = ""

  def update_qpos(self, qpos: np.ndarray) -> None:
    """Thread-safe lightweight copy of live MuJoCo qpos from the viewer thread."""
    q = np.asarray(qpos, dtype=np.float64)
    if q.size == 0:
      return
    with self._lock:
      if self._latest_qpos is None or self._latest_qpos.shape != q.shape:
        self._latest_qpos = q.copy()
        self._qpos_seq += 1
      elif float(np.max(np.abs(q - self._latest_qpos))) > 1e-5:
        self._latest_qpos[:] = q
        self._qpos_seq += 1

  def get_frame(self, cam_name: str) -> CameraFrame | None:
    with self._lock:
      return self._frames.get(cam_name)

  def _run_loop(self) -> None:
    renderer: mujoco.Renderer | None = None
    try:
      spec = build_digital_twin_spec(show_camera_frustums=False)
      model = spec.compile()
      data = mujoco.MjData(model)

      # Hide floating IK target gizmo in robot camera feeds so wrist_cam is unobstructed
      ee_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "ee_target_marker")
      if ee_body >= 0:
        for g in range(model.ngeom):
          if int(model.geom_bodyid[g]) == ee_body:
            model.geom_rgba[g, 3] = 0.0

      # Record calibrated fovy directly from compiled dragonbot_v03.xml
      fovy_map: dict[str, float] = {}
      for cid in range(model.ncam):
        cname = model.camera(cid).name or ""
        if cname:
          fovy_map[cname] = float(model.cam_fovy[cid])
      with self._lock:
        self._fovy_map = fovy_map

      mujoco.mj_forward(model, data)
      renderer = mujoco.Renderer(model, height=self._height, width=self._width)
      renderer.disable_segmentation_rendering()

      alpha_chan = np.full((self._height, self._width, 1), 255, dtype=np.uint8)
      seq_map: dict[str, int] = {}
      last_rendered_qpos_seq = -1
      last_render_mono = 0.0
      rate_ts: list[float] = []
      period = 1.0 / self._target_hz

      while not self._stop_event.is_set():
        t_start = time.monotonic()
        with self._lock:
          enabled = self._enabled
          src_mode = self._source_mode
          real_url = self._real_base_url
          cams = list(self._active_cameras)
          period = 1.0 / self._target_hz
          q_copy = None if self._latest_qpos is None else self._latest_qpos.copy()
          q_seq = self._qpos_seq

        if not enabled or not cams:
          time.sleep(0.05)
          continue

        if src_mode == "real":
          try:
            now_done = time.monotonic()
            rate_ts.append(now_done)
            while rate_ts and rate_ts[0] < now_done - 1.5:
              rate_ts.pop(0)
            fps = len(rate_ts) / 1.5
            self._fetch_real_bundle(real_url, cams, seq_map, fps)
          except Exception as exc:
            with self._lock:
              self._last_error = f"Real cam (:18775): {type(exc).__name__}: {exc}"[:120]
            time.sleep(0.35)
            continue
          elapsed = time.monotonic() - t_start
          if elapsed < period:
            time.sleep(period - elapsed)
          continue

        # Render immediately on any state change, or at 3 Hz heartbeat while idle
        need_render = (
            (q_seq != last_rendered_qpos_seq)
            or (t_start - last_render_mono) >= 0.35
            or any(c not in seq_map for c in cams)
        )
        if not need_render:
          time.sleep(0.015)
          continue

        if q_copy is not None and len(q_copy) == model.nq:
          data.qpos[:] = q_copy
        mujoco.mj_forward(model, data)

        now_done = time.monotonic()
        rate_ts.append(now_done)
        while rate_ts and rate_ts[0] < now_done - 1.5:
          rate_ts.pop(0)
        fps = len(rate_ts) / 1.5

        for cname in cams:
          if self._stop_event.is_set():
            break
          if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, cname) < 0:
            continue
          renderer.update_scene(data, camera=cname)
          renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
          renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
          rgb = renderer.render()
          rgba = np.concatenate([rgb, alpha_chan], axis=-1)
          next_seq = seq_map.get(cname, 0) + 1
          seq_map[cname] = next_seq
          frame = CameraFrame(
              name=cname,
              width=self._width,
              height=self._height,
              rgba_bytes=rgba.tobytes(),
              seq=next_seq,
              fovy_deg=fovy_map.get(cname, 0.0),
              fps=fps,
          )
          with self._lock:
            self._frames[cname] = frame
            self._render_fps = fps
            self._last_error = ""

        last_rendered_qpos_seq = q_seq
        last_render_mono = time.monotonic()
        elapsed = last_render_mono - t_start
        if elapsed < period:
          time.sleep(period - elapsed)
    except Exception as exc:  # pragma: no cover
      with self._lock:
        self._last_error = f"{type(exc).__name__}: {exc}"[:140]
    finally:
      if renderer is not None:
        try:
          renderer.close()
        except Exception:
          pass

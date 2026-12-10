"""Decoupled 3-Camera + 20 Hz Action/Telemetry Auto-Research Recorder for Physical DragonBot V0.3.

Designed for 10-20 round real-world Auto-Research loops with ZERO blocking impact on
the 20 Hz motor-control loop:
  - `record_tick()` logs dense 20 Hz state/action/FK/current telemetry in <0.2 ms.
  - Background daemon thread captures RGB-only (`scale=0.5, depth=0`) frames from all
    active cameras (`head_cam`, `wrist_cam`, `base_cam`, plus any extra static camera
    registered on `:18775`, e.g. `side_cam`) at ~4 fps into memory-bounded JPEGs.
  - `finalize()` runs ONLY AFTER `env.safe_park()` completes, writing:
      1. `trajectory.jsonl`    — full 20 Hz state + action + tactile + FK trace
      2. `rollout_3cam.mp4`    — synchronized multi-camera video with live HUD
      3. `keyframes_sheet.png` — stage-sampled multi-camera contact sheet for VLM/Critic
      4. `telemetry_plot.png`  — pure-PIL 4-panel time-series diagnostic plot
      5. `critic_bundle.json`  — compact quantitative summary for `robotics_critic` subagent
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import io
import json
from pathlib import Path
import struct
import subprocess
import threading
import time
from typing import Any, Optional
import urllib.request

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from manipulation.api import Action, EmptyCurrentModel, Observation, StepInfo

MAGIC_FRAME = b"DBRG"


def _fk_grasp_xyz(model: mujoco.MjModel, fk_data: mujoco.MjData, q_yam: np.ndarray) -> np.ndarray:
  fk_data.qpos[:] = 0.0
  fk_data.qpos[3:9] = q_yam[:6]
  mujoco.mj_kinematics(model, fk_data)
  sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "hand_grasp_site")
  return fk_data.site_xpos[sid].copy()


def _fetch_rgb_thumb(
    cam: str,
    host: str,
    port: int,
    timeout: float = 1.2,
) -> Optional[np.ndarray]:
  """Lightweight RGB-only 320x240 fetch (`depth=0, scale=0.5`) for background recording."""
  url = f"http://{host}:{port}/api/frame/{cam}?depth=0&scale=0.5&rgb_format=jpeg&rgb_quality=72"
  try:
    with urllib.request.urlopen(url, timeout=timeout) as resp:
      buf = resp.read()
    if len(buf) < 8 or buf[:4] != MAGIC_FRAME:
      return None
    hdr_len = struct.unpack(">I", buf[4:8])[0]
    hdr_end = 8 + hdr_len
    hdr = json.loads(buf[8:hdr_end].decode("utf-8"))
    rgb_len = int(hdr["rgb_bytes"])
    im = Image.open(io.BytesIO(buf[hdr_end : hdr_end + rgb_len])).convert("RGB")
    if im.size != (320, 240):
      im = im.resize((320, 240), Image.Resampling.BILINEAR)
    return np.asarray(im, dtype=np.uint8)
  except Exception:
    return None


def _discover_cameras(host: str, port: int, preferred: tuple[str, ...]) -> list[str]:
  """Discovers online cameras on `:18775`, preserving preferred order and appending any extra static cams."""
  try:
    with urllib.request.urlopen(f"http://{host}:{port}/api/cameras", timeout=1.5) as resp:
      payload = json.loads(resp.read().decode("utf-8"))
    online = [
        str(c["name"])
        for c in (payload.get("cameras") or [])
        if str(c.get("state", "")).upper() == "ONLINE"
    ]
    ordered = [c for c in preferred if c in online]
    for c in online:
      if c not in ordered:
        ordered.append(c)
    return ordered or list(preferred)
  except Exception:
    return list(preferred)


class _LocalMacCamReader:
  """Lightweight background ffmpeg reader for a local macOS AVFoundation USB camera (by exact name)."""

  def __init__(self, device_name: str, fps: float = 5.0, width: int = 320, height: int = 180) -> None:
    self.device_name = device_name
    self.fps = max(1.0, min(float(fps), 15.0))
    self.width = int(width)
    self.height = int(height)
    self._lock = threading.Lock()
    self._latest: Optional[np.ndarray] = None
    self._stop = threading.Event()
    self._proc: Optional[subprocess.Popen[bytes]] = None
    self._thread: Optional[threading.Thread] = None

  def start(self) -> None:
    if self._thread is not None:
      return
    self._stop.clear()
    self._thread = threading.Thread(target=self._run, daemon=True, name="ar_local_side_cam")
    self._thread.start()

  def _run(self) -> None:
    frame_bytes = self.width * self.height * 3
    cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-f", "avfoundation",
        "-framerate", "30",
        "-video_size", "1280x720",
        "-i", f"{self.device_name}:none",
        "-vf", f"fps={self.fps:.2f},scale={self.width}:{self.height}",
        "-f", "rawvideo", "-pix_fmt", "rgb24", "-",
    ]
    try:
      self._proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
      assert self._proc.stdout is not None
      while not self._stop.is_set():
        buf = self._proc.stdout.read(frame_bytes)
        if len(buf) != frame_bytes:
          break
        arr = np.frombuffer(buf, dtype=np.uint8).reshape((self.height, self.width, 3)).copy()
        # Letterbox 320x180 cleanly into 320x240 tile (zero aspect distortion!)
        tile = np.full((240, 320, 3), 16, dtype=np.uint8)
        y0 = (240 - self.height) // 2
        tile[y0 : y0 + self.height, : self.width] = arr
        with self._lock:
          self._latest = tile
    except Exception:
      pass

  def get_latest(self) -> Optional[np.ndarray]:
    with self._lock:
      return self._latest.copy() if self._latest is not None else None

  def stop(self) -> None:
    self._stop.set()
    if self._proc is not None:
      try:
        self._proc.terminate()
        self._proc.wait(timeout=1.5)
      except Exception:
        try:
          self._proc.kill()
        except Exception:
          pass
      self._proc = None
    if self._thread is not None:
      self._thread.join(timeout=1.5)
      self._thread = None


class RealTrialRecorder:
  """Zero-blocking 20 Hz telemetry + background multi-camera recorder for real-world auto-research."""

  def __init__(
      self,
      out_dir: Path,
      model: mujoco.MjModel,
      empty_model: EmptyCurrentModel,
      camera_host: str = "127.0.0.1",
      camera_port: int = 18775,
      preferred_cams: tuple[str, ...] = ("head_cam", "wrist_cam", "base_cam"),
      record_fps: float = 4.0,
      enable_cam_thread: bool = True,
      max_frames: int = 900,
      local_side_cam_device: Optional[str] = None,
      local_side_cam_label: str = "side_cam_left",
  ) -> None:
    self.out_dir = Path(out_dir)
    self.out_dir.mkdir(parents=True, exist_ok=True)
    self.model = model
    self._fk_data = mujoco.MjData(model)
    self.empty_model = empty_model
    self.camera_host = camera_host
    self.camera_port = int(camera_port)
    self.record_fps = max(1.0, min(float(record_fps), 10.0))
    self.enable_cam_thread = bool(enable_cam_thread)
    self.max_frames = int(max_frames)
    self._http_cams = (
        _discover_cameras(camera_host, camera_port, preferred_cams)
        if enable_cam_thread
        else list(preferred_cams)
    )
    self._local_cam_label = str(local_side_cam_label)
    self._local_cam: Optional[_LocalMacCamReader] = (
        _LocalMacCamReader(local_side_cam_device, fps=max(self.record_fps, 5.0))
        if (local_side_cam_device and enable_cam_thread)
        else None
    )
    self.cams = list(self._http_cams)
    if self._local_cam is not None and self._local_cam_label not in self.cams:
      self.cams.append(self._local_cam_label)

    self._traj: list[dict[str, Any]] = []
    self._frames: list[dict[str, Any]] = []
    self._lock = threading.Lock()
    self._latest: dict[str, Any] = {
        "t_s": 0.0,
        "wall_s": 0.0,
        "stage": "INIT",
        "skill": "init",
        "fk_z_cm": 0.0,
        "q_err_rad": 0.0,
        "peak_ma": 0.0,
        "max_net_ma": 0.0,
        "empty_f": 0,
        "max_temp_c": 0.0,
        "act_deg": [0.0] * 7,
        "net_ma": [0.0] * 7,
    }
    self._t0_wall = time.monotonic()
    self._stop_ev = threading.Event()
    self._thread: Optional[threading.Thread] = None
    self._pool: Optional[ThreadPoolExecutor] = None

  def start(self) -> None:
    self._t0_wall = time.monotonic()
    if not self.enable_cam_thread or self._thread is not None:
      return
    self._stop_ev.clear()
    if self._local_cam is not None:
      self._local_cam.start()
    self._pool = ThreadPoolExecutor(max_workers=max(1, len(self._http_cams)), thread_name_prefix="ar_rec")
    self._thread = threading.Thread(target=self._cam_loop, daemon=True, name="ar_cam_recorder")
    self._thread.start()

  def record_tick(
      self,
      obs: Observation,
      action: Action,
      info: StepInfo,
      stage: str = "",
      skill: str = "",
  ) -> None:
    """Fast (<0.2 ms) 20 Hz state + action + FK + tactile recorder."""
    fk_xyz = _fk_grasp_xyz(self.model, self._fk_data, obs.yam_q)
    q_tgt = action.yam_q_target if action.yam_q_target is not None else obs.yam_q
    q_err = float(np.max(np.abs(obs.yam_q - q_tgt)))
    net_ma = self.empty_model.net_contact_ma(obs.hand_currents_ma, obs.hand_actuations_deg)
    f_acts = obs.hand_actuations_deg[3:7]
    empty_f = int(np.sum((f_acts > 222.0) | ((f_acts > 205.0) & (net_ma[3:7] < 160.0))))
    peak_ma = float(np.max(np.abs(obs.hand_currents_ma)))
    max_net = float(np.max(net_ma[2:]))
    max_temp = float(np.max(obs.hand_temps_c)) if len(obs.hand_temps_c) else 0.0
    wall_s = time.monotonic() - self._t0_wall

    row = {
        "t_s": round(float(obs.timestamp_s), 3),
        "wall_s": round(wall_s, 3),
        "stage": str(stage),
        "skill": str(skill),
        "yam_q": [round(float(x), 4) for x in obs.yam_q[:6]],
        "yam_q_cmd": [round(float(x), 4) for x in q_tgt[:6]],
        "q_err_rad": round(q_err, 4),
        "fk_xyz": [round(float(x), 4) for x in fk_xyz],
        "hand_sliders": (
            [round(float(x), 3) for x in action.hand_sliders[:6]]
            if action.hand_sliders is not None
            else None
        ),
        "hand_act_deg": [round(float(x), 1) for x in obs.hand_actuations_deg[:7]],
        "hand_ma": [round(float(x), 1) for x in obs.hand_currents_ma[:7]],
        "net_ma": [round(float(x), 1) for x in net_ma[:7]],
        "hand_temp_c": [round(float(x), 1) for x in obs.hand_temps_c[:7]],
        "empty_f": empty_f,
        "peak_ma": round(peak_ma, 1),
        "max_net_ma": round(max_net, 1),
        "latched": bool(obs.hand_latched),
        "col_blocked": bool(info.collision_blocked),
        "min_clear_mm": round(float(info.min_clearance_m) * 1000.0, 1),
    }
    self._traj.append(row)

    with self._lock:
      self._latest = {
          "t_s": float(obs.timestamp_s),
          "wall_s": wall_s,
          "stage": str(stage),
          "skill": str(skill),
          "fk_z_cm": float(fk_xyz[2]) * 100.0,
          "q_err_rad": q_err,
          "peak_ma": peak_ma,
          "max_net_ma": max_net,
          "empty_f": empty_f,
          "max_temp_c": max_temp,
          "act_deg": [float(x) for x in obs.hand_actuations_deg[:7]],
          "net_ma": [float(x) for x in net_ma[:7]],
      }

  def _compose_frame_jpeg(self, imgs: dict[str, Optional[np.ndarray]], st: dict[str, Any]) -> bytes:
    tiles = []
    for cname in self.cams:
      arr = imgs.get(cname)
      if arr is None:
        arr = np.full((240, 320, 3), 24, dtype=np.uint8)
      im = Image.fromarray(arr)
      dr = ImageDraw.Draw(im)
      dr.rectangle([0, 0, 320, 18], fill=(14, 18, 26))
      dr.text((6, 3), f"{cname} | {st['stage']} ({st['t_s']:.1f}s)", fill=(225, 240, 255))
      tiles.append(np.asarray(im, dtype=np.uint8))

    strip = np.hstack(tiles)
    w_tot = strip.shape[1]
    hud_h = 52
    bar = Image.new("RGB", (w_tot, hud_h), (16, 18, 24))
    dr = ImageDraw.Draw(bar)
    l1 = (
        f"wall={st['wall_s']:.1f}s t={st['t_s']:.1f}s | {st['stage']} / {st['skill']} "
        f"| fk_z={st['fk_z_cm']:.1f}cm q_err={st['q_err_rad']:.3f}rad "
        f"| peak={st['peak_ma']:.0f}mA net={st['max_net_ma']:.0f}mA empty={st['empty_f']} T={st['max_temp_c']:.0f}C"
    )
    dr.text((8, 4), l1[:150], fill=(150, 245, 180))

    # Mini per-digit act_deg & net_ma telemetry line
    labels = ("thA", "thC", "thF", "idx", "mid", "rng", "pnk")
    parts = [
        f"{labels[i]}:{st['act_deg'][i]:.0f}d/{st['net_ma'][i]:.0f}mA"
        for i in range(min(7, len(st["act_deg"])))
    ]
    dr.text((8, 22), " ".join(parts)[:150], fill=(210, 222, 238))

    # Simple visual bar gauge for peak_ma on bottom 6 px
    frac = min(1.0, max(0.0, float(st["peak_ma"]) / 2300.0))
    bx1 = int(8 + frac * (w_tot - 16))
    col = (70, 220, 120) if frac < 0.72 else ((245, 195, 65) if frac < 0.88 else (245, 75, 75))
    dr.rectangle([8, 40, w_tot - 8, 46], fill=(40, 44, 54))
    dr.rectangle([8, 40, bx1, 46], fill=col)

    full = np.vstack([strip, np.asarray(bar, dtype=np.uint8)])
    buf = io.BytesIO()
    Image.fromarray(full).save(buf, format="JPEG", quality=82)
    return buf.getvalue()

  def _cam_loop(self) -> None:
    period = 1.0 / self.record_fps
    while not self._stop_ev.is_set() and len(self._frames) < self.max_frames:
      t0 = time.monotonic()
      if self._pool is None:
        break
      futs = {
          c: self._pool.submit(_fetch_rgb_thumb, c, self.camera_host, self.camera_port)
          for c in self._http_cams
      }
      imgs: dict[str, Optional[np.ndarray]] = {c: f.result() for c, f in futs.items()}
      if self._local_cam is not None:
        imgs[self._local_cam_label] = self._local_cam.get_latest()
      if any(v is not None for v in imgs.values()):
        with self._lock:
          st = dict(self._latest)
        jpg = self._compose_frame_jpeg(imgs, st)
        self._frames.append({
            "t_s": st["t_s"],
            "wall_s": st["wall_s"],
            "stage": st["stage"],
            "skill": st["skill"],
            "fk_z_cm": st["fk_z_cm"],
            "peak_ma": st["peak_ma"],
            "jpeg": jpg,
        })
      rem = period - (time.monotonic() - t0)
      if rem > 0.01:
        self._stop_ev.wait(rem)

  def _write_mp4(self, mp4_path: Path) -> Optional[Path]:
    if not self._frames:
      return None
    im0 = Image.open(io.BytesIO(self._frames[0]["jpeg"])).convert("RGB")
    w, h = im0.size
    # Ensure even dims for libx264 yuv420p
    w_e, h_e = (w // 2) * 2, (h // 2) * 2
    cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-s", f"{w_e}x{h_e}", "-pix_fmt", "rgb24",
        "-r", f"{self.record_fps:.2f}",
        "-i", "-",
        "-an", "-vcodec", "libx264", "-pix_fmt", "yuv420p",
        "-crf", "24", "-preset", "fast",
        str(mp4_path),
    ]
    try:
      proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
      assert proc.stdin is not None
      for fr in self._frames:
        im = Image.open(io.BytesIO(fr["jpeg"])).convert("RGB")
        if im.size != (w_e, h_e):
          im = im.crop((0, 0, w_e, h_e))
        proc.stdin.write(np.asarray(im, dtype=np.uint8).tobytes())
      proc.stdin.close()
      proc.wait(timeout=30)
      return mp4_path if proc.returncode == 0 else None
    except Exception:
      return None

  def _write_keyframes_sheet(self, out_path: Path, max_panels: int = 10) -> Optional[Path]:
    if not self._frames:
      return None
    # Pick representative frames at every stage change + mid/end of G3_CLOSE, G4_TEST_LIFT, G5_LIFT_PLACE
    chosen_idx: list[int] = []
    seen_stages: dict[str, list[int]] = {}
    for i, fr in enumerate(self._frames):
      seen_stages.setdefault(fr["stage"], []).append(i)

    priority_order = [
        "G1_SCAN", "G2_HOVER_CHECK", "G2_MOVE", "G2_MICRO_NUDGE",
        "G3_DESCEND", "G3_CLOSE", "G4_TEST_LIFT", "G4_RECOVER_RESCAN",
        "G5_LIFT_PLACE", "SAFE_PARK",
    ]
    for st in priority_order:
      idxs = seen_stages.get(st)
      if not idxs:
        continue
      if st in ("G3_CLOSE", "G5_LIFT_PLACE") and len(idxs) >= 3:
        chosen_idx.append(idxs[len(idxs) // 2])
        chosen_idx.append(idxs[-1])
      else:
        chosen_idx.append(idxs[-1])

    # Preserve chronological order & deduplicate
    chosen_idx = sorted(set(chosen_idx))
    if not chosen_idx:
      step = max(1, len(self._frames) // max_panels)
      chosen_idx = list(range(0, len(self._frames), step))[:max_panels]
    elif len(chosen_idx) > max_panels:
      sel = np.linspace(0, len(chosen_idx) - 1, max_panels).round().astype(int)
      chosen_idx = [chosen_idx[k] for k in sel]

    panels = [
        np.asarray(Image.open(io.BytesIO(self._frames[i]["jpeg"])).convert("RGB"), dtype=np.uint8)
        for i in chosen_idx
    ]
    sheet = np.vstack(panels)
    Image.fromarray(sheet).save(out_path)
    return out_path

  def _write_telemetry_plot(self, out_path: Path) -> Optional[Path]:
    if len(self._traj) < 2:
      return None
    w, h_panel = 960, 150
    n_panels = 4
    pad_l, pad_r, pad_t, pad_b = 64, 18, 22, 16
    im = Image.new("RGB", (w, h_panel * n_panels), (18, 20, 26))
    dr = ImageDraw.Draw(im)

    ts = np.array([r["wall_s"] for r in self._traj], dtype=np.float64)
    t_max = max(float(ts[-1]), 1.0)

    def _xy(t_arr: np.ndarray, y_arr: np.ndarray, y_lo: float, y_hi: float, p_idx: int) -> list[tuple[int, int]]:
      y0 = p_idx * h_panel + pad_t
      ph = h_panel - pad_t - pad_b
      pw = w - pad_l - pad_r
      pts = []
      for tv, yv in zip(t_arr, y_arr):
        px = int(round(pad_l + (tv / t_max) * pw))
        yn = (yv - y_lo) / max(y_hi - y_lo, 1e-6)
        py = int(round(y0 + ph * (1.0 - float(np.clip(yn, 0.0, 1.0)))))
        pts.append((px, py))
      return pts

    # Stage transition vertical guides
    stage_changes: list[tuple[float, str]] = []
    prev_st = None
    for r in self._traj:
      if r["stage"] != prev_st:
        stage_changes.append((float(r["wall_s"]), str(r["stage"])))
        prev_st = r["stage"]

    panel_specs = [
        ("FK Z (cm) [cyan] & YAM q_err*100 (rad*100) [amber]", 0.0, 48.0),
        ("Finger Actuations (deg): thF/idx/mid/rng/pnk (red dashed = 222 deg empty)", 0.0, 255.0),
        ("Peak Raw mA [white] & Max Net Contact mA [green] (red = 2300 mA latch)", 0.0, 2400.0),
        ("Hand Max Temp (C) [orange] & Empty Fingers*10 [magenta]", 0.0, 52.0),
    ]
    for p_idx, (title, y_lo, y_hi) in enumerate(panel_specs):
      y_top = p_idx * h_panel
      dr.rectangle([pad_l, y_top + pad_t, w - pad_r, y_top + h_panel - pad_b], outline=(55, 62, 76), fill=(24, 27, 35))
      dr.text((pad_l + 4, y_top + 4), title, fill=(220, 232, 245))
      dr.text((4, y_top + pad_t), f"{y_hi:.0f}", fill=(140, 150, 168))
      dr.text((4, y_top + h_panel - pad_b - 10), f"{y_lo:.0f}", fill=(140, 150, 168))
      for t_sc, st_name in stage_changes:
        px = int(round(pad_l + (t_sc / t_max) * (w - pad_l - pad_r)))
        dr.line([(px, y_top + pad_t), (px, y_top + h_panel - pad_b)], fill=(48, 56, 72), width=1)
        if p_idx == 0:
          dr.text((px + 2, y_top + pad_t + 2), st_name[:8], fill=(130, 145, 170))

    # Panel 0: FK Z cm + q_err * 100
    fk_z = np.array([r["fk_xyz"][2] * 100.0 for r in self._traj], dtype=np.float64)
    q_err_100 = np.array([r["q_err_rad"] * 100.0 for r in self._traj], dtype=np.float64)
    dr.line(_xy(ts, fk_z, 0.0, 48.0, 0), fill=(70, 225, 245), width=2)
    dr.line(_xy(ts, q_err_100, 0.0, 48.0, 0), fill=(250, 195, 70), width=1)

    # Panel 1: Finger actuations [2..6] + 222 deg reference
    f_cols = [(240, 130, 245), (90, 210, 255), (95, 240, 145), (255, 210, 85), (255, 125, 95)]
    ref_222 = _xy(np.array([0.0, t_max]), np.array([222.0, 222.0]), 0.0, 255.0, 1)
    dr.line(ref_222, fill=(220, 65, 65), width=1)
    for k, a_i in enumerate((2, 3, 4, 5, 6)):
      ys = np.array([r["hand_act_deg"][a_i] for r in self._traj], dtype=np.float64)
      dr.line(_xy(ts, ys, 0.0, 255.0, 1), fill=f_cols[k], width=1)

    # Panel 2: Peak raw mA + Max net mA + 2300 mA latch ref
    ref_2300 = _xy(np.array([0.0, t_max]), np.array([2300.0, 2300.0]), 0.0, 2400.0, 2)
    dr.line(ref_2300, fill=(220, 65, 65), width=1)
    p_ma = np.array([r["peak_ma"] for r in self._traj], dtype=np.float64)
    n_ma = np.array([r["max_net_ma"] for r in self._traj], dtype=np.float64)
    dr.line(_xy(ts, p_ma, 0.0, 2400.0, 2), fill=(235, 240, 245), width=1)
    dr.line(_xy(ts, n_ma, 0.0, 2400.0, 2), fill=(85, 240, 135), width=2)

    # Panel 3: Max temp C + empty_f * 10
    temps = np.array([max(r["hand_temp_c"]) if r["hand_temp_c"] else 0.0 for r in self._traj], dtype=np.float64)
    empt = np.array([r["empty_f"] * 10.0 for r in self._traj], dtype=np.float64)
    dr.line(_xy(ts, temps, 0.0, 52.0, 3), fill=(255, 160, 70), width=2)
    dr.line(_xy(ts, empt, 0.0, 52.0, 3), fill=(235, 95, 225), width=1)

    im.save(out_path)
    return out_path

  def _summarize_stages(self) -> dict[str, Any]:
    stages: dict[str, list[dict[str, Any]]] = {}
    pause_gaps: list[dict[str, Any]] = []
    for i, r in enumerate(self._traj):
      stages.setdefault(r["stage"], []).append(r)
      if i > 0:
        dt_w = r["wall_s"] - self._traj[i - 1]["wall_s"]
        if dt_w >= 2.0:
          pause_gaps.append({
              "wall_s": r["wall_s"],
              "gap_s": round(dt_w, 2),
              "stage": r["stage"],
              "skill": r["skill"],
          })
    per_stage = {}
    for st, rows in stages.items():
      per_stage[st] = {
          "ticks": len(rows),
          "wall_span_s": round(rows[-1]["wall_s"] - rows[0]["wall_s"], 2),
          "fk_z_min_cm": round(min(r["fk_xyz"][2] * 100.0 for r in rows), 1),
          "fk_z_max_cm": round(max(r["fk_xyz"][2] * 100.0 for r in rows), 1),
          "q_err_end_rad": rows[-1]["q_err_rad"],
          "peak_ma": round(max(r["peak_ma"] for r in rows), 1),
          "max_net_ma": round(max(r["max_net_ma"] for r in rows), 1),
          "empty_f_end": rows[-1]["empty_f"],
          "col_blocked_ticks": sum(1 for r in rows if r["col_blocked"]),
      }
    return {
        "n_ticks": len(self._traj),
        "n_video_frames": len(self._frames),
        "cameras_recorded": list(self.cams),
        "max_temp_c": round(
            max((max(r["hand_temp_c"]) for r in self._traj if r["hand_temp_c"]), default=0.0), 1
        ),
        "any_latched": any(r["latched"] for r in self._traj),
        "total_col_blocked_ticks": sum(1 for r in self._traj if r["col_blocked"]),
        "pause_gaps_gt_2s": pause_gaps,
        "per_stage": per_stage,
    }

  def finalize(self, status: str = "unknown") -> dict[str, Optional[str]]:
    """Stops background camera capture and renders all Auto-Research artifacts AFTER safe park."""
    self._stop_ev.set()
    if self._thread is not None:
      self._thread.join(timeout=2.5)
      self._thread = None
    if self._local_cam is not None:
      self._local_cam.stop()
    if self._pool is not None:
      self._pool.shutdown(wait=False)
      self._pool = None

    traj_path = self.out_dir / "trajectory.jsonl"
    with traj_path.open("w", encoding="utf-8") as f:
      for r in self._traj:
        f.write(json.dumps(r, separators=(",", ":")) + "\n")

    mp4_path = self._write_mp4(self.out_dir / "rollout_3cam.mp4")
    sheet_path = self._write_keyframes_sheet(self.out_dir / "keyframes_sheet.png")
    plot_path = self._write_telemetry_plot(self.out_dir / "telemetry_plot.png")

    bundle = {
        "status": status,
        "out_dir": str(self.out_dir),
        "artifacts": {
            "trajectory_jsonl": str(traj_path),
            "rollout_mp4": str(mp4_path) if mp4_path else None,
            "keyframes_sheet_png": str(sheet_path) if sheet_path else None,
            "telemetry_plot_png": str(plot_path) if plot_path else None,
        },
        "summary": self._summarize_stages(),
    }
    bundle_path = self.out_dir / "critic_bundle.json"
    bundle_path.write_text(json.dumps(bundle, indent=2) + "\n", encoding="utf-8")
    return {
        "trajectory_jsonl": str(traj_path),
        "rollout_mp4": str(mp4_path) if mp4_path else None,
        "keyframes_sheet_png": str(sheet_path) if sheet_path else None,
        "telemetry_plot_png": str(plot_path) if plot_path else None,
        "critic_bundle_json": str(bundle_path),
    }


def append_autoresearch_ledger(
    ledger_path: Path,
    *,
    round_id: str,
    commit: str,
    hypothesis: str,
    trial_dir: str,
    outcome: str,
    decision: str,
    metrics: dict[str, Any],
    critic_notes: str = "",
) -> None:
  """Appends one structured real-world Auto-Research experiment record to JSONL ledger."""
  ledger_path.parent.mkdir(parents=True, exist_ok=True)
  entry = {
      "round_id": round_id,
      "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
      "commit": commit,
      "hypothesis": hypothesis,
      "trial_dir": trial_dir,
      "outcome": outcome,
      "decision": decision,
      "metrics": metrics,
      "critic_notes": critic_notes,
  }
  with ledger_path.open("a", encoding="utf-8") as f:
    f.write(json.dumps(entry, ensure_ascii=False) + "\n")

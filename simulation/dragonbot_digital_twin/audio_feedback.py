"""Non-blocking, synthesized tactile & state audio feedback for solo teleoperation.

Generates tiny musical PCM ``.wav`` cues once into ``${TMPDIR}/dragonbot_sfx/``
and plays them asynchronously via macOS ``afplay`` (or silently no-ops on
headless hosts without ``afplay``). Never blocks the MuJoCo physics thread.
"""

from __future__ import annotations

import math
from pathlib import Path
import queue
import shutil
import struct
import subprocess
import tempfile
import threading
import time
import wave


def _write_wav(path: Path, samples: list[float], sample_rate: int = 22050) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  with wave.open(str(path), "wb") as wf:
    wf.setnchannels(1)
    wf.setsampwidth(2)
    wf.setframerate(sample_rate)
    frames = bytearray()
    for s in samples:
      v = int(max(-1.0, min(1.0, s)) * 32767.0)
      frames.extend(struct.pack("<h", v))
    wf.writeframes(bytes(frames))


def _tone_segment(
    freqs_hz: list[float],
    dur_s: float,
    amp: float = 0.28,
    sample_rate: int = 22050,
) -> list[float]:
  n = max(1, int(dur_s * sample_rate))
  fade = max(1, min(n // 4, int(0.008 * sample_rate)))
  out: list[float] = []
  inv_k = 1.0 / max(1, len(freqs_hz))
  for i in range(n):
    t = i / sample_rate
    env = 1.0
    if i < fade:
      env = 0.5 * (1.0 - math.cos(math.pi * i / fade))
    elif i > n - fade:
      env = 0.5 * (1.0 - math.cos(math.pi * (n - i) / fade))
    val = sum(math.sin(2.0 * math.pi * f * t) for f in freqs_hz) * inv_k
    out.append(amp * env * val)
  return out


def _silence(dur_s: float, sample_rate: int = 22050) -> list[float]:
  return [0.0] * max(1, int(dur_s * sample_rate))


def _ensure_sfx_files(sfx_dir: Path) -> dict[str, Path]:
  specs: dict[str, list[float]] = {
      # Arm clutch engaged: crisp ascending 2-note chime
      "clutch_on": _tone_segment([523.25], 0.045, 0.24) + _tone_segment([783.99], 0.060, 0.26),
      # Arm clutch released: calm descending chime
      "clutch_off": _tone_segment([622.25], 0.040, 0.20) + _tone_segment([440.0], 0.055, 0.20),
      # Right hand armed LIVE: bright double pip up
      "hand_live": _tone_segment([659.25], 0.045, 0.25) + _silence(0.025) + _tone_segment([987.77], 0.070, 0.27),
      # Right hand back to STANDBY/FROZEN: gentle double pip down
      "hand_standby": _tone_segment([523.25], 0.045, 0.22) + _silence(0.025) + _tone_segment([349.23], 0.070, 0.22),
      # Fingertip touches shoe: subtle short tactile tick
      "contact": _tone_segment([1046.5], 0.022, 0.22),
      # Multi-finger + thumb grasp contact locked on shoe: warm major triad
      "grasp_lock": _tone_segment([523.25, 659.25, 783.99], 0.130, 0.26),
      # Collision guard / workspace boundary warning: muted low double thump
      "boundary": _tone_segment([185.0, 220.0], 0.090, 0.28),
      # Occlusion glitch filtered: soft short muted click
      "glitch": _tone_segment([293.66], 0.028, 0.16),
      # Ego recording start / stop
      "rec_start": _tone_segment([880.0], 0.055, 0.24) + _silence(0.02) + _tone_segment([1174.66], 0.075, 0.24),
      "rec_stop": _tone_segment([880.0], 0.055, 0.22) + _silence(0.02) + _tone_segment([587.33], 0.075, 0.22),
      # Workflow preset confirmation
      "preset": _tone_segment([587.33], 0.045, 0.20) + _tone_segment([739.99], 0.055, 0.20),
  }
  paths: dict[str, Path] = {}
  for name, samples in specs.items():
    p = sfx_dir / f"{name}.wav"
    if not p.exists():
      _write_wav(p, samples)
    paths[name] = p
  return paths


_DEFAULT_COOLDOWNS: dict[str, float] = {
    "clutch_on": 0.15,
    "clutch_off": 0.15,
    "hand_live": 0.25,
    "hand_standby": 0.25,
    "contact": 0.16,
    "grasp_lock": 1.20,
    "boundary": 0.50,
    "glitch": 0.45,
    "rec_start": 0.30,
    "rec_stop": 0.30,
    "preset": 0.20,
}


class AudioFeedback:
  """Lightweight async audio cue player for teleoperation state & tactile events."""

  def __init__(self, enabled: bool = True) -> None:
    self.enabled: bool = bool(enabled)
    self._player: str | None = shutil.which("afplay")
    self._sfx_dir = Path(tempfile.gettempdir()) / "dragonbot_sfx"
    self._paths: dict[str, Path] = _ensure_sfx_files(self._sfx_dir)
    self._last_played: dict[str, float] = {}
    self._q: queue.Queue[Path] = queue.Queue(maxsize=8)
    self._thread = threading.Thread(target=self._worker, daemon=True, name="dragonbot-sfx")
    self._thread.start()

  @property
  def available(self) -> bool:
    return self._player is not None

  def play(self, cue: str, *, cooldown_s: float | None = None) -> bool:
    if not self.enabled or self._player is None:
      return False
    path = self._paths.get(cue)
    if path is None:
      return False
    now = time.monotonic()
    cd = _DEFAULT_COOLDOWNS.get(cue, 0.15) if cooldown_s is None else float(cooldown_s)
    if (now - self._last_played.get(cue, -10.0)) < cd:
      return False
    self._last_played[cue] = now
    try:
      self._q.put_nowait(path)
      return True
    except queue.Full:
      return False

  def _worker(self) -> None:
    while True:
      path = self._q.get()
      try:
        if self._player is not None:
          subprocess.Popen(
              [self._player, "-v", "0.75", str(path)],
              stdout=subprocess.DEVNULL,
              stderr=subprocess.DEVNULL,
          )
      except Exception:
        pass

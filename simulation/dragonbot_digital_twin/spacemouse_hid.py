"""Native cross-platform 3Dconnexion SpaceMouse HID reader (macOS BT/USB & Linux).

Tested with 3Dconnexion SpaceMouse Wireless BT (0x256f:0xc63a) via ``hidapi``
on Apple Silicon macOS (zero 3Dconnexion driver or ROS2 install required on Mac).

Maps SpaceMouse 6-DOF puck deflections to Dragonbot body-frame holonomic Twist:
  - Push forward  (-ty) -> +vx (m/s)
  - Push left     (-tx) -> +vy (m/s)
  - Twist CCW     (-rz) -> +wz (rad/s)
  - Left button         -> optional deadman enable for real hardware
  - Right button        -> instant E-STOP / zero velocity
"""

from __future__ import annotations

from dataclasses import dataclass
import struct
import threading
import time
from typing import Optional

import numpy as np

try:
  import hid
  _HAS_HID = True
except ImportError:
  _HAS_HID = False

# Known 3Dconnexion / Logitech SpaceMouse USB/BT Vendor IDs
_SPACEMOUSE_VIDS = (0x256F, 0x046D)
_AXIS_FULL_SCALE = 350.0


@dataclass
class SpaceMouseState:
  connected: bool = False
  product_name: str = ""
  raw_axes: tuple[float, float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
  vx: float = 0.0          # body-frame forward (m/s)
  vy: float = 0.0          # body-frame left (m/s)
  wz: float = 0.0          # yaw CCW (rad/s)
  btn_left: bool = False
  btn_right: bool = False
  last_event_ts: float = 0.0


def _apply_deadzone(v: float, dz: float) -> float:
  av = abs(v)
  if av <= dz:
    return 0.0
  return float(np.sign(v) * min(1.0, (av - dz) / max(1.0 - dz, 1e-6)))


def find_spacemouse_device() -> Optional[dict]:
  """Finds the 3Dconnexion Multi-Axis Controller HID interface (usage_page=1, usage=8)."""
  if not _HAS_HID:
    return None
  candidates = []
  for d in hid.enumerate():
    vid = int(d.get("vendor_id", 0))
    prod = str(d.get("product_string", ""))
    mfg = str(d.get("manufacturer_string", ""))
    is_3dc = (
        vid == 0x256F
        or "spacemouse" in prod.lower()
        or "3dconnexion" in mfg.lower()
    )
    if not is_3dc:
      continue
    if int(d.get("usage_page", 0)) == 0x1 and int(d.get("usage", 0)) == 0x8:
      return d
    candidates.append(d)
  return candidates[0] if candidates else None


class SpaceMouseHIDReader:
  """Background non-blocking HID reader for MacBook SpaceMouse base teleop."""

  def __init__(
      self,
      max_xy_vel: float = 0.20,
      max_wz_vel: float = 0.60,
      deadzone: float = 0.08,
      ema_alpha: float = 0.40,
  ) -> None:
    self.max_xy_vel = float(max_xy_vel)
    self.max_wz_vel = float(max_wz_vel)
    self.deadzone = float(deadzone)
    self.ema_alpha = float(ema_alpha)

    self._lock = threading.Lock()
    self._state = SpaceMouseState()
    self._raw = np.zeros(6, dtype=np.float64)   # [tx, ty, tz, rx, ry, rz] in [-1, 1]
    self._filt = np.zeros(3, dtype=np.float64)  # [vx, vy, wz]
    self._stop_evt = threading.Event()
    self._thread = threading.Thread(target=self._loop, daemon=True)
    self._thread.start()

  def set_limits(self, max_xy_vel: float, max_wz_vel: float) -> None:
    with self._lock:
      self.max_xy_vel = float(np.clip(max_xy_vel, 0.05, 0.50))
      self.max_wz_vel = float(np.clip(max_wz_vel, 0.15, 1.50))

  def get_state(self) -> SpaceMouseState:
    with self._lock:
      s = self._state
      return SpaceMouseState(
          connected=s.connected,
          product_name=s.product_name,
          raw_axes=s.raw_axes,
          vx=s.vx,
          vy=s.vy,
          wz=s.wz,
          btn_left=s.btn_left,
          btn_right=s.btn_right,
          last_event_ts=s.last_event_ts,
      )

  def _parse_report(self, pkt: list[int]) -> bool:
    if not pkt:
      return False
    rid = pkt[0]
    n = len(pkt)
    if rid == 1 and n >= 13:
      # Combined 6-DOF report (SpaceMouse Wireless BT 0x256f:0xc63a & Universal Receiver)
      vals = struct.unpack("<6h", bytes(pkt[1:13]))
      self._raw[:] = np.clip(np.asarray(vals, dtype=np.float64) / _AXIS_FULL_SCALE, -1.0, 1.0)
      return True
    if rid == 1 and n >= 7:
      vals = struct.unpack("<3h", bytes(pkt[1:7]))
      self._raw[0:3] = np.clip(np.asarray(vals, dtype=np.float64) / _AXIS_FULL_SCALE, -1.0, 1.0)
      return True
    if rid == 2 and n >= 7:
      vals = struct.unpack("<3h", bytes(pkt[1:7]))
      self._raw[3:6] = np.clip(np.asarray(vals, dtype=np.float64) / _AXIS_FULL_SCALE, -1.0, 1.0)
      return True
    if rid == 3 and n >= 2:
      mask = pkt[1]
      with self._lock:
        self._state.btn_left = bool(mask & 0x01)
        self._state.btn_right = bool(mask & 0x02)
      return True
    return False

  def _loop(self) -> None:
    if not _HAS_HID:
      return
    dev = None
    last_scan = 0.0

    while not self._stop_evt.is_set():
      if dev is None:
        now = time.monotonic()
        if now - last_scan < 1.5:
          time.sleep(0.1)
          continue
        last_scan = now
        info = find_spacemouse_device()
        if info is None:
          continue
        try:
          h = hid.device()
          h.open_path(info["path"])
          h.set_nonblocking(1)
          dev = h
          self._raw[:] = 0.0
          self._filt[:] = 0.0
          with self._lock:
            self._state.connected = True
            self._state.product_name = str(info.get("product_string", "SpaceMouse"))
            self._state.vx = self._state.vy = self._state.wz = 0.0
            self._state.btn_left = self._state.btn_right = False
        except OSError:
          dev = None
        continue

      # Drain all pending HID reports at ~100 Hz
      try:
        got_any = False
        for _ in range(16):
          pkt = dev.read(64)
          if not pkt:
            break
          if self._parse_report(pkt):
            got_any = True
      except OSError:
        try:
          dev.close()
        except OSError:
          pass
        dev = None
        self._raw[:] = 0.0
        self._filt[:] = 0.0
        with self._lock:
          self._state.connected = False
          self._state.vx = self._state.vy = self._state.wz = 0.0
          self._state.btn_left = self._state.btn_right = False
        continue

      # Map 3Dconnexion puck axes -> Dragonbot body-frame holonomic Twist:
      #   push forward (ty < 0) -> +vx
      #   push left    (tx < 0) -> +vy
      #   twist CCW    (rz < 0) -> +wz
      vx_n = _apply_deadzone(-float(self._raw[1]), self.deadzone)
      vy_n = _apply_deadzone(-float(self._raw[0]), self.deadzone)
      wz_n = _apply_deadzone(-float(self._raw[5]), self.deadzone)

      with self._lock:
        des = np.array([
            vx_n * self.max_xy_vel,
            vy_n * self.max_xy_vel,
            wz_n * self.max_wz_vel,
        ], dtype=np.float64)
        a = self.ema_alpha
        self._filt = a * des + (1.0 - a) * self._filt
        if float(np.max(np.abs(des))) == 0.0 and float(np.max(np.abs(self._filt))) < 1e-3:
          self._filt[:] = 0.0

        self._state.raw_axes = tuple(float(x) for x in self._raw)
        self._state.vx = float(self._filt[0])
        self._state.vy = float(self._filt[1])
        self._state.wz = float(self._filt[2])
        if got_any:
          self._state.last_event_ts = time.monotonic()

      time.sleep(0.01)

    if dev is not None:
      try:
        dev.close()
      except OSError:
        pass

  def close(self) -> None:
    self._stop_evt.set()

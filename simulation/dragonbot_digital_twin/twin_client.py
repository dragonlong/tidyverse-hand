"""Non-blocking TCP client on MacBook for the Robot-PC ROS2 bridge (127.0.0.1:18765).

Connects cleanly over an SSH port-forward:
    ssh -N -L 18765:127.0.0.1:18765 <robot-pc>

When the Robot PC is offline, the client stays cleanly disconnected so the
MuJoCo Studio Digital Twin runs 100% standalone in PREVIEW (Sim Only) mode.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import socket
import threading
import time
from typing import Optional


@dataclass
class TwinTelemetry:
  connected: bool = False
  armed: bool = False
  estop: bool = False
  fault: str = ""
  latency_ms: float = 0.0
  yam_q: Optional[list[float]] = None
  yam_age_s: float = -1.0
  hand_actuations: Optional[list[float]] = None
  hand_currents_ma: Optional[list[float]] = None
  hand_temps_c: Optional[list[float]] = None
  hand_latched: bool = False
  max_hand_current_ma: float = 1500.0
  hand_age_s: float = -1.0
  base_vel: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
  base_age_s: float = -1.0
  last_rx_monotonic: float = 0.0


class TwinBridgeClient:
  """Background JSON-over-TCP client to dragonbot_mac_bridge on Robot PC."""

  def __init__(self, host: str = "127.0.0.1", port: int = 18765) -> None:
    self.host = host
    self.port = int(port)
    self._lock = threading.Lock()
    self._sock: Optional[socket.socket] = None
    self._telem = TwinTelemetry()
    self._stop_evt = threading.Event()
    self._connect_evt = threading.Event()
    self._auto_retry_ts = 0.0

    self._thread = threading.Thread(target=self._io_loop, daemon=True)
    self._thread.start()

  def request_connect(self) -> None:
    self._connect_evt.set()

  def get_telemetry(self) -> TwinTelemetry:
    with self._lock:
      t = self._telem
      return TwinTelemetry(
          connected=t.connected,
          armed=t.armed,
          estop=t.estop,
          fault=t.fault,
          latency_ms=t.latency_ms,
          yam_q=list(t.yam_q) if t.yam_q is not None else None,
          yam_age_s=t.yam_age_s,
          hand_actuations=list(t.hand_actuations) if t.hand_actuations is not None else None,
          hand_currents_ma=list(t.hand_currents_ma) if t.hand_currents_ma is not None else None,
          hand_temps_c=list(t.hand_temps_c) if t.hand_temps_c is not None else None,
          hand_latched=t.hand_latched,
          max_hand_current_ma=t.max_hand_current_ma,
          hand_age_s=t.hand_age_s,
          base_vel=list(t.base_vel),
          base_age_s=t.base_age_s,
          last_rx_monotonic=t.last_rx_monotonic,
      )

  def _send_json(self, obj: dict) -> bool:
    raw = (json.dumps(obj) + "\n").encode("utf-8")
    with self._lock:
      sock = self._sock
    if sock is None:
      return False
    try:
      sock.sendall(raw)
      return True
    except OSError:
      self._drop_socket()
      return False

  def send_mode(self, mode: str, sim_arm_q: Optional[list[float]] = None) -> bool:
    pkt: dict = {"type": "mode", "mode": mode}
    if sim_arm_q is not None:
      pkt["sim_arm_q"] = [float(x) for x in sim_arm_q[:6]]
    return self._send_json(pkt)

  def send_cmd(
      self,
      arm_q: Optional[list[float]] = None,
      hand_q: Optional[list[float]] = None,
      base_vel: Optional[list[float]] = None,
      hand_torque_limit_ma: Optional[list[float]] = None,
  ) -> bool:
    pkt: dict = {"type": "cmd"}
    if arm_q is not None:
      pkt["arm_q"] = [float(x) for x in arm_q[:6]]
    if hand_q is not None:
      pkt["hand_q"] = [float(x) for x in hand_q[:16]]
    if base_vel is not None:
      pkt["base_vel"] = [float(x) for x in base_vel[:3]]
    if hand_torque_limit_ma is not None and len(hand_torque_limit_ma) == 7:
      pkt["hand_torque_limit_ma"] = [float(x) for x in hand_torque_limit_ma[:7]]
    return self._send_json(pkt)

  def _drop_socket(self) -> None:
    with self._lock:
      if self._sock is not None:
        try:
          self._sock.close()
        except OSError:
          pass
        self._sock = None
      self._telem.connected = False
      self._telem.armed = False

  def _io_loop(self) -> None:
    buf = b""
    last_ping = 0.0
    while not self._stop_evt.is_set():
      with self._lock:
        sock = self._sock

      if sock is None:
        now = time.monotonic()
        if self._connect_evt.is_set() or (now - self._auto_retry_ts) >= 2.0:
          self._connect_evt.clear()
          self._auto_retry_ts = now
          s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
          s.settimeout(0.25)
          try:
            s.connect((self.host, self.port))
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.settimeout(0.15)
            with self._lock:
              self._sock = s
              self._telem.connected = True
              self._telem.fault = ""
            buf = b""
            last_ping = 0.0
          except OSError:
            s.close()
        else:
          time.sleep(0.1)
        continue

      # Connected: send 5 Hz heartbeat ping + read telemetry
      now = time.monotonic()
      if now - last_ping >= 0.2:
        last_ping = now
        if not self._send_json({"type": "ping", "ts": time.time()}):
          continue

      try:
        chunk = sock.recv(4096)
        if not chunk:
          self._drop_socket()
          continue
        buf += chunk
        while b"\n" in buf:
          line, buf = buf.split(b"\n", 1)
          if line.strip():
            self._handle_line(line.decode("utf-8", errors="ignore"))
      except socket.timeout:
        continue
      except OSError:
        self._drop_socket()

  def _handle_line(self, text: str) -> None:
    try:
      pkt = json.loads(text)
    except json.JSONDecodeError:
      return
    if pkt.get("type") != "telemetry":
      return
    ts = float(pkt.get("ts", 0.0))
    lat = max(0.0, (time.time() - ts) * 1000.0) if ts > 0 else 0.0
    with self._lock:
      self._telem.connected = True
      self._telem.armed = bool(pkt.get("armed", False))
      self._telem.estop = bool(pkt.get("estop", False))
      self._telem.fault = str(pkt.get("fault", ""))
      self._telem.latency_ms = min(lat, 999.0)
      self._telem.yam_q = pkt.get("yam_q")
      self._telem.yam_age_s = float(pkt.get("yam_age_s", -1.0))
      self._telem.hand_actuations = pkt.get("hand_actuations")
      self._telem.hand_currents_ma = pkt.get("hand_currents_ma")
      self._telem.hand_temps_c = pkt.get("hand_temps_c")
      self._telem.hand_latched = bool(pkt.get("hand_latched", False))
      self._telem.max_hand_current_ma = float(pkt.get("max_hand_current_ma", 1500.0))
      self._telem.hand_age_s = float(pkt.get("hand_age_s", -1.0))
      bv = pkt.get("base_vel")
      if bv is not None and len(bv) == 3:
        self._telem.base_vel = [float(x) for x in bv]
      self._telem.base_age_s = float(pkt.get("base_age_s", -1.0))
      self._telem.last_rx_monotonic = time.monotonic()

  def close(self) -> None:
    self._stop_evt.set()
    self._drop_socket()

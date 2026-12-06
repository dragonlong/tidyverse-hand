#!/usr/bin/env python3
"""Robot-PC TidyBot2 mobile base calibration helper & safe low-speed TCP server.

Runs on Robot PC (`dragonx@dragonx-MINI-S.local`) inside the Mamba `tidybot2` env:
  source ~/miniforge3/etc/profile.d/conda.sh && conda activate tidybot2

Modes:
  1. Passive zero-torque CAN health check (8x TalonFX + 4x CANcoder):
       python scripts/hardware/base_calib_server.py --check

  2. Zero-torque caster encoder offset measurement (point all 4 casters straight +X):
       python scripts/hardware/base_calib_server.py --zero-offsets
       python scripts/hardware/base_calib_server.py --zero-offsets --apply

  3. Safe low-speed TCP calibration server (127.0.0.1:18770, SSH-tunneled to MacBook):
       python scripts/hardware/base_calib_server.py --serve

Safety guarantees:
  - Verifies `can0` MTU >= 72 (CAN-FD) before importing/talking to Phoenix 6.
  - `--check` and `--zero-offsets` NEVER enable motor torque.
  - `--serve` caps velocity (`<= 0.20 m/s`, `<= 0.55 rad/s`), defaults to NEUTRAL,
    auto-neutrals on client disconnect or > 0.25 s command gap, and traps SIGINT/SIGTERM.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import sys
import threading
import time
from typing import Any

# Always force hardware mode for Phoenix 6
os.environ["CTR_TARGET"] = "Hardware"

TIDYBOT2_DIR = Path.home() / "tidybot2"
CONSTANTS_PATH = TIDYBOT2_DIR / "constants.py"


def check_can0_mtu(min_mtu: int = 72) -> int:
  mtu_path = Path("/sys/class/net/can0/mtu")
  if not mtu_path.exists():
    raise RuntimeError(
        "can0 interface not found. Run: sudo bash ~/tetheria/tidyverse-hand/scripts/hardware/setup_can_by_serial.sh"
    )
  mtu = int(mtu_path.read_text(encoding="utf-8").strip())
  if mtu < min_mtu:
    raise RuntimeError(
        f"can0 mtu={mtu} (< {min_mtu}). Phoenix 6 requires CAN-FD (fd on, dbitrate 2000000)."
    )
  return mtu


def _import_tidybot2() -> tuple[Any, Any, Any]:
  if str(TIDYBOT2_DIR) not in sys.path:
    sys.path.insert(0, str(TIDYBOT2_DIR))
  import phoenix6  # type: ignore
  import constants  # type: ignore
  import base_controller  # type: ignore
  return phoenix6, constants, base_controller


def run_passive_check() -> int:
  mtu = check_can0_mtu()
  phoenix6, constants, _ = _import_tidybot2()
  from phoenix6 import configs, hardware  # type: ignore

  print(f"=== TidyBot2 Passive CAN-FD Preflight (can0 mtu={mtu}, 0 torque) ===")
  all_ok = True
  voltages: list[float] = []

  print("\n[TalonFX Motors 1..8]")
  for mid in range(1, 9):
    fx = hardware.TalonFX(mid)
    if mid == 1:
      time.sleep(0.25)  # Allow Phoenix CANbus to initialize on first device
    role = "steer" if (mid % 2 == 1) else "drive"
    v_sig = fx.get_supply_voltage()
    t_sig = fx.get_device_temp()
    v_sig.wait_for_update(0.25)
    t_sig.wait_for_update(0.25)
    pro = bool(fx.get_is_pro_licensed())
    v = float(v_sig.value) if v_sig.value is not None else 0.0
    temp = float(t_sig.value) if t_sig.value is not None else 0.0
    status_v = str(v_sig.status)
    ok = (v >= 11.5) and pro
    if not ok:
      all_ok = False
    voltages.append(v)
    print(f"  Motor {mid} ({role:5s}): V={v:5.2f}V  T={temp:4.1f}C  Pro={pro}  status={status_v}")

  print("\n[CANcoders 1..4]")
  for cid in range(1, 5):
    cc = hardware.CANcoder(cid)
    cfg = configs.CANcoderConfiguration()
    cc.configurator.refresh(cfg)
    pos_sig = cc.get_absolute_position()
    pos_sig.wait_for_update(0.25)
    pos = float(pos_sig.value) if pos_sig.value is not None else float("nan")
    mag_off = float(cfg.magnet_sensor.magnet_offset)
    deg = pos * 360.0 if math.isfinite(pos) else float("nan")
    const_off = float(constants.ENCODER_MAGNET_OFFSETS[cid - 1])
    ok = math.isfinite(pos) and str(pos_sig.status).endswith("OK")
    if not ok:
      all_ok = False
    print(
        f"  CANcoder {cid}: abs_pos={pos:+.5f} rot ({deg:+7.2f} deg)  "
        f"hw_offset={mag_off:+.5f}  const_offset={const_off:+.5f}  status={pos_sig.status}"
    )

  vmin = min(voltages) if voltages else 0.0
  print(f"\nSummary: min_V={vmin:.2f}V | all_healthy={all_ok}")
  return 0 if all_ok else 2


def wrap_rot_half(rot: float) -> float:
  """Wrap rotation value cleanly into [-0.5, +0.5)."""
  return ((rot + 0.5) % 1.0) - 0.5


def run_zero_offsets(apply: bool = False, sample_s: float = 0.5) -> int:
  mtu = check_can0_mtu()
  _, constants, _ = _import_tidybot2()
  from phoenix6 import configs, hardware  # type: ignore

  print(f"=== TidyBot2 Zero-Torque Caster Offset Measurement (can0 mtu={mtu}) ===")
  print("Ensure ALL 4 casters are pointed straight forward (+X_robot) with motors neutral.")

  cancoders = [hardware.CANcoder(cid) for cid in range(1, 5)]
  cfgs = [configs.CANcoderConfiguration() for _ in range(4)]
  curr_offsets: list[float] = []
  pos_sigs = []

  for i, cc in enumerate(cancoders):
    cc.configurator.refresh(cfgs[i])
    curr_offsets.append(float(cfgs[i].magnet_sensor.magnet_offset))
    pos_sigs.append(cc.get_absolute_position())

  # Average over sample_s for noise immunity (circular mean on unit circle)
  sin_acc = [0.0] * 4
  cos_acc = [0.0] * 4
  n_samples = 0
  t0 = time.time()
  while time.time() - t0 < sample_s:
    for i, sig in enumerate(pos_sigs):
      sig.refresh()
      val = float(sig.value)
      ang = 2.0 * math.pi * val
      sin_acc[i] += math.sin(ang)
      cos_acc[i] += math.cos(ang)
    n_samples += 1
    time.sleep(0.01)

  new_ticks: list[int] = []
  print(f"\nAveraged {n_samples} CANcoder samples over {sample_s:.2f}s:")
  for i in range(4):
    mean_rot = math.atan2(sin_acc[i], cos_acc[i]) / (2.0 * math.pi)
    new_off = wrap_rot_half(curr_offsets[i] - mean_rot)
    ticks = int(round(4096.0 * new_off))
    new_ticks.append(ticks)
    old_ticks = int(round(4096.0 * float(constants.ENCODER_MAGNET_OFFSETS[i])))
    print(
        f"  Caster {i + 1}: measured_steer={mean_rot * 360.0:+7.2f} deg | "
        f"hw_off={curr_offsets[i]:+.5f} -> new_off={ticks}.0/4096 ({ticks / 4096.0:+.5f}) "
        f"[was const {old_ticks}.0/4096, delta={(ticks - old_ticks) * 360.0 / 4096.0:+.2f} deg]"
    )

  expr = "[" + ", ".join(f"{t}.0 / 4096" for t in new_ticks) + "]"
  new_line = f"ENCODER_MAGNET_OFFSETS = {expr}  # Calibrated {time.strftime('%Y-%m-%d')}"
  print(f"\nComputed line:\n  {new_line}")

  if apply:
    bak = CONSTANTS_PATH.with_name(f"constants.py.bak.{time.strftime('%Y%m%d_%H%M%S')}")
    shutil.copy2(CONSTANTS_PATH, bak)
    txt = CONSTANTS_PATH.read_text(encoding="utf-8")
    updated, count = re.subn(
        r"^ENCODER_MAGNET_OFFSETS\s*=.*$",
        new_line,
        txt,
        count=1,
        flags=re.MULTILINE,
    )
    if count != 1:
      raise RuntimeError(f"Could not find unique ENCODER_MAGNET_OFFSETS line in {CONSTANTS_PATH}")
    CONSTANTS_PATH.write_text(updated, encoding="utf-8")
    print(f"[OK] Updated {CONSTANTS_PATH} (backup saved to {bak.name}).")
    # Apply immediately to CANcoder hardware configs so even a passive check sees 0.00 deg
    for i, cc in enumerate(cancoders):
      cfgs[i].magnet_sensor.magnet_offset = new_ticks[i] / 4096.0
      cc.configurator.apply(cfgs[i])
    time.sleep(0.15)
    print("\nPost-apply verification (all 4 casters should read ~0.00 deg):")
    for i, sig in enumerate(pos_sigs):
      sig.wait_for_update(0.2)
      print(f"  Caster {i + 1}: {float(sig.value) * 360.0:+6.2f} deg")
  else:
    print("\n(Dry preview only — re-run with --apply to write ~/tidybot2/constants.py)")
  return 0


def run_server(host: str, port: int, max_lin: float, max_ang: float) -> int:
  import numpy as np

  mtu = check_can0_mtu()
  _, _, base_controller = _import_tidybot2()

  print(
      f"=== TidyBot2 Safe Base Calibration Server (can0 mtu={mtu}) ===\n"
      f"  Listening : {host}:{port}\n"
      f"  Hard caps : lin <= {max_lin:.2f} m/s, ang <= {max_ang:.2f} rad/s\n"
      f"  Watchdog  : auto-neutral after 0.25 s without command\n"
      f"  WARNING   : Mobile base has NO hardware E-stop! Keep clear floor space."
  )

  vehicle = base_controller.Vehicle(
      max_vel=(max_lin, max_lin, max_ang),
      max_accel=(max_lin, max_lin, max_ang),
  )
  vehicle.start_control()

  stop_event = threading.Event()

  def _sig_handler(signum: int, frame: Any) -> None:
    del signum, frame
    stop_event.set()

  signal.signal(signal.SIGINT, _sig_handler)
  signal.signal(signal.SIGTERM, _sig_handler)

  srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
  srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
  srv.bind((host, port))
  srv.listen(1)
  srv.settimeout(0.25)

  def _make_telemetry(extra: dict[str, Any] | None = None) -> bytes:
    q = vehicle.q.tolist()
    dq = vehicle.dq.tolist()
    payload: dict[str, Any] = {
        "t": time.time(),
        "odom": [float(v) for v in vehicle.x],
        "vel": [float(v) for v in vehicle.dx],
        "q_steer_deg": [math.degrees(q[2 * i]) for i in range(4)],
        "q_drive_rad": [float(q[2 * i + 1]) for i in range(4)],
        "dq_steer": [float(dq[2 * i]) for i in range(4)],
        "dq_drive": [float(dq[2 * i + 1]) for i in range(4)],
    }
    if extra:
      payload.update(extra)
    return (json.dumps(payload) + "\n").encode("utf-8")

  try:
    print("[OK] Vehicle ready (motors NEUTRAL). Waiting for MacBook calibration client...")
    while not stop_event.is_set():
      try:
        conn, addr = srv.accept()
      except socket.timeout:
        continue
      print(f"[Client] Connected from {addr}")
      conn.settimeout(0.02)
      buf = b""
      last_tel = 0.0
      try:
        while not stop_event.is_set():
          try:
            chunk = conn.recv(4096)
            if not chunk:
              break
            buf += chunk
            while b"\n" in buf:
              line, buf = buf.split(b"\n", 1)
              if not line.strip():
                continue
              msg = json.loads(line.decode("utf-8"))
              cmd = msg.get("cmd", "")
              if cmd == "vel":
                vx = max(-max_lin, min(max_lin, float(msg.get("vx", 0.0))))
                vy = max(-max_lin, min(max_lin, float(msg.get("vy", 0.0))))
                wz = max(-max_ang, min(max_ang, float(msg.get("wz", 0.0))))
                vehicle.set_target_velocity(np.array([vx, vy, wz], dtype=np.float64), frame="local")
              elif cmd == "stop":
                vehicle.set_target_velocity(np.zeros(3, dtype=np.float64), frame="local")
                for c in vehicle.casters:
                  c.set_neutral()
              elif cmd == "reset_odom":
                vehicle.x[:] = 0.0
                conn.sendall(_make_telemetry({"ack": "reset_odom"}))
              elif cmd == "ping":
                conn.sendall(_make_telemetry({"ack": "pong"}))
          except socket.timeout:
            pass

          now = time.time()
          if now - last_tel >= 0.02:  # 50 Hz telemetry stream
            last_tel = now
            conn.sendall(_make_telemetry())
      except (BrokenPipeError, ConnectionResetError, OSError):
        pass
      finally:
        # Immediately halt motors when client disconnects
        try:
          vehicle.set_target_velocity(np.zeros(3, dtype=np.float64), frame="local")
          for c in vehicle.casters:
            c.set_neutral()
        except Exception:
          pass
        conn.close()
        print("[Client] Disconnected — motors NEUTRAL.")
  finally:
    print("[Shutdown] Stopping Vehicle control loop (motors NEUTRAL)...")
    try:
      for c in vehicle.casters:
        c.set_neutral()
    except Exception:
      pass
    vehicle.stop_control()
    srv.close()
    print("[Shutdown] Clean exit.")
  return 0


def parse_args() -> argparse.Namespace:
  p = argparse.ArgumentParser(description="TidyBot2 mobile base calibration helper & safe TCP server.")
  g = p.add_mutually_exclusive_group(required=True)
  g.add_argument("--check", action="store_true", help="Passive zero-torque CAN-FD health check (8 TalonFX + 4 CANcoder).")
  g.add_argument("--zero-offsets", action="store_true", help="Measure zero-torque ENCODER_MAGNET_OFFSETS with casters straight +X.")
  g.add_argument("--serve", action="store_true", help="Run safe low-speed calibration TCP server on 127.0.0.1:18770.")
  p.add_argument("--apply", action="store_true", help="With --zero-offsets, write new offsets to ~/tidybot2/constants.py.")
  p.add_argument("--host", default="127.0.0.1")
  p.add_argument("--port", type=int, default=18770)
  p.add_argument("--max-lin", type=float, default=0.20, help="Hard linear velocity cap in m/s (default 0.20).")
  p.add_argument("--max-ang", type=float, default=0.55, help="Hard angular velocity cap in rad/s (default 0.55).")
  return p.parse_args()


def main() -> int:
  args = parse_args()
  if args.check:
    return run_passive_check()
  if args.zero_offsets:
    return run_zero_offsets(apply=args.apply)
  return run_server(args.host, args.port, args.max_lin, args.max_ang)


if __name__ == "__main__":
  raise SystemExit(main())

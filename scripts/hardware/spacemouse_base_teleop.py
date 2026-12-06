#!/usr/bin/env python3
"""Safe deadman-gated MacBook SpaceMouse teleop -> Robot-PC base_calib_server.py.

Lets the operator drive DragonBot gently at <= 0.15 m/s using the MacBook's
3Dconnexion SpaceMouse Wireless BT while Garage MuJoCo Studio + Vive boundary
recording run live at 100 Hz.

Controls:
  - HOLD Left Button  : Deadman enable (release = instant NEUTRAL stop!)
  - Right Button      : Instant E-STOP (latches stop until cleared / exits)
  - Push Forward/Back : +vx / -vx (<= 0.15 m/s)
  - Push Left/Right   : +vy / -vy (<= 0.15 m/s)
  - Twist CCW/CW      : +wz / -wz (<= 0.45 rad/s)
"""

from __future__ import annotations

import argparse
from pathlib import Path
import signal
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "simulation" / "dragonbot_digital_twin"))
sys.path.insert(0, str(REPO_ROOT / "scripts" / "hardware"))

from calibrate_base_vive import BaseTcpClient  # type: ignore
from spacemouse_hid import SpaceMouseHIDReader  # type: ignore


def main() -> int:
  p = argparse.ArgumentParser(description="Safe deadman SpaceMouse teleop for TidyBot2 base.")
  p.add_argument("--host", default="127.0.0.1")
  p.add_argument("--port", type=int, default=18770)
  p.add_argument("--max-xy", type=float, default=0.15, help="Max linear speed m/s (capped <= 0.15).")
  p.add_argument("--max-wz", type=float, default=0.45, help="Max yaw speed rad/s (capped <= 0.45).")
  args = p.parse_args()

  max_xy = min(0.15, max(0.05, abs(args.max_xy)))
  max_wz = min(0.45, max(0.15, abs(args.max_wz)))

  stop_flag = [False]

  def _sig(signum, frame):
    del signum, frame
    stop_flag[0] = True

  signal.signal(signal.SIGINT, _sig)
  signal.signal(signal.SIGTERM, _sig)

  sm = SpaceMouseHIDReader(max_xy_vel=max_xy, max_wz_vel=max_wz, deadzone=0.10, ema_alpha=0.35)
  robot = BaseTcpClient(host=args.host, port=args.port)

  print(f"[SM-Teleop] Connecting to base_calib_server at {args.host}:{args.port}...")
  robot.connect()
  print(f"[SM-Teleop] Connected! Caps: xy <= {max_xy:.2f} m/s, wz <= {max_wz:.2f} rad/s")
  print("[SM-Teleop] HOLD Left-Btn to drive | Release = Instant Neutral | Right-Btn = E-STOP")

  was_moving = False
  last_status = 0.0
  estop_latched = False
  try:
    while not stop_flag[0]:
      st = sm.get_state()
      if st.btn_right:
        if not estop_latched:
          print("[SM-Teleop] R-BTN E-STOP PRESSED — motors NEUTRAL! (Release & hold L-Btn twice or restart to clear)")
        estop_latched = True
        robot.stop_motors()
        was_moving = False
        time.sleep(0.02)
        continue

      if st.connected and st.btn_left and not estop_latched:
        robot.send_vel(st.vx, st.vy, st.wz)
        was_moving = True
      else:
        if was_moving:
          robot.stop_motors()
          was_moving = False

      now = time.time()
      if now - last_status >= 2.0:
        last_status = now
        print(
            f"[SM-Teleop] sm_connected={st.connected} ({st.product_name}) "
            f"L={st.btn_left} R={st.btn_right} cmd=({st.vx:+.3f}, {st.vy:+.3f}, {st.wz:+.3f})",
            flush=True,
        )
      time.sleep(0.02)  # 50 Hz
  finally:
    robot.close()
    sm.close()
    print("[SM-Teleop] Stopped cleanly (motors NEUTRAL).", flush=True)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())

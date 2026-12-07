#!/bin/bash
# ─── DRAGONBOT MACBOOK MULTI-CAMERA RGB-D STREAM LAUNCHER ─────────────────────
# Starts the Robot-PC camera streaming server (`dragonbot_cams` tmux session)
# and establishes the local SSH tunnel (127.0.0.1:18775) so your MacBook gets:
#   - Live browser dashboard: http://127.0.0.1:18775/
#   - Python RGB-D client   : scripts/hardware/camera_client.py
#
# Runs independently of `dragonbot_hw` (safe to start/stop while YAM/base run).
#
# Usage (on MacBook, from repo root):
#   bash scripts/hardware/start_cameras_mac.sh --check     # Passive camera check
#   bash scripts/hardware/start_cameras_mac.sh             # Start server + tunnel
#   bash scripts/hardware/start_cameras_mac.sh --restart   # Restart server + tunnel
#   bash scripts/hardware/start_cameras_mac.sh --stop      # Stop server + close tunnel
# ──────────────────────────────────────────────────────────────────────────────
set -eo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ROBOT_HOST="${ROBOT_HOST:-dragonx@dragonx-MINI-S.local}"
ROBOT_REPO="${ROBOT_REPO:-/home/dragonx/tetheria/tidyverse-hand}"
CAM_PORT="${CAM_PORT:-18775}"
SESSION="dragonbot_cams"

MODE="start"
for arg in "$@"; do
  case "$arg" in
    --check|--check-only) MODE="check" ;;
    --stop)               MODE="stop" ;;
    --restart)            MODE="restart" ;;
    -h|--help)
      sed -n '2,18p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $arg" >&2
      exit 1
      ;;
  esac
done

stop_cameras() {
  echo "=== Stopping DragonBot Camera Stream Server & Tunnel ==="
  ssh -o BatchMode=yes -o ConnectTimeout=5 "$ROBOT_HOST" \
    "if tmux has-session -t '$SESSION' 2>/dev/null; then
       tmux send-keys -t '$SESSION' C-c
       sleep 1
       tmux kill-session -t '$SESSION' 2>/dev/null || true
       echo '[OK] Stopped Robot-PC tmux session $SESSION'
     else
       echo '[INFO] Robot-PC tmux session $SESSION was not running'
     fi"
  pkill -f "ssh .* -L ${CAM_PORT}:127.0.0.1:${CAM_PORT}" 2>/dev/null || true
  echo "[OK] Closed local SSH tunnel on port $CAM_PORT"
}

if [ "$MODE" = "stop" ]; then
  stop_cameras
  exit 0
fi

echo "=== [1/4] Checking SSH connection to $ROBOT_HOST ==="
ssh -o BatchMode=yes -o ConnectTimeout=5 "$ROBOT_HOST" "hostname && uptime"

if [ "$MODE" = "check" ]; then
  echo "=== Running Passive Camera Registry Preflight ==="
  ssh -o BatchMode=yes "$ROBOT_HOST" "bash '$ROBOT_REPO/scripts/hardware/05_cameras.sh' --check"
  exit 0
fi

if [ "$MODE" = "restart" ]; then
  stop_cameras
fi

echo "=== [2/4] Starting Robot-PC Camera Server (tmux '$SESSION', port $CAM_PORT) ==="
ssh -o BatchMode=yes "$ROBOT_HOST" \
  "if tmux has-session -t '$SESSION' 2>/dev/null; then
     echo '[INFO] tmux session $SESSION already running (use --restart to reload).'
   else
     tmux new-session -d -s '$SESSION' -n cams \"CAM_PORT='$CAM_PORT' bash '$ROBOT_REPO/scripts/hardware/05_cameras.sh'\"
     echo '[OK] Started Robot-PC camera server in tmux session $SESSION'
   fi"

echo "=== [3/4] Ensuring SSH Tunnel 127.0.0.1:$CAM_PORT -> $ROBOT_HOST:$CAM_PORT ==="
if ! pgrep -f "ssh .* -L ${CAM_PORT}:127.0.0.1:${CAM_PORT}" >/dev/null 2>&1; then
  ssh -f -N -o BatchMode=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 \
    -o IPQoS=none -c aes128-gcm@openssh.com \
    -L "${CAM_PORT}:127.0.0.1:${CAM_PORT}" "$ROBOT_HOST"
  echo "[OK] SSH tunnel established on 127.0.0.1:$CAM_PORT (aes128-gcm, IPQoS=none)"
else
  echo "[OK] SSH tunnel already running on 127.0.0.1:$CAM_PORT"
fi

echo "=== [4/4] Waiting for Cameras to Come Online ==="
for i in $(seq 1 20); do
  if curl -fsS "http://127.0.0.1:${CAM_PORT}/api/health" >/tmp/dragonbot_cam_health.json 2>/dev/null; then
    if grep -q '"ok": true' /tmp/dragonbot_cam_health.json 2>/dev/null; then
      break
    fi
  fi
  sleep 0.5
done

echo ""
echo "=== DragonBot V0.2 Multi-Camera RGB-D Stream Ready ==="
echo "  Live Web Viewer : http://127.0.0.1:${CAM_PORT}/"
echo "  Cameras JSON    : http://127.0.0.1:${CAM_PORT}/api/cameras"
echo "  List Cameras    : /opt/homebrew/bin/python3.12 scripts/hardware/camera_client.py --list"
echo "  OpenCV Viewer   : /opt/homebrew/bin/python3.12 scripts/hardware/camera_client.py --view"
echo "  RGB-D Snapshot  : /opt/homebrew/bin/python3.12 scripts/hardware/camera_client.py --snapshot logs/cam_snap"
echo "  Stop Cameras    : bash scripts/hardware/start_cameras_mac.sh --stop"

#!/bin/bash
# ─── DRAGONBOT MACBOOK ONE-CLICK START / CHECK / STOP ─────────────────────────
# Runs from your MacBook to orchestrate the Robot PC + SSH tunnel + MuJoCo Studio
# Digital Twin in the exact safe bring-up order.
#
# Usage (on MacBook, from repo root):
#   bash scripts/hardware/start_dragonbot_mac.sh --check-only   # Passive preflight check
#   bash scripts/hardware/start_dragonbot_mac.sh                # Arm + Hand + Studio (Base OFF)
#   bash scripts/hardware/start_dragonbot_mac.sh --with-base    # Full stack incl. Mobile Base
#   bash scripts/hardware/start_dragonbot_mac.sh --stop         # Drop-proof park + full stop
#
# Environment overrides:
#   ROBOT_HOST=dragonx@dragonx-MINI-S.local
#   ROBOT_REPO=/home/dragonx/tetheria/tidyverse-hand
#   MAX_JOINT_VEL=0.25
#   STUDIO_PYTHON=/path/to/venv/bin/python
# ──────────────────────────────────────────────────────────────────────────────
set -eo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ROBOT_HOST="${ROBOT_HOST:-dragonx@dragonx-MINI-S.local}"
ROBOT_REPO="${ROBOT_REPO:-/home/dragonx/tetheria/tidyverse-hand}"
TUNNEL_PORT="${TUNNEL_PORT:-18765}"
MAX_JOINT_VEL="${MAX_JOINT_VEL:-0.25}"
MAX_HAND_CURRENT_MA="${MAX_HAND_CURRENT_MA:-2300.0}"

# Default to the verified MuJoCo Studio Python venv if STUDIO_PYTHON is not set
DEFAULT_STUDIO_PY="/Users/xiaolongli/.gemini/antigravity/brain/1826a0f9-9ae1-419c-97ff-46c0888497cb/scratch/.venv/bin/python"
STUDIO_PYTHON="${STUDIO_PYTHON:-$DEFAULT_STUDIO_PY}"
STUDIOD_SCRIPT="${STUDIOD_SCRIPT:-$HOME/.gemini/config/plugins/robotics/skills/mujoco-studio-sidecar/scripts/studiod.py}"

MODE="start"
WITH_BASE_FLAG=""
for arg in "$@"; do
  case "$arg" in
    --with-base)  WITH_BASE_FLAG="--with-base" ;;
    --check-only) MODE="check" ;;
    --stop)       MODE="stop" ;;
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

if [ "$MODE" = "stop" ]; then
  echo "=== Safe Dragonbot Shutdown ==="
  echo "[1/2] Parking YAM arm & stopping Robot-PC stack on $ROBOT_HOST..."
  ssh -o BatchMode=yes "$ROBOT_HOST" "bash '$ROBOT_REPO/scripts/hardware/stop_all.sh'"
  echo "[2/2] Closing local SSH tunnel on port $TUNNEL_PORT..."
  pkill -f "ssh .* -L ${TUNNEL_PORT}:127.0.0.1:${TUNNEL_PORT}" 2>/dev/null || true
  echo "[OK] Shutdown complete. You can now safely power off the robot."
  exit 0
fi

echo "=== [1/4] Checking SSH connection to $ROBOT_HOST ==="
ssh -o BatchMode=yes -o ConnectTimeout=5 "$ROBOT_HOST" "hostname && uptime"

if [ "$MODE" = "check" ]; then
  echo "=== Running Passive Read-Only Hardware Preflight ==="
  ssh -o BatchMode=yes "$ROBOT_HOST" "bash '$ROBOT_REPO/scripts/hardware/launch_all.sh' --check-only"
  exit 0
fi

echo "=== [2/4] Starting Robot-PC Stack (MAX_JOINT_VEL=$MAX_JOINT_VEL $WITH_BASE_FLAG) ==="
ssh -o BatchMode=yes "$ROBOT_HOST" \
  "if tmux has-session -t dragonbot_hw 2>/dev/null; then
     echo '[INFO] dragonbot_hw tmux session already running (leaving untouched).'
   else
     MAX_JOINT_VEL='$MAX_JOINT_VEL' MAX_HAND_CURRENT_MA='$MAX_HAND_CURRENT_MA' bash '$ROBOT_REPO/scripts/hardware/launch_all.sh' --no-attach $WITH_BASE_FLAG
   fi"

echo "=== [3/4] Ensuring SSH Tunnel 127.0.0.1:$TUNNEL_PORT -> $ROBOT_HOST:$TUNNEL_PORT ==="
if ! pgrep -f "ssh .* -L ${TUNNEL_PORT}:127.0.0.1:${TUNNEL_PORT}" >/dev/null 2>&1; then
  ssh -f -N -o BatchMode=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 \
    -L "${TUNNEL_PORT}:127.0.0.1:${TUNNEL_PORT}" "$ROBOT_HOST"
  echo "[OK] SSH tunnel established on 127.0.0.1:$TUNNEL_PORT"
else
  echo "[OK] SSH tunnel already running on 127.0.0.1:$TUNNEL_PORT"
fi

echo "=== [4/4] Launching MacBook MuJoCo Studio Digital Twin ==="
if [ -x "$STUDIO_PYTHON" ] && [ -f "$STUDIOD_SCRIPT" ]; then
  echo "  Workspace: $REPO_ROOT/simulation/dragonbot_digital_twin"
  echo "  Web UI   : http://127.0.0.1:8080"
  echo "  Tip      : Click 'Sync Twin <- Real' before 'ARM REAL ROBOT'."
  exec "$STUDIO_PYTHON" "$STUDIOD_SCRIPT" --workspace_dir="$REPO_ROOT/simulation/dragonbot_digital_twin"
else
  echo "Studio venv/studiod not found at default path."
  echo "Set STUDIO_PYTHON and STUDIOD_SCRIPT, or run MuJoCo Studio against:"
  echo "  $REPO_ROOT/simulation/dragonbot_digital_twin"
fi

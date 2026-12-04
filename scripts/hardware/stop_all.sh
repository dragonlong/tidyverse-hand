#!/bin/bash
# ─── DROP-PROOF DRAGONBOT SHUTDOWN (ROBOT PC) ─────────────────────────────────
# Stops Robot-PC drivers in the exact safe order:
#   1. Mobile base (immediate NeutralOut)
#   2. MacBook TCP bridge (disarms & sends YAM hold)
#   3. Aero Hand driver
#   4. YAM safe controller (sends SIGINT and WAITS for smooth cosine park -> [0..0])
# ──────────────────────────────────────────────────────────────────────────────
set -eo pipefail

SESSION="dragonbot_hw"

if ! tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "Session '$SESSION' is not running."
  exit 0
fi

echo "[1/4] Stopping TidyBot2 mobile base (if running)..."
if tmux list-windows -t "$SESSION" -F '#{window_name}' | grep -qx 'base'; then
  tmux send-keys -t "$SESSION:base" C-c
  sleep 1.0
fi

echo "[2/4] Stopping MacBook bridge & Aero Hand..."
tmux send-keys -t "$SESSION:hw.2" C-c 2>/dev/null || true
tmux send-keys -t "$SESSION:hw.1" C-c 2>/dev/null || true
sleep 1.0

echo "[3/4] Sending SIGINT to YAM arm driver (waiting for drop-proof park to [0..0])..."
tmux send-keys -t "$SESSION:hw.0" C-c 2>/dev/null || true

# Wait up to 12 seconds for yam_safe_controller to finish smooth parking and exit
for _ in $(seq 1 24); do
  if ! pgrep -f "yam_safe_controller" >/dev/null 2>&1; then
    break
  fi
  sleep 0.5
done

if pgrep -f "yam_safe_controller" >/dev/null 2>&1; then
  echo "WARNING: yam_safe_controller is still parking/running — leaving tmux open."
  echo "  Inspect with: tmux attach -t $SESSION"
  exit 1
fi

echo "[4/4] Closing tmux session '$SESSION'..."
tmux kill-session -t "$SESSION" 2>/dev/null || true
echo "[OK] Dragonbot safely parked and shut down."

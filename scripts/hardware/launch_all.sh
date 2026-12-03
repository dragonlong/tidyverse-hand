#!/bin/bash
# ─── HARDWARE CONTROL NODES — ROBOT PC ────────────────────────────────────────
# Starts YAM safe arm driver, Aero Hand driver, and MacBook Digital-Twin bridge
# in a single tmux session (3 panes).
#
# Usage:
#   export RIGHT_PORT=/dev/serial/by-id/usb-FTDI_...
#   bash scripts/hardware/launch_all.sh
#
# Stop cleanly (triggers smooth YAM park before exit):
#   Send Ctrl-C to pane 0 first, or wait for park before killing tmux!
# ──────────────────────────────────────────────────────────────────────────────
set -euo pipefail

HW="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SESSION="dragonbot_hw"
RIGHT_PORT="${RIGHT_PORT:-/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_10:20:BA:05:57:6C-if00}"

if [ ! -e "$RIGHT_PORT" ]; then
    echo "ERROR: Aero Hand serial port not found: $RIGHT_PORT"
    echo "  Available serial devices:"
    ls -la /dev/serial/by-id/ || true
    exit 1
fi

tmux kill-session -t "$SESSION" 2>/dev/null || true
tmux new-session -d -s "$SESSION" -n hw

tmux split-window -h -t "$SESSION:hw"
tmux split-window -v -t "$SESSION:hw.1"

tmux send-keys -t "$SESSION:hw.0" "bash '$HW/01_yam_arm.sh'"     C-m
tmux send-keys -t "$SESSION:hw.1" "RIGHT_PORT='$RIGHT_PORT' bash '$HW/02_aero_hand.sh'" C-m
tmux send-keys -t "$SESSION:hw.2" "bash '$HW/03_mac_bridge.sh'"  C-m

tmux select-pane -t "$SESSION:hw.0"
tmux attach-session -t "$SESSION"

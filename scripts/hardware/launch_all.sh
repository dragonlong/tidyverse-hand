#!/bin/bash
# ─── DRAGONBOT ROBOT-PC ONE-CLICK LAUNCHER & PREFLIGHT CHECK ──────────────────
# Starts YAM safe arm driver, Aero Hand driver, MacBook Digital-Twin bridge,
# and (optionally) the TidyBot2 mobile base driver in tmux session `dragonbot_hw`.
#
# Usage (on Robot PC):
#   bash scripts/hardware/launch_all.sh                 # Arm + Hand + Bridge (base OFF)
#   bash scripts/hardware/launch_all.sh --with-base     # Arm + Hand + Bridge + Base
#   bash scripts/hardware/launch_all.sh --check-only    # 100% passive read-only check
#
# Safe Shutdown:
#   bash scripts/hardware/stop_all.sh
# ──────────────────────────────────────────────────────────────────────────────
set -eo pipefail

HW="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$HW/../.." && pwd)"
SESSION="dragonbot_hw"
RIGHT_PORT="${RIGHT_PORT:-/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_10:20:BA:05:57:6C-if00}"
WITH_BASE=false
CHECK_ONLY=false
ATTACH=true

for arg in "$@"; do
  case "$arg" in
    --with-base)  WITH_BASE=true ;;
    --check-only) CHECK_ONLY=true ;;
    --no-attach)  ATTACH=false ;;
    -h|--help)
      sed -n '2,13p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $arg" >&2
      exit 1
      ;;
  esac
done

echo "=== [1/3] Hardware Bus Preflight Check ==="
bash "$HW/setup_can_by_serial.sh" --inspect

if ! ip link show can_yam >/dev/null 2>&1; then
  echo "ERROR: can_yam interface not found! Run: sudo bash $HW/setup_can_by_serial.sh"
  exit 1
fi

if [ ! -e "$RIGHT_PORT" ]; then
  echo "ERROR: Aero Hand serial port not found: $RIGHT_PORT"
  ls -la /dev/serial/by-id/ 2>/dev/null || true
  exit 1
fi
echo "[OK] Aero Hand serial: $RIGHT_PORT"

CAN0_MTU="$(cat /sys/class/net/can0/mtu 2>/dev/null || echo 0)"
if [ "$WITH_BASE" = true ] || [ "$CHECK_ONLY" = true ]; then
  if [ "$CAN0_MTU" -lt 72 ]; then
    echo "WARNING: can0 mtu=$CAN0_MTU (< 72). Phoenix 6 requires CAN-FD!"
    echo "  Fix: sudo ip link set can0 down && sudo ip link set can0 type can bitrate 1000000 dbitrate 2000000 fd on && sudo ip link set can0 up"
    if [ "$WITH_BASE" = true ]; then
      exit 1
    fi
  else
    echo "[OK] TidyBot2 base CAN-FD: can0 mtu=$CAN0_MTU"
  fi
fi

if [ "$CHECK_ONLY" = true ]; then
  echo ""
  echo "=== [2/3] Passive Read-Only YAM Encoder Check (Zero Torque) ==="
  (
    export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v -E 'miniforge3|anaconda|miniconda' | tr '\n' ':' | sed 's/:$//')
    unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_EXE CONDA_PYTHON_EXE CONDA_SHLVL 2>/dev/null || true
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-15}"
    source /opt/ros/humble/setup.bash
    if pgrep -f "yam_safe_controller" >/dev/null 2>&1; then
      echo "[INFO] yam_safe_controller already running — reading /yam/joint_states passively (no CAN contention):"
      timeout 3 ros2 topic echo /yam/joint_states --once || true
    else
      python3 "$REPO_ROOT/ros2/src/robot_arms/robot_arms/yam_safe_controller.py" --read-only
    fi
  )

  if [ "$CAN0_MTU" -ge 72 ] && [ -x "$HOME/miniforge3/envs/tidybot2/bin/python" ]; then
    echo ""
    echo "=== [3/3] Passive Read-Only TidyBot2 Phoenix 6 Check (Zero Torque) ==="
    if pgrep -f "gamepad_teleop_spacemouse.py" >/dev/null 2>&1; then
      echo "[OK] TidyBot2 base driver (gamepad_teleop_spacemouse.py) is already active on can0 (skipping duplicate Phoenix 6 handle)."
    else
      CTR_TARGET=Hardware "$HOME/miniforge3/envs/tidybot2/bin/python" -c "
import time
from phoenix6 import hardware
fx = [hardware.TalonFX(i) for i in range(1, 9)]
cc = [hardware.CANcoder(i) for i in range(1, 5)]
for _ in range(30):
    if fx[0].get_supply_voltage().refresh().value > 5.0:
        break
    time.sleep(0.15)
for i, m in enumerate(fx, 1):
    v = m.get_supply_voltage().refresh()
    t = m.get_device_temp().refresh()
    print(f'  FX{i}: V={v.value:5.2f}V  T={t.value:4.1f}C  status={v.status.name}')
for i, c in enumerate(cc, 1):
    s = c.get_absolute_position().refresh()
    print(f'  CC{i}: pos={s.value:+.4f} rot  status={s.status.name}')
"
    fi
  fi
  echo ""
  echo "=== Preflight Check Complete ==="
  exit 0
fi

# Never kill an already-running session blindly (YAM arm could be elevated!)
if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "ERROR: tmux session '$SESSION' is already running!"
  echo "  Inspect it: tmux attach -t $SESSION"
  echo "  Safe stop : bash $HW/stop_all.sh"
  exit 1
fi

echo "=== [2/3] Starting Robot-PC Drivers in tmux session '$SESSION' ==="
tmux new-session -d -s "$SESSION" -n hw
tmux split-window -h -t "$SESSION:hw"
tmux split-window -v -t "$SESSION:hw.1"

tmux send-keys -t "$SESSION:hw.0" "MAX_JOINT_VEL='${MAX_JOINT_VEL:-0.25}' bash '$HW/01_yam_arm.sh'" C-m
tmux send-keys -t "$SESSION:hw.1" "RIGHT_PORT='$RIGHT_PORT' bash '$HW/02_aero_hand.sh'" C-m
tmux send-keys -t "$SESSION:hw.2" "MAX_HAND_CURRENT_MA='${MAX_HAND_CURRENT_MA:-2300.0}' bash '$HW/03_mac_bridge.sh'" C-m

if [ "$WITH_BASE" = true ]; then
  tmux new-window -t "$SESSION" -n base
  tmux send-keys -t "$SESSION:base" "bash '$HW/04_mobile_base.sh'" C-m
  echo "[OK] Launched window '$SESSION:base' (TidyBot2 mobile base driver)"
else
  echo "[INFO] Mobile base driver NOT started (pass --with-base when floor is clear)."
fi

tmux select-window -t "$SESSION:hw"
tmux select-pane -t "$SESSION:hw.0"
echo "=== [3/3] Dragonbot Robot-PC Stack Ready ==="
echo "  Attach: tmux attach -t $SESSION"
echo "  Stop  : bash $HW/stop_all.sh"

if [ "$ATTACH" = true ] && [ -t 1 ]; then
  exec tmux attach-session -t "$SESSION"
fi

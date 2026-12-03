#!/bin/bash
# ─── AERO HAND HARDWARE DRIVER ────────────────────────────────────────────────
# /right/joint_control (16-DOF rad) -> Aero Hand (Serial UART @ 921600 baud)
# Publishes /right/actuator_states (100 Hz: actuations, speeds, currents, temps)
#
# Set RIGHT_PORT before running:
#   export RIGHT_PORT=/dev/serial/by-id/usb-FTDI_...
#   Find it with: ls /dev/serial/by-id/ | grep -i FTDI
# ──────────────────────────────────────────────────────────────────────────────
set -euo pipefail

export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v -E 'miniforge3|anaconda|miniconda' | tr '\n' ':' | sed 's/:$//')
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_EXE CONDA_PYTHON_EXE CONDA_SHLVL 2>/dev/null || true

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ROS_WS="${ROS_WS:-$REPO_ROOT/ros2}"
RIGHT_PORT="${RIGHT_PORT:-/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_10:20:BA:05:57:6C-if00}"
BAUD="${BAUD:-921600}"
FEEDBACK_HZ="${FEEDBACK_HZ:-50.0}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-15}"

source /opt/ros/humble/setup.bash
source "$ROS_WS/install/setup.bash"
[ "${USE_CYCLONEDDS:-0}" = "1" ] && [ -f "$HOME/tetheria/commands/ros2_dds_env.sh" ] && source "$HOME/tetheria/commands/ros2_dds_env.sh"

echo "Starting aero_hand_node on port: $RIGHT_PORT"
exec ros2 run aero_hand_open aero_hand_node \
  --ros-args \
  -p right_port:="$RIGHT_PORT" \
  -p baudrate:="$BAUD" \
  -p feedback_frequency:="$FEEDBACK_HZ" \
  -p control_space:=joint

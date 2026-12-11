#!/bin/bash
# ─── TIDYBOT2 HOLONOMIC MOBILE BASE DRIVER ────────────────────────────────────
# Runs ~/tidybot2/gamepad_teleop_spacemouse.py in the Mamba 'tidybot2' env on
# ROS_DOMAIN_ID=15, subscribing to /spacemouse/cmd_vel from dragonbot_mac_bridge.
#
# Requires can0 (CTR CANivore DragonDrive) UP in CAN-FD mode (mtu 72):
#   sudo bash scripts/hardware/setup_can_by_serial.sh
# ──────────────────────────────────────────────────────────────────────────────
set -eo pipefail

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-15}"
export CTR_TARGET="${CTR_TARGET:-Hardware}"

MTU="$(cat /sys/class/net/can0/mtu 2>/dev/null || echo 0)"
if [ "$MTU" -lt 72 ]; then
  echo "WARNING: can0 mtu=$MTU (< 72). Phoenix 6 requires CAN-FD (fd on, dbitrate 2000000)."
  echo "Run: sudo ip link set can0 down && sudo ip link set can0 type can bitrate 1000000 dbitrate 2000000 fd on && sudo ip link set can0 up"
  exit 1
fi

source /opt/ros/humble/setup.bash
source "$HOME/miniforge3/etc/profile.d/conda.sh"
conda activate tidybot2

cd "$HOME/tidybot2"
echo "Starting TidyBot2 base driver (ROS_DOMAIN_ID=$ROS_DOMAIN_ID, can0 CAN-FD mtu=$MTU)..."
exec python gamepad_teleop_spacemouse.py

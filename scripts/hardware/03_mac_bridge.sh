#!/bin/bash
# ─── MACBOOK DIGITAL-TWIN TCP <-> ROS2 BRIDGE ─────────────────────────────────
# Runs on Robot PC (127.0.0.1:18765) and bridges ROS2 topics to your MacBook
# MuJoCo Studio Digital Twin over a single SSH tunnel:
#
#   On MacBook: ssh -N -L 18765:127.0.0.1:18765 <robot-pc>
# ──────────────────────────────────────────────────────────────────────────────
set -eo pipefail

export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v -E 'miniforge3|anaconda|miniconda' | tr '\n' ':' | sed 's/:$//')
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_EXE CONDA_PYTHON_EXE CONDA_SHLVL 2>/dev/null || true

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ROS_WS="${ROS_WS:-$REPO_ROOT/ros2}"
BRIDGE_PORT="${BRIDGE_PORT:-18765}"
MAX_HAND_CURRENT_MA="${MAX_HAND_CURRENT_MA:-1500.0}"
MAX_HAND_TEMP_C="${MAX_HAND_TEMP_C:-48.0}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-15}"

source /opt/ros/humble/setup.bash
source "$ROS_WS/install/setup.bash"
[ "${USE_CYCLONEDDS:-0}" = "1" ] && [ -f "$HOME/tetheria/commands/ros2_dds_env.sh" ] && source "$HOME/tetheria/commands/ros2_dds_env.sh"

echo "Starting dragonbot_mac_bridge on tcp://127.0.0.1:$BRIDGE_PORT (max_hand_current_ma=$MAX_HAND_CURRENT_MA, max_hand_temp_c=$MAX_HAND_TEMP_C)"
exec ros2 run dragonbot_teleop dragonbot_mac_bridge \
  --ros-args \
  -p host:=127.0.0.1 \
  -p port:="$BRIDGE_PORT" \
  -p max_hand_current_ma:="$MAX_HAND_CURRENT_MA" \
  -p max_hand_temp_c:="$MAX_HAND_TEMP_C"

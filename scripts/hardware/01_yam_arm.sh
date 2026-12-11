#!/bin/bash
# ─── YAM ARM SAFE HARDWARE DRIVER ─────────────────────────────────────────────
# Replaces legacy yam_gello_controller.py with drop-proof yam_safe_controller:
#   - Zero jump on startup (holds actual measured pose)
#   - Speed-limited (default <= 0.40 rad/s) + joint range limits
#   - Subscribes: /yam/joint_cmd, /yam/mode_cmd
#   - Publishes : /yam/joint_states (50 Hz)
#   - Smooth cosine park to [0..0] on Ctrl-C / SIGTERM before releasing torque
#
# Optional env vars:
#   CAN_NUM=0             (default 0 -> can0)
#   MAX_JOINT_VEL=0.40    (rad/s, cap 0.75)
#   SIM_MODE=false        (set true to dry-run without CAN hardware)
#   ROBOT_XML=...         (default simulation/dragonbot/dragonbot_v03.xml)
#   FLOOR_CLEARANCE_M=... (default 0.008 m = 8 mm floor-pickup margin; >= 0.005 m)
# ──────────────────────────────────────────────────────────────────────────────
set -eo pipefail

# Drop conda env if active — use system Python for ROS 2
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v -E 'miniforge3|anaconda|miniconda' | tr '\n' ':' | sed 's/:$//')
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_EXE CONDA_PYTHON_EXE CONDA_SHLVL 2>/dev/null || true

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ROS_WS="${ROS_WS:-$REPO_ROOT/ros2}"
YAM_CAN_SERIAL="${YAM_CAN_SERIAL:-004E003C594E501820313332}"
MAX_JOINT_VEL="${MAX_JOINT_VEL:-0.35}"
SIM_MODE="${SIM_MODE:-false}"
ROBOT_XML="${ROBOT_XML:-$REPO_ROOT/simulation/dragonbot/dragonbot_v03.xml}"
FLOOR_CLEARANCE_M="${FLOOR_CLEARANCE_M:-0.018}"
FINGER_FLOOR_CLEARANCE_M="${FINGER_FLOOR_CLEARANCE_M:--0.005}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-15}"

source /opt/ros/humble/setup.bash
source "$ROS_WS/install/setup.bash"
[ "${USE_CYCLONEDDS:-0}" = "1" ] && [ -f "$HOME/tetheria/commands/ros2_dds_env.sh" ] && source "$HOME/tetheria/commands/ros2_dds_env.sh"

echo "Starting yam_safe_controller (serial=$YAM_CAN_SERIAL, max_joint_vel=$MAX_JOINT_VEL rad/s, sim_mode=$SIM_MODE, robot_xml=$ROBOT_XML, rigid_floor=$FLOOR_CLEARANCE_M, finger_floor=$FINGER_FLOOR_CLEARANCE_M)"
exec ros2 run robot_arms yam_safe_controller \
  --ros-args \
  -p can_serial:="$YAM_CAN_SERIAL" \
  -p max_joint_vel:="$MAX_JOINT_VEL" \
  -p sim_mode:="$SIM_MODE" \
  -p robot_xml:="$ROBOT_XML" \
  -p floor_clearance_m:="$FLOOR_CLEARANCE_M" \
  -p finger_floor_clearance_m:="$FINGER_FLOOR_CLEARANCE_M"

#!/bin/bash
# ─── DRAGONBOT ROBOT-PC MULTI-CAMERA RGB-D STREAMING SERVER ───────────────────
# Starts `camera_stream_server.py` using Robot-PC System Python (/usr/bin/python3,
# conda stripped) on 127.0.0.1:18775 so the MacBook accesses live video + lossless
# aligned RGB-D observations securely over a single SSH tunnel:
#
#   ssh -L 18775:127.0.0.1:18775 dragonx@dragonx-MINI-S.local
#
# Usage (on Robot PC):
#   bash scripts/hardware/05_cameras.sh           # Run server in foreground
#   bash scripts/hardware/05_cameras.sh --check   # Passive camera preflight
# ──────────────────────────────────────────────────────────────────────────────
set -eo pipefail

HW="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$HW/../.." && pwd)"
CAM_PORT="${CAM_PORT:-18775}"

# Strip conda/miniforge so system OpenCV + librealsense2/pyrealsense2 are used cleanly
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v -E 'miniforge3|anaconda|miniconda' | tr '\n' ':' | sed 's/:$//')
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_EXE CONDA_PYTHON_EXE CONDA_SHLVL 2>/dev/null || true

exec /usr/bin/python3 "$HW/camera_stream_server.py" --port "$CAM_PORT" "$@"

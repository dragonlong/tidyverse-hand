#!/bin/bash
# ─── DETERMINISTIC SERIAL-LOCKED CAN BRING-UP (DRAGONBOT) ─────────────────────
# Maps each CAN interface strictly by USB Vendor + Serial Number (NEVER flaky
# USB hub port numbers like 3-4.1 vs 3-3), so commands can NEVER go to the
# wrong bus:
#
#   TidyBot2 Base (CTR CANivore DragonDrive, 29ca:4481):
#     Serial: A-F831FBCC50374E5320202047132E10FF-DragonDrive  -> can0 (1 Mbps)
#
#   I2RT YAM 6-DOF Arm (canable2 gs_usb, 1d50:606f):
#     Serial: 004E003C594E501820313332                        -> can_yam (1 Mbps)
#
# Usage on Robot PC:
#   sudo bash scripts/hardware/setup_can_by_serial.sh          # bring up & name
#   bash scripts/hardware/setup_can_by_serial.sh --inspect     # read-only check
# ──────────────────────────────────────────────────────────────────────────────
set -euo pipefail

BASE_SERIAL="A-F831FBCC50374E5320202047132E10FF-DragonDrive"
YAM_SERIAL="004E003C594E501820313332"
INSPECT_ONLY=false
if [ "${1:-}" = "--inspect" ]; then
  INSPECT_ONLY=true
fi

find_iface_by_serial() {
  local target_serial="$1"
  for c in /sys/class/net/can*; do
    [ -e "$c" ] || continue
    local dev
    dev="$(readlink -f "$c/device/..")"
    local ser
    ser="$(cat "$dev/serial" 2>/dev/null || true)"
    if [ "$ser" = "$target_serial" ]; then
      basename "$c"
      return 0
    fi
  done
  return 1
}

BASE_CUR="$(find_iface_by_serial "$BASE_SERIAL" || true)"
YAM_CUR="$(find_iface_by_serial "$YAM_SERIAL" || true)"

echo "=== Detected CAN Adapters (by USB Serial) ==="
echo "  TidyBot2 Base (CANivore) : ${BASE_CUR:-NOT FOUND}  (serial=$BASE_SERIAL)"
echo "  I2RT YAM Arm  (canable2) : ${YAM_CUR:-NOT FOUND}  (serial=$YAM_SERIAL)"

if [ "$INSPECT_ONLY" = true ]; then
  ip -br link show type can || true
  exit 0
fi

if [ "$(id -u)" -ne 0 ]; then
  echo "ERROR: Run with sudo to rename/activate CAN interfaces (or pass --inspect)."
  exit 1
fi

# Safely move any conflicting name out of the way before renaming
if [ -n "$YAM_CUR" ] && [ "$YAM_CUR" = "can0" ]; then
  ip link set can0 down
  ip link set can0 name can_yam_tmp
  YAM_CUR="can_yam_tmp"
fi

if [ -n "$BASE_CUR" ]; then
  ip link set "$BASE_CUR" down || true
  if [ "$BASE_CUR" != "can0" ]; then
    ip link set "$BASE_CUR" name can0
  fi
  # CTR CANivore Phoenix 6 uses CAN-FD (mtu 72, 1 Mbps nominal / 2 Mbps data)
  ip link set can0 type can bitrate 1000000 dbitrate 2000000 fd on
  ip link set can0 up
  echo "[OK] TidyBot2 Base (CANivore) -> can0 UP @ CAN-FD 1M/2M"
fi

if [ -n "$YAM_CUR" ]; then
  ip link set "$YAM_CUR" down || true
  if [ "$YAM_CUR" != "can_yam" ]; then
    ip link set "$YAM_CUR" name can_yam
  fi
  ip link set can_yam type can bitrate 1000000
  ip link set can_yam up
  echo "[OK] I2RT YAM Arm  (canable2) -> can_yam UP @ 1 Mbps"
fi

echo "=== Active CAN Interfaces ==="
ip -br link show type can

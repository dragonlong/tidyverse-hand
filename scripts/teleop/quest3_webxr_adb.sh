#!/usr/bin/env bash
# ─── QUEST 3 WEBXR MULTIMODAL LAUNCHER (LEFT CONTROLLER + RIGHT HAND + HAPTICS) ─
# Sets up USB ADB reverse tunnel (http://localhost:8766 -> MacBook :8766),
# applies headless wake + Boundary pause, and opens the WebXR Multimodal Teleop
# page directly inside Meta Quest Browser with zero SSL cert warnings.
#
# Usage:
#   bash scripts/teleop/quest3_webxr_adb.sh --start     # Setup tunnel + open Quest Browser
#   bash scripts/teleop/quest3_webxr_adb.sh --status    # Check Quest 3 + reverse tunnel
#   bash scripts/teleop/quest3_webxr_adb.sh --stop      # Restore normal wear/sleep + Guardian
# ──────────────────────────────────────────────────────────────────────────────
set -eo pipefail

ACTION="start"
PORT="8766"
SERIAL=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --start|start)   ACTION="start"; shift ;;
    --status|status) ACTION="status"; shift ;;
    --stop|stop)     ACTION="stop"; shift ;;
    --port)          PORT="${2:?missing --port}"; shift 2 ;;
    --serial)        SERIAL="${2:?missing --serial}"; shift 2 ;;
    *)               echo "[ERROR] Unknown arg: $1" >&2; exit 2 ;;
  esac
done

ADB_BIN="$(command -v adb || echo /opt/homebrew/bin/adb)"
if [[ ! -x "$ADB_BIN" ]]; then
  echo "[ERROR] adb not found. Install via: brew install android-platform-tools" >&2
  exit 1
fi

adb_cmd() {
  if [[ -n "$SERIAL" ]]; then
    "$ADB_BIN" -s "$SERIAL" "$@"
  else
    "$ADB_BIN" "$@"
  fi
}

case "$ACTION" in
  status)
    "$ADB_BIN" devices -l
    echo "=== ADB REVERSE TUNNELS ==="
    adb_cmd reverse --list || true
    echo "=== QUEST POWER ==="
    adb_cmd shell dumpsys power | grep -m1 "mWakefulness=" | tr -d '\r' || true
    ;;

  start)
    echo "[ADB] Checking Quest 3 connection..."
    "$ADB_BIN" devices -l | grep -q "device " || { echo "[ERROR] No authorized Quest 3 found over USB." >&2; exit 1; }
    echo "[ADB] Setting prox_close + guardian_pause=1 + stayon..."
    adb_cmd shell am broadcast -a com.oculus.vrpowermanager.prox_close >/dev/null
    adb_cmd shell setprop debug.oculus.guardian_pause 1 >/dev/null 2>&1 || true
    adb_cmd shell svc power stayon true >/dev/null 2>&1 || true
    adb_cmd shell settings put system screen_off_timeout 2147483647 >/dev/null 2>&1 || true
    adb_cmd shell input keyevent KEYCODE_WAKEUP >/dev/null 2>&1 || true

    echo "[ADB] Stopping stale XR apps / browser tabs so v2 WebXR owns XR cleanly..."
    adb_cmd shell am force-stop com.wengmister.handtrackingstreamer >/dev/null 2>&1 || true
    adb_cmd shell am force-stop com.oculus.browser >/dev/null 2>&1 || true
    sleep 1

    echo "[ADB] Creating USB reverse tunnel localhost:${PORT} -> MacBook:${PORT}..."
    adb_cmd reverse "tcp:${PORT}" "tcp:${PORT}"

    CACHE_BUST="$(date +%s)"
    echo "[ADB] Opening http://localhost:${PORT}/?v=${CACHE_BUST} in Meta Quest Browser..."
    adb_cmd shell am start -a android.intent.action.VIEW -d "http://localhost:${PORT}/?v=${CACHE_BUST}" com.oculus.browser >/dev/null
    echo ""
    echo "[READY] Meta Quest Browser opened to http://localhost:${PORT}/?v=${CACHE_BUST}"
    echo "  1. Pick up your LEFT Quest 3 Touch Controller (keep Right Hand bare)."
    echo "  2. Peek into Quest 3 once and tap 'START MULTIMODAL TELEOP (AR)'."
    echo "  3. Hang Quest 3 right back around your neck!"
    echo "     -> Hold GRIP (side squeeze) to move YAM Arm EE relatively (1.5x Agile, 360 deg)."
    echo "     -> Hold TRIGGER for Fine 0.40x precision near shoe/shelf."
    echo "     -> Tap X to ENTER / EXIT Right Hand Tele-Op | Tap Y to record Ego Demo."
    ;;

  stop)
    adb_cmd reverse --remove "tcp:${PORT}" >/dev/null 2>&1 || true
    adb_cmd shell am force-stop com.oculus.browser >/dev/null 2>&1 || true
    adb_cmd shell setprop debug.oculus.guardian_pause 0 >/dev/null 2>&1 || true
    adb_cmd shell am broadcast -a com.oculus.vrpowermanager.automation_disable >/dev/null
    adb_cmd shell svc power stayon false >/dev/null 2>&1 || true
    adb_cmd shell settings put system screen_off_timeout 60000 >/dev/null 2>&1 || true
    echo "[OK] Quest 3 restored to normal wear detection & auto-sleep."
    ;;
esac

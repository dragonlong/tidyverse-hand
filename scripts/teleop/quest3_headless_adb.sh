#!/usr/bin/env bash
# ─── QUEST 3 HEADLESS (NO-WEAR) ADB HELPER ─────────────────────────────────────
# Keeps Meta Quest 3 awake and tricks Horizon OS into thinking the headset is
# worn (proximity sensor closed), then launches wengmister/hand-tracking-streamer
# without needing to wear the headset.
#
# Usage:
#   bash scripts/teleop/quest3_headless_adb.sh --status      # Check USB/ADB + detected app
#   bash scripts/teleop/quest3_headless_adb.sh --start       # prox_close + stayon + launch app
#   bash scripts/teleop/quest3_headless_adb.sh --keepalive   # --start + 30s prox_close heartbeat
#   bash scripts/teleop/quest3_headless_adb.sh --stop        # Stop app + restore prox sensor
#   bash scripts/teleop/quest3_headless_adb.sh --wireless    # Enable Wi-Fi ADB (tcpip 5555)
#
# Options:
#   --serial <id>        Target a specific ADB device serial (default: first attached device)
#   --package <pkg>      Override Android package name (auto-detected if omitted)
#   --port <port>        Stream UDP port displayed in summary (default: 9000)
#   --tcpip-port <port>  Port for wireless ADB (default: 5555)
# ──────────────────────────────────────────────────────────────────────────────
set -eo pipefail

ACTION="status"
SERIAL=""
PACKAGE=""
STREAM_PORT="9000"
TCPIP_PORT="5555"

usage() {
  sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --status|status)       ACTION="status"; shift ;;
    --start|start)         ACTION="start"; shift ;;
    --keepalive|keepalive) ACTION="keepalive"; shift ;;
    --stop|stop)           ACTION="stop"; shift ;;
    --wireless|wireless)   ACTION="wireless"; shift ;;
    --serial)              SERIAL="${2:?missing --serial value}"; shift 2 ;;
    --package)             PACKAGE="${2:?missing --package value}"; shift 2 ;;
    --port)                STREAM_PORT="${2:?missing --port value}"; shift 2 ;;
    --tcpip-port)          TCPIP_PORT="${2:?missing --tcpip-port value}"; shift 2 ;;
    -h|--help)             usage; exit 0 ;;
    *)                     echo "[ERROR] Unknown argument: $1" >&2; usage; exit 2 ;;
  esac
done

# Locate adb (Homebrew on macOS, Android SDK, or system PATH)
find_adb() {
  if command -v adb >/dev/null 2>&1; then
    command -v adb
    return 0
  fi
  for cand in /opt/homebrew/bin/adb /usr/local/bin/adb "$HOME/Library/Android/sdk/platform-tools/adb"; do
    if [[ -x "$cand" ]]; then
      echo "$cand"
      return 0
    fi
  done
  return 1
}

if ! ADB_BIN="$(find_adb)"; then
  echo "[ERROR] 'adb' not found." >&2
  echo "  macOS : brew install android-platform-tools" >&2
  echo "  Ubuntu: sudo apt-get install -y android-tools-adb" >&2
  exit 1
fi

adb_cmd() {
  if [[ -n "$SERIAL" ]]; then
    "$ADB_BIN" -s "$SERIAL" "$@"
  else
    "$ADB_BIN" "$@"
  fi
}

get_host_ip() {
  if [[ "$(uname -s)" == "Darwin" ]]; then
    ipconfig getifaddr en0 2>/dev/null || ipconfig getifaddr en1 2>/dev/null || echo "<mac-lan-ip>"
  else
    hostname -I 2>/dev/null | awk '{print $1}' || echo "<pc-lan-ip>"
  fi
}

check_device() {
  local raw
  raw="$("$ADB_BIN" devices -l 2>&1)"
  echo "$raw"
  echo ""

  local line state dev
  if [[ -n "$SERIAL" ]]; then
    line="$(printf '%s\n' "$raw" | awk -v s="$SERIAL" '$1 == s {print; exit}')"
  else
    line="$(printf '%s\n' "$raw" | awk 'NR > 1 && NF >= 2 && $1 != "*" {print; exit}')"
  fi

  if [[ -z "$line" ]]; then
    echo "[NOT CONNECTED] No Quest 3 detected by ADB."
    echo ""
    echo "Physical setup checklist:"
    echo "  1. Use a DATA-capable USB-C cable (many charging cables have no D+/D- data wires)."
    echo "     Verify on Mac: system_profiler SPUSBDataType | grep -iE 'Quest|Meta|Oculus|2833'"
    echo "  2. Enable Developer Mode in the Meta Horizon mobile app:"
    echo "     Menu -> Devices -> Meta Quest 3 -> Headset Settings -> Developer Mode -> ON"
    echo "  3. Wake the Quest 3 and accept the 'Allow USB debugging' prompt inside the headset"
    echo "     (check 'Always allow from this computer' so future headless boots need no wear)."
    echo "  4. In Quest Settings -> Developer -> disable Guardian / Boundary so apps don't pause."
    return 1
  fi

  dev="$(printf '%s\n' "$line" | awk '{print $1}')"
  state="$(printf '%s\n' "$line" | awk '{print $2}')"
  if [[ -z "$SERIAL" ]]; then
    SERIAL="$dev"
  fi

  if [[ "$state" == "unauthorized" ]]; then
    echo "[UNAUTHORIZED] Quest 3 ($SERIAL) is connected over USB, but USB debugging is not yet approved."
    echo "  -> Put on the headset once and click 'Always allow from this computer' on the RSA prompt."
    return 1
  elif [[ "$state" != "device" ]]; then
    echo "[WARN] Quest 3 ($SERIAL) is in state '$state' (expected 'device')."
    return 1
  fi
  return 0
}

detect_package() {
  if [[ -n "$PACKAGE" ]]; then
    echo "$PACKAGE"
    return 0
  fi
  local pkgs found
  pkgs="$(adb_cmd shell pm list packages 2>/dev/null | tr -d '\r' | sed 's/^package://')"
  # Prefer wengmister / hand-tracking-streamer identifiers
  found="$(printf '%s\n' "$pkgs" | grep -iE 'hand.?tracking.?streamer|wengmister|handtracking' | head -n 1 || true)"
  if [[ -z "$found" ]]; then
    found="$(printf '%s\n' "$pkgs" | grep -iE 'hand.*stream|streamer' | head -n 1 || true)"
  fi
  echo "$found"
}

apply_prox_awake() {
  echo "[ADB] Simulating proximity sensor covered (prox_close)..."
  adb_cmd shell am broadcast -a com.oculus.vrpowermanager.prox_close >/dev/null
  echo "[ADB] Pausing Guardian/Boundary via debug.oculus.guardian_pause=1..."
  adb_cmd shell setprop debug.oculus.guardian_pause 1 >/dev/null 2>&1 || true
  echo "[ADB] Keeping screen/CPU awake while powered..."
  adb_cmd shell svc power stayon true >/dev/null 2>&1 || true
  adb_cmd shell settings put system screen_off_timeout 2147483647 >/dev/null 2>&1 || true
  # Wake display if currently sleeping
  adb_cmd shell input keyevent KEYCODE_WAKEUP >/dev/null 2>&1 || true
}

launch_streamer() {
  local pkg
  pkg="$(detect_package)"
  if [[ -z "$pkg" ]]; then
    echo "[WARN] Could not auto-detect hand-tracking-streamer APK."
    echo "       List installed 3rd-party packages with:"
    echo "         $ADB_BIN -s $SERIAL shell pm list packages -3"
    echo "       Then re-run with: --package <package_name>"
    return 0
  fi

  echo "[ADB] Launching '$pkg'..."
  # Resolve main launcher activity first; fallback to UnityPlayerActivity then monkey
  local resolved
  resolved="$(adb_cmd shell cmd package resolve-activity --brief "$pkg" 2>/dev/null | tr -d '\r' | tail -n 1 || true)"
  if [[ "$resolved" == *"/"* && "$resolved" != *"No activity"* ]]; then
    adb_cmd shell am start -n "$resolved" >/dev/null
  elif ! adb_cmd shell am start -n "${pkg}/com.unity3d.player.UnityPlayerActivity" >/dev/null 2>&1; then
    adb_cmd shell monkey -p "$pkg" -c android.intent.category.LAUNCHER 1 >/dev/null 2>&1
  fi
  echo "[OK] App launched: $pkg"
}

print_status() {
  local model bat awake pkg host_ip
  model="$(adb_cmd shell getprop ro.product.model 2>/dev/null | tr -d '\r' || echo unknown)"
  bat="$(adb_cmd shell dumpsys battery 2>/dev/null | awk -F': ' '/level:/{print $2; exit}' | tr -d '\r' || echo '?')"
  awake="$(adb_cmd shell dumpsys power 2>/dev/null | grep -m1 -E 'mWakefulness=|Display Power:' | tr -d '\r' || true)"
  pkg="$(detect_package)"
  host_ip="$(get_host_ip)"

  echo "=== Quest 3 Connected ==="
  echo "  Serial   : $SERIAL"
  echo "  Model    : $model"
  echo "  Battery  : ${bat}%"
  [[ -n "$awake" ]] && echo "  Power    : $awake"
  echo "  App APK  : ${pkg:-<not found — pass --package>}"
  echo "  Host IP  : ${host_ip}:${STREAM_PORT} (UDP default for Digital Twin)"
}

case "$ACTION" in
  status)
    if check_device; then
      print_status
    else
      exit 1
    fi
    ;;

  start)
    check_device
    apply_prox_awake
    launch_streamer
    print_status
    echo ""
    echo "[READY] Quest 3 is awake without wearing it."
    echo "  -> Point Hand Tracking Streamer to: $(get_host_ip) port ${STREAM_PORT} (UDP)"
    echo "  -> Safety: keep lenses out of direct sunlight & run '--stop' when finished."
    ;;

  keepalive)
    check_device
    apply_prox_awake
    launch_streamer
    print_status
    echo ""
    echo "[KEEPALIVE] Sending prox_close every 30s (Ctrl+C to stop and restore normal proximity)..."
    trap 'echo ""; echo "[ADB] Restoring normal proximity sensor..."; adb_cmd shell am broadcast -a com.oculus.vrpowermanager.automation_disable >/dev/null 2>&1 || true; exit 0' INT TERM
    while true; do
      sleep 30
      adb_cmd shell am broadcast -a com.oculus.vrpowermanager.prox_close >/dev/null 2>&1 || true
      printf '.'
    done
    ;;

  stop)
    check_device
    pkg="$(detect_package)"
    if [[ -n "$pkg" ]]; then
      echo "[ADB] Force-stopping '$pkg'..."
      adb_cmd shell am force-stop "$pkg" >/dev/null 2>&1 || true
    fi
    echo "[ADB] Restoring normal proximity sensor, Guardian, and auto-sleep..."
    adb_cmd shell setprop debug.oculus.guardian_pause 0 >/dev/null 2>&1 || true
    adb_cmd shell am broadcast -a com.oculus.vrpowermanager.automation_disable >/dev/null
    adb_cmd shell svc power stayon false >/dev/null 2>&1 || true
    adb_cmd shell settings put system screen_off_timeout 60000 >/dev/null 2>&1 || true
    echo "[OK] Quest 3 restored to normal wear detection."
    ;;

  wireless)
    check_device
    q_ip="$(adb_cmd shell ip -f inet addr show wlan0 2>/dev/null | awk '/inet /{print $2}' | cut -d/ -f1 | tr -d '\r' | head -n 1 || true)"
    echo "[ADB] Enabling wireless ADB on port ${TCPIP_PORT}..."
    adb_cmd tcpip "$TCPIP_PORT"
    sleep 2
    if [[ -n "$q_ip" ]]; then
      echo "[ADB] Connecting to ${q_ip}:${TCPIP_PORT}..."
      "$ADB_BIN" connect "${q_ip}:${TCPIP_PORT}" || true
      echo "[OK] You can now unplug USB and pass '--serial ${q_ip}:${TCPIP_PORT}'."
    else
      echo "[WARN] Enabled tcpip ${TCPIP_PORT}, but could not read Quest wlan0 IP."
      echo "       Find Quest IP in Wi-Fi settings, then run: $ADB_BIN connect <quest-ip>:${TCPIP_PORT}"
    fi
    ;;
esac

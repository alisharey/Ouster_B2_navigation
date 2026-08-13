#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DISPLAY_NUMBER="${DISPLAY_NUMBER:-2}"
VNC_PORT="${VNC_PORT:-5901}"
NOVNC_PORT="${NOVNC_PORT:-6080}"
SCREEN_SIZE="${SCREEN_SIZE:-1600x900x24}"
SENSOR_HOSTNAME="${SENSOR_HOSTNAME:-192.168.123.66}"
OUSTER_SDK_SITE_PACKAGES="${OUSTER_SDK_SITE_PACKAGES:-$ROOT/lidar/.ouster_sdk_site}"
STAMP="$(date +%Y%m%d_%H%M%S)"
OSF_OUTPUT="${OSF_OUTPUT:-$ROOT/lidar/data/slam/b2_live_slam_${STAMP}.osf}"
OUTPUT="${OUTPUT:-$ROOT/lidar/data/maps/b2_live_slam_map_${STAMP}.ply}"
STATUS_FILE="$ROOT/lidar/data/slam/current_live_slam.env"
NOVNC_DIR="${NOVNC_DIR:-$ROOT/tools/noVNC}"
WEBSOCKIFY_SITE="${WEBSOCKIFY_SITE:-$ROOT/tools/websockify}"

if [[ ! -f "$NOVNC_DIR/vnc.html" || ! -d "$WEBSOCKIFY_SITE/websockify" ]]; then
  echo "noVNC runtime not installed. Run: $ROOT/setup/install_dependencies.sh" >&2
  exit 2
fi

export DISPLAY=":$DISPLAY_NUMBER"
export QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE=1

pids=()
cleanup() {
  for pid in "${pids[@]:-}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

mkdir -p "$(dirname "$OSF_OUTPUT")" "$(dirname "$OUTPUT")"
printf 'STATUS=%q\nOSF_OUTPUT=%q\nPLY_OUTPUT=%q\n' \
  "recording" "$OSF_OUTPUT" "$OUTPUT" >"$STATUS_FILE"

Xvfb "$DISPLAY" -screen 0 "$SCREEN_SIZE" -nolisten tcp -noreset &
pids+=("$!")
for _ in $(seq 1 50); do
  xdpyinfo -display "$DISPLAY" >/dev/null 2>&1 && break
  sleep 0.1
done
xdpyinfo -display "$DISPLAY" >/dev/null

openbox --sm-disable &
openbox_pid="$!"
pids+=("$openbox_pid")

# Prevent NoMachine's update monitor from covering the dedicated VNC display.
(
  for _ in $(seq 1 20); do
    nx_pid="$(pgrep -f "nxrunner.bin --monitor --pid $openbox_pid" | head -n 1 || true)"
    if [[ -n "$nx_pid" ]]; then
      sleep 0.5
      kill "$nx_pid" 2>/dev/null || true
      exit 0
    fi
    sleep 0.25
  done
) &

x11vnc \
  -display "$DISPLAY" \
  -localhost \
  -rfbport "$VNC_PORT" \
  -forever \
  -shared \
  -nopw \
  -noxdamage \
  -repeat \
  -quiet &
pids+=("$!")

PYTHONPATH="$WEBSOCKIFY_SITE" /usr/bin/python3 -m websockify \
  --web "$NOVNC_DIR" "127.0.0.1:$NOVNC_PORT" \
  "127.0.0.1:$VNC_PORT" &
pids+=("$!")

export SENSOR_HOSTNAME
export OUSTER_SDK_SITE_PACKAGES
export OUSTER_CLI_PYTHON=/usr/bin/python3
export OSF_OUTPUT OUTPUT
export SHOW_MAP=true
export MAP_RATIO="${MAP_RATIO:-0.10}"
export MAXIMIZE=true

set +e
"$ROOT/lidar/slam/run_slam_live_save_map.sh"
result=$?
set -e

resolved_ply="$OUTPUT"
if [[ ! -s "$resolved_ply" ]]; then
  resolved_ply="$(find "$(dirname "$OUTPUT")" -maxdepth 1 -type f \
    -name "$(basename "${OUTPUT%.ply}")*.ply" -printf '%p\n' | sort | head -n 1)"
fi

if [[ $result -eq 0 && -s "$OSF_OUTPUT" && -n "$resolved_ply" && -s "$resolved_ply" ]]; then
  printf 'STATUS=%q\nOSF_OUTPUT=%q\nPLY_OUTPUT=%q\n' \
    "saved" "$OSF_OUTPUT" "$resolved_ply" >"$STATUS_FILE"
else
  printf 'STATUS=%q\nOSF_OUTPUT=%q\nPLY_OUTPUT=%q\n' \
    "failed" "$OSF_OUTPUT" "$OUTPUT" >"$STATUS_FILE"
fi
exit "$result"

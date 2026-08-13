#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ACTIVE_MAP_FILE="${ACTIVE_MAP_FILE:-$ROOT/lidar/data/active_map.env}"
if [[ -s "$ACTIVE_MAP_FILE" ]]; then
  source "$ACTIVE_MAP_FILE"
fi
DISPLAY_NUMBER="${DISPLAY_NUMBER:-2}"
VNC_PORT="${VNC_PORT:-5901}"
NOVNC_PORT="${NOVNC_PORT:-6080}"
SCREEN_SIZE="${SCREEN_SIZE:-1600x900x24}"
RVIZ_CONFIG="${RVIZ_CONFIG:-$ROOT/b2_ouster_nav/rviz/navigation.rviz}"
NOVNC_DIR="${NOVNC_DIR:-$ROOT/tools/noVNC}"
WEBSOCKIFY_SITE="${WEBSOCKIFY_SITE:-$ROOT/tools/websockify}"
PLY_MAP="${PLY_MAP:-${PLY_PATH:-}}"
PLY_POINT_STRIDE="${PLY_POINT_STRIDE:-8}"
PLY_MIN_DISPLAY_Z="${PLY_MIN_DISPLAY_Z:--0.35}"
PLY_MAX_DISPLAY_Z="${PLY_MAX_DISPLAY_Z:-6.0}"

if [[ ! -s "$PLY_MAP" ]]; then
  echo "Active 3D map not found: $PLY_MAP" >&2
  exit 2
fi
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

Xvfb "$DISPLAY" -screen 0 "$SCREEN_SIZE" -nolisten tcp -noreset &
pids+=("$!")

for _ in $(seq 1 50); do
  if xdpyinfo -display "$DISPLAY" >/dev/null 2>&1; then
    break
  fi
  sleep 0.1
done
xdpyinfo -display "$DISPLAY" >/dev/null

openbox --sm-disable &
openbox_pid="$!"
pids+=("$openbox_pid")

# NoMachine may attach an update dialog to newly discovered X displays.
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

set +u
source /opt/ros/humble/setup.bash
source /home/unitree/unitree_ros2/setup.sh
source "$ROOT/install/setup.bash"
set -u

ros2 run b2_ouster_nav ply_map_publisher --ros-args \
  -p "ply_path:=$PLY_MAP" \
  -p "point_stride:=$PLY_POINT_STRIDE" \
  -p "min_display_z:=$PLY_MIN_DISPLAY_Z" \
  -p "max_display_z:=$PLY_MAX_DISPLAY_Z" &
pids+=("$!")

rviz2 -d "$RVIZ_CONFIG" &
pids+=("$!")
wait "${pids[-1]}"

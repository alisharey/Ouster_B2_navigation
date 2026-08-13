#!/usr/bin/env bash

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SENSOR_HOSTNAME="${SENSOR_HOSTNAME:-192.168.123.66}"
OUSTER_SDK_SITE_PACKAGES="${OUSTER_SDK_SITE_PACKAGES:-$ROOT/.ouster_sdk_site}"
OUSTER_CLI_PYTHON="${OUSTER_CLI_PYTHON:-/usr/bin/python3}"

run_sdk() {
  if [[ "${1:-}" != "ouster-cli" ]]; then
    echo "Unsupported SDK command: ${1:-}" >&2
    return 2
  fi
  shift
  local cli="$OUSTER_SDK_SITE_PACKAGES/bin/ouster-cli"
  if [[ ! -x "$cli" ]]; then
    echo "Ouster SDK runtime not found: $OUSTER_SDK_SITE_PACKAGES" >&2
    echo "Run: $(cd "$ROOT/.." && pwd)/setup/install_dependencies.sh" >&2
    return 2
  fi
  PYTHONPATH="$OUSTER_SDK_SITE_PACKAGES${PYTHONPATH:+:$PYTHONPATH}" \
    "$OUSTER_CLI_PYTHON" -S "$cli" "$@"
}

timestamp() {
  date +"%Y%m%d_%H%M%S"
}

ensure_data_dirs() {
  mkdir -p "$ROOT/data/raw" "$ROOT/data/slam" "$ROOT/data/maps"
}

warn_if_ros_ouster_running() {
  if pgrep -f '/opt/ros/humble/lib/ouster_ros/os_driver' >/dev/null 2>&1; then
    echo "Stop the ROS Ouster driver before SDK recording." >&2
    return 1
  fi
}

build_source_args() {
  return 0
}

#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ACTIVE_MAP_FILE="${ACTIVE_MAP_FILE:-$ROOT/lidar/data/active_map.env}"
SENSOR_HOSTNAME="${SENSOR_HOSTNAME:-192.168.123.66}"
OUSTER_SDK_SITE_PACKAGES="${OUSTER_SDK_SITE_PACKAGES:-$ROOT/lidar/.ouster_sdk_site}"

if [[ ! -s "$ACTIVE_MAP_FILE" ]]; then
  echo "No active map. Record one with:" >&2
  echo "  $ROOT/b2_ouster_nav/scripts/record_map.sh" >&2
  exit 2
fi
source "$ACTIVE_MAP_FILE"

MAP_YAML_FILE="${MAP_YAML_FILE:-${NAV2_YAML_PATH:-}}"
LOCALIZATION_MAP_PATH="${LOCALIZATION_MAP_PATH:-${PLY_PATH:-}}"
LOCALIZATION_INITIAL_POSE="${LOCALIZATION_INITIAL_POSE:-${SDK_INITIAL_POSE_DEFAULT:-0,0,0,0,0,0}}"

for required in "$MAP_YAML_FILE" "$LOCALIZATION_MAP_PATH"; do
  if [[ ! -s "$required" ]]; then
    echo "Required active-map file not found: $required" >&2
    exit 2
  fi
done
if [[ ! -d "$OUSTER_SDK_SITE_PACKAGES" ]]; then
  echo "Ouster SDK runtime not found: $OUSTER_SDK_SITE_PACKAGES" >&2
  echo "Run: $ROOT/setup/install_dependencies.sh" >&2
  exit 2
fi

systemctl --user stop b2-ouster-nav.service >/dev/null 2>&1 || true
systemctl --user reset-failed b2-ouster-nav.service >/dev/null 2>&1 || true

systemd-run --user \
  --unit=b2-ouster-nav \
  --property=Restart=no \
  --setenv="ROOT=$ROOT" \
  --setenv="MAP_YAML_FILE=$MAP_YAML_FILE" \
  --setenv="LOCALIZATION_MAP_PATH=$LOCALIZATION_MAP_PATH" \
  --setenv="LOCALIZATION_INITIAL_POSE=$LOCALIZATION_INITIAL_POSE" \
  --setenv="SENSOR_HOSTNAME=$SENSOR_HOSTNAME" \
  --setenv="OUSTER_SDK_SITE_PACKAGES=$OUSTER_SDK_SITE_PACKAGES" \
  /bin/bash -lc \
  'source /home/unitree/unitree_ros2/setup.sh &&
   source "$ROOT/install/setup.bash" &&
   export PYTHONPATH="$OUSTER_SDK_SITE_PACKAGES${PYTHONPATH:+:$PYTHONPATH}" &&
   exec ros2 launch b2_ouster_nav b2_ouster_nav.launch.py \
     map_yaml_file:="$MAP_YAML_FILE" \
     localization_map_path:="$LOCALIZATION_MAP_PATH" \
     localization_initial_pose:="$LOCALIZATION_INITIAL_POSE" \
     sensor_hostname:="$SENSOR_HOSTNAME"'

echo "Started MPPI navigation backend with map: $MAP_YAML_FILE"

#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SCRIPTS="$ROOT/b2_ouster_nav/scripts"
ACTIVE_MAP_FILE="${ACTIVE_MAP_FILE:-$ROOT/lidar/data/active_map.env}"
BACKUP_DIR="$ROOT/lidar/data/map_backups"
STATUS_FILE="$ROOT/lidar/data/slam/current_live_slam.env"
SDK_SITE="$ROOT/lidar/.ouster_sdk_site"

run_worker() {
  local switched=false
  local backup_manifest=""

  recover() {
    local result=$?
    trap - EXIT
    if (( result != 0 )); then
      if [[ "$switched" == true && -s "$backup_manifest" ]]; then
        echo "New-map localization validation failed; restoring the previous map." >&2
        cp "$backup_manifest" "$ACTIVE_MAP_FILE"
        switched=false
      else
        echo "Map workflow failed; the previous active map was not replaced." >&2
      fi
      ALLOW_MAP_RECORD_ACTIVE=true "$SCRIPTS/start_navigation.sh" || true
    fi
    exit "$result"
  }
  trap recover EXIT

  "$SCRIPTS/stop_navigation.sh" >/dev/null 2>&1 || true
  systemctl --user stop \
    b2-command-bridge.service \
    b2-remote-desktop.service >/dev/null 2>&1 || true

  echo "Recording started. Move the B2 manually and close the visualizer when done."
  "$SCRIPTS/run_mapping_desktop.sh"

  if [[ ! -s "$STATUS_FILE" ]]; then
    echo "Recorder status was not written: $STATUS_FILE" >&2
    return 1
  fi
  set +u
  source "$STATUS_FILE"
  set -u
  if [[ "${STATUS:-}" != saved || ! -s "${OSF_OUTPUT:-}" || ! -s "${PLY_OUTPUT:-}" ]]; then
    echo "The OSF/PLY recording did not finish successfully." >&2
    return 1
  fi

  set +u
  source /opt/ros/humble/setup.bash
  source /home/unitree/unitree_ros2/setup.sh
  source "$ROOT/install/setup.bash"
  set -u

  local ply_stem map_name nav2_pgm nav2_yaml final_pose stamp temp_manifest
  ply_stem="$(basename "${PLY_OUTPUT%.ply}")"
  map_name="${ply_stem}_nav"
  nav2_pgm="$ROOT/lidar/data/nav2_maps/${map_name}.pgm"
  nav2_yaml="$ROOT/lidar/data/nav2_maps/${map_name}.yaml"

  echo "Converting the PLY to the Nav2 map with the fixed height bands."
  ros2 run b2_ouster_nav ply_to_nav2_map "$PLY_OUTPUT" \
    --output-dir "$ROOT/lidar/data/nav2_maps" \
    --map-name "$map_name" \
    --resolution 0.05 \
    --min-z 0.50 \
    --max-z 0.80 \
    --free-min-z -1.20 \
    --free-max-z -0.25 \
    --min-points-per-cell 1 \
    --min-free-points-per-cell 1 \
    --inflate-cells 0

  if [[ ! -s "$nav2_pgm" || ! -s "$nav2_yaml" ]]; then
    echo "Nav2 conversion did not produce both map files." >&2
    return 1
  fi

  final_pose="$(
    PYTHONPATH="$SDK_SITE${PYTHONPATH:+:$PYTHONPATH}" \
      /usr/bin/python3 "$SCRIPTS/osf_last_pose.py" "$OSF_OUTPUT"
  )"

  mkdir -p "$BACKUP_DIR" "$(dirname "$ACTIVE_MAP_FILE")"
  stamp="$(date +%Y%m%d_%H%M%S)"
  if [[ -s "$ACTIVE_MAP_FILE" ]]; then
    backup_manifest="$BACKUP_DIR/active_map_${stamp}.env"
    cp "$ACTIVE_MAP_FILE" "$backup_manifest"
  fi

  temp_manifest="$(mktemp "$(dirname "$ACTIVE_MAP_FILE")/.active_map.env.XXXXXX")"
  {
    printf 'MAP_ID=%q\n' "$map_name"
    printf 'CREATED_AT=%q\n' "$(date --iso-8601=seconds)"
    printf 'OSF_PATH=%q\n' "$OSF_OUTPUT"
    printf 'PLY_PATH=%q\n' "$PLY_OUTPUT"
    printf 'NAV2_YAML_PATH=%q\n' "$nav2_yaml"
    printf 'NAV2_PGM_PATH=%q\n' "$nav2_pgm"
    printf 'SDK_INITIAL_POSE_DEFAULT=%q\n' "$final_pose"
  } >"$temp_manifest"
  mv "$temp_manifest" "$ACTIVE_MAP_FILE"
  switched=true

  echo "Testing the new map before enabling the command bridge."
  ALLOW_MAP_RECORD_ACTIVE=true "$SCRIPTS/start_navigation.sh"

  trap - EXIT
  echo
  echo "New active map: $nav2_yaml"
  echo "Full localization map: $PLY_OUTPUT"
  echo "Previous active-map manifest backup: $backup_manifest"
}

if [[ "${1:-}" == "--worker" ]]; then
  run_worker
  exit
fi

if systemctl --user is-active --quiet b2-map-record.service; then
  echo "Map recording is already running."
  echo "Logs: journalctl --user -u b2-map-record.service -f"
  exit 0
fi

systemctl --user reset-failed b2-map-record.service >/dev/null 2>&1 || true
systemd-run --user \
  --unit=b2-map-record \
  --property=Restart=no \
  "$SCRIPTS/record_map.sh" --worker

echo "Map recording workflow started."
echo "Forward noVNC with: ssh -N -L 6080:127.0.0.1:6080 b2"
echo "Then open: http://127.0.0.1:6080/vnc.html?autoconnect=1&resize=scale"
echo "Close the mapping visualizer when done; conversion and activation are automatic."
echo "Logs: journalctl --user -u b2-map-record.service -f"

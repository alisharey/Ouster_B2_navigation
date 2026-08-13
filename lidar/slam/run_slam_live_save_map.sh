#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/sdk/common.sh"

warn_if_ros_ouster_running
ensure_data_dirs

VOXEL_SIZE="${VOXEL_SIZE:-}"
MIN_RANGE="${MIN_RANGE:-}"
MAX_RANGE="${MAX_RANGE:-}"
DESKEW_METHOD="${DESKEW_METHOD:-}"
OUTPUT="${OUTPUT:-$ROOT/data/maps/live_slam_map_$(timestamp).ply}"
OSF_OUTPUT="${OSF_OUTPUT:-$ROOT/data/slam/live_slam_$(timestamp).osf}"
MAXIMIZE="${MAXIMIZE:-}"
SHOW_MAP="${SHOW_MAP:-}"
MAP_RATIO="${MAP_RATIO:-}"
MAP_SIZE="${MAP_SIZE:-}"
EXPORT_VOXEL_SIZE="${EXPORT_VOXEL_SIZE:-}"
EXPORT_DECIMATE="${EXPORT_DECIMATE:-}"
EXPORT_FIELD="${EXPORT_FIELD:-}"
PTS_PER_FILE="${PTS_PER_FILE:-}"
mapfile -t source_args < <(build_source_args)

echo "Running live Ouster SDK SLAM and saving a PLY map."
echo "Sensor: $SENSOR_HOSTNAME"
echo "SLAM OSF: $OSF_OUTPUT"
echo "PLY map:  $OUTPUT"
echo "Duration: manual"
echo "Close the visualizer window when done, then wait for this script to return."
echo "Do not use Ctrl-C to finish; close the visualizer window so the SDK can flush the OSF."

slam_args=()
if [[ -n "$VOXEL_SIZE" ]]; then
  slam_args+=("--voxel-size" "$VOXEL_SIZE")
fi
if [[ -n "$MIN_RANGE" ]]; then
  slam_args+=("--min-range" "$MIN_RANGE")
fi
if [[ -n "$MAX_RANGE" ]]; then
  slam_args+=("--max-range" "$MAX_RANGE")
fi
if [[ -n "$DESKEW_METHOD" ]]; then
  slam_args+=("--deskew-method" "$DESKEW_METHOD")
fi

viz_args=()
if [[ "$MAXIMIZE" == "true" ]]; then
  viz_args+=("--maximize")
fi
if [[ "$SHOW_MAP" == "true" ]]; then
  viz_args+=("--map")
fi
if [[ -n "$MAP_RATIO" ]]; then
  viz_args+=("--map-ratio" "$MAP_RATIO")
fi
if [[ -n "$MAP_SIZE" ]]; then
  viz_args+=("--map-size" "$MAP_SIZE")
fi

run_sdk ouster-cli source "${source_args[@]}" "$SENSOR_HOSTNAME" \
  slam "${slam_args[@]}" \
  viz "${viz_args[@]}" \
  save "$OSF_OUTPUT"

echo
if [[ -s "$OSF_OUTPUT" ]]; then
  echo "Saved live SLAM OSF: $OSF_OUTPUT"
else
  matches="$(find "$(dirname "$OSF_OUTPUT")" -maxdepth 1 -type f -name "$(basename "${OSF_OUTPUT%.osf}")*.osf" -printf '%p\n' | sort)"
  if [[ -n "$matches" ]]; then
    echo "Saved live SLAM OSF file(s):"
    printf '%s\n' "$matches"
    OSF_OUTPUT="$(printf '%s\n' "$matches" | head -1)"
  else
    echo "No live SLAM OSF was found for:"
    echo "  $OSF_OUTPUT"
    echo "Run again and close the visualizer window instead of using Ctrl-C."
    exit 1
  fi
fi

echo
echo "Exporting PLY map from saved SLAM OSF."
save_args=()
if [[ -n "$EXPORT_VOXEL_SIZE" ]]; then
  save_args+=("--voxel-size" "$EXPORT_VOXEL_SIZE")
fi
if [[ -n "$EXPORT_DECIMATE" ]]; then
  save_args+=("--decimate" "$EXPORT_DECIMATE")
fi
if [[ -n "$EXPORT_FIELD" ]]; then
  save_args+=("--field" "$EXPORT_FIELD")
fi
if [[ -n "$PTS_PER_FILE" ]]; then
  save_args+=("--pts-per-file" "$PTS_PER_FILE")
fi

run_sdk ouster-cli source "$OSF_OUTPUT" save "${save_args[@]}" "$OUTPUT"

echo
if [[ -s "$OUTPUT" ]]; then
  echo "Saved live SLAM map: $OUTPUT"
else
  matches="$(find "$(dirname "$OUTPUT")" -maxdepth 1 -type f -name "$(basename "${OUTPUT%.ply}")*.ply" -printf '%p\n' | sort)"
  if [[ -n "$matches" ]]; then
    echo "Saved live SLAM map file(s):"
    printf '%s\n' "$matches"
  else
    echo "No PLY map was exported for:"
    echo "  $OUTPUT"
    exit 1
  fi
fi

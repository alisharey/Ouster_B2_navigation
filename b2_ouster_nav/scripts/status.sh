#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
set +u
source /home/unitree/unitree_ros2/setup.sh
source "$ROOT/install/setup.bash"
set -u

echo "== Services =="
for unit in b2-ouster-nav b2-command-bridge b2-remote-desktop; do
  printf '%-24s %s\n' "$unit" "$(systemctl --user is-active "$unit.service" 2>/dev/null || true)"
done

echo
echo "== Lifecycle =="
for node in controller_server planner_server bt_navigator collision_monitor; do
  printf '%-24s ' "$node"
  timeout 5 ros2 lifecycle get "/$node" 2>/dev/null || echo unavailable
done

echo
echo "== Controller =="
ros2 param get /controller_server FollowPath.plugin 2>/dev/null || true
ros2 param get /controller_server FollowPath.motion_model 2>/dev/null || true

echo
echo "== Localization =="
timeout 5 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | sed -n '1,6p' || true

echo
echo "== Data paths =="
for topic in /ouster/points /ouster/points_obstacles /local_costmap/costmap /global_costmap/costmap; do
  printf '%-30s ' "$topic"
  timeout 5 ros2 topic hz "$topic" 2>/dev/null | tail -1 || echo unavailable
done

echo
echo "== Motion bridge =="
timeout 5 ros2 topic echo /b2_nav/status --once 2>/dev/null || echo unavailable

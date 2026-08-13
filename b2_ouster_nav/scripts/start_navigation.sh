#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SCRIPTS="$ROOT/b2_ouster_nav/scripts"

if systemctl --user is-active --quiet b2-map-record.service && \
   [[ "${ALLOW_MAP_RECORD_ACTIVE:-false}" != true ]]; then
  echo "A map recording is active. Close its visualizer and wait for it to finish." >&2
  exit 2
fi

"$SCRIPTS/run_navigation_backend.sh"

systemctl --user stop b2-command-bridge.service >/dev/null 2>&1 || true

systemctl --user stop \
  b2-remote-desktop.service >/dev/null 2>&1 || true
systemctl --user reset-failed b2-remote-desktop.service >/dev/null 2>&1 || true
systemd-run --user \
  --unit=b2-remote-desktop \
  --property=Restart=on-failure \
  "$SCRIPTS/run_remote_desktop.sh"

sleep 1
if ! systemctl --user is-active --quiet b2-remote-desktop.service; then
  echo "Remote desktop failed to start. Check:" >&2
  echo "  journalctl --user -u b2-remote-desktop.service -n 100 --no-pager" >&2
  exit 1
fi

set +u
source /home/unitree/unitree_ros2/setup.sh
source "$ROOT/install/setup.bash"
set -u

ready=false
for _ in $(seq 1 90); do
  if timeout 3 ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q 'active' && \
     timeout 3 ros2 lifecycle get /collision_monitor 2>/dev/null | grep -q 'active'; then
    ready=true
    break
  fi
  sleep 1
done

if [[ "$ready" != true ]]; then
  echo "Navigation did not become active. Check:" >&2
  echo "  journalctl --user -u b2-ouster-nav.service -n 100 --no-pager" >&2
  exit 1
fi

echo "Waiting for live lidar and stable in-bounds localization."
/usr/bin/python3 "$SCRIPTS/validate_localization.py" \
  --timeout "${LOCALIZATION_TIMEOUT_SEC:-90}" \
  --stable-seconds "${LOCALIZATION_STABLE_SEC:-5}"

systemctl --user reset-failed b2-command-bridge.service >/dev/null 2>&1 || true
systemd-run --user \
  --unit=b2-command-bridge \
  --property=Restart=no \
  /bin/bash -lc \
  "source /home/unitree/unitree_ros2/setup.sh &&
   source '$ROOT/install/setup.bash' &&
   exec ros2 run b2_ouster_nav cmd_vel_to_b2_sport --ros-args \
     --params-file '$ROOT/b2_ouster_nav/config/b2_bridge.yaml'"

for _ in $(seq 1 30); do
  systemctl --user is-active --quiet b2-command-bridge.service && break
  sleep 0.1
done
"$SCRIPTS/send_enable.sh" >/dev/null

echo
echo "Navigation, SDK localization, remote desktop, and command bridge are ready."
echo "Forward noVNC with: ssh -N -L 6080:127.0.0.1:6080 b2"
echo "Then open: http://127.0.0.1:6080/vnc.html?autoconnect=1&resize=scale"

#!/usr/bin/env bash
set -euo pipefail

systemctl --user stop \
  b2-ouster-nav.service \
  b2-command-bridge.service \
  b2-remote-desktop.service >/dev/null 2>&1 || true

echo "Stopped navigation, command bridge, and remote desktop."

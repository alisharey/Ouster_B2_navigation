#!/usr/bin/env bash
set -euo pipefail

VALUE="${1:-true}"
ros2 topic pub /b2_nav/e_stop std_msgs/msg/Bool "{data: ${VALUE}}" --once

#!/usr/bin/env bash
set -euo pipefail

ros2 topic pub /b2_nav/enable std_msgs/msg/Bool "{data: false}" --once

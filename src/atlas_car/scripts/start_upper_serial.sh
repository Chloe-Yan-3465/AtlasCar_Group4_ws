#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"

source /opt/ros/humble/setup.bash
source "${WS_DIR}/install/setup.bash"

ros2 launch atlas_car upper_serial.launch.py

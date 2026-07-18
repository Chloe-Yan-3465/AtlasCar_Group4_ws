#!/usr/bin/env bash
set -eo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
CONFIG_FILE="${1:-${WS_DIR}/src/atlas_car/configs/config.yaml}"

source /opt/ros/humble/setup.bash
# use_clean
# use_ros2

source "${WS_DIR}/install/setup.bash"

# ROS 2 Humble setup scripts may read optional unset variables such as
# AMENT_TRACE_SETUP_FILES. Enable nounset after the environments are loaded.
set -u

ros2 launch atlas_car upper_serial.launch.py config_file:="${CONFIG_FILE}"

#!/usr/bin/env bash
set -Eeuo pipefail

LOG=/root/Desktop/ros2_install.log

exec > >(tee -a "$LOG") 2>&1

trap 'rc=$?; echo; echo "===== ROS2 install finished with exit code: $rc at $(date) ====="; sync; poweroff' EXIT

echo "===== ROS2 install started at $(date) ====="
echo "Log file: $LOG"

export DEBIAN_FRONTEND=noninteractive

echo "===== Check network/time/apt index ====="
date
apt update

echo "===== Install ROS 2 Humble base + rqt tools ====="
apt install -y \
  ros-humble-ros-base \
  ros-humble-rqt \
  ros-humble-rqt-common-plugins \
  ros-dev-tools \
  python3-colcon-common-extensions \
  python3-rosdep

echo "===== rosdep init ====="
if [ -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  echo "rosdep already initialized, skip rosdep init"
else
  rosdep init
fi

echo "===== rosdep update ====="
rosdep update

echo "===== Verify ROS 2 install ====="
if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
  ros2 --help >/dev/null
  echo "ROS_DISTRO=$ROS_DISTRO"
  echo "ROS 2 Humble base install looks OK"
else
  echo "ERROR: /opt/ros/humble/setup.bash not found"
  exit 1
fi
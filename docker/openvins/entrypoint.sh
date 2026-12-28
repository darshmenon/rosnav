#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /root/catkin_ws/install/setup.bash
exec "$@"

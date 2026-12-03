#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
source "${UGV_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source .venv/bin/activate
source ugv_ros2_ws/install/local_setup.bash
export QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=${UGV_TEST_DOMAIN:-41}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
export PYTHONPATH="$root/ugv_ros2_ws/src/ugv_ground_station:$root/ugv_ros2_ws/src/ugv_control:$PYTHONPATH"
python -m unittest discover -v -s ugv_ros2_ws/src/ugv_control/test
python -m unittest discover -v -s ugv_ros2_ws/src/ugv_ground_station/test

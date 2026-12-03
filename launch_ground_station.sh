#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$(realpath "$0")")" && pwd)
config=${UGV_STATION_CONFIG:-"${XDG_CONFIG_HOME:-$HOME/.config}/ugv-ground-station/environment"}
if [[ -f "$config" ]]; then source "$config"; fi
source "${UGV_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source "$root/.venv/bin/activate"
source "$root/ugv_ros2_ws/install/local_setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}
exec ros2 run ugv_ground_station ground_station "$@"

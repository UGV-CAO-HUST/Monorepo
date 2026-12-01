#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root/ugv_firmware"
python3 fetch_dependencies.py
deps="$PWD/.pio/telemetry-deps"
build="$deps/actuator-microros"
mkdir -p "$build/src"
cp "$deps/microros/src/micro_ros_arduino.h" "$build/src/"
cp -R "$deps/microros/extras" "$build/"
# Only mount the scratch build directory writable. The builder cleans its src/.
docker run --rm -v "$build:/project" \
  -v "$root/ugv_ros2_ws/src/ugv_interfaces:/project/extras/library_generation/extra_packages/ugv_interfaces:ro" \
  -e MICROROS_LIBRARY_FOLDER=extras microros/micro_ros_static_library_builder:jazzy -p kakutef7-m7
test -s "$build/src/ugv_interfaces/msg/actuator_command.h"
test -s "$build/src/cortex-m7/fpv5-sp-d16-hardfp/libmicroros.a"

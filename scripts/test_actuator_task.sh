#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../ugv_firmware"
binary=$(mktemp)
trap 'rm -f "$binary"' EXIT
build_and_run() {
    local test=$1
    shift
    cc -std=c11 -DUGV_ROVER -Itest/host -Iinclude "$@" \
        "test/host/$test" src/rover_actuator.c -lm -o "$binary"
    "$binary"
}
build_and_run actuator_test.c
# Short dwell times exercise the armed code path in the host test.
build_and_run actuator_test.c -DACTUATOR_CALIBRATED=1 -DESC_ARM_MS=10 -DESC_DIRECTION_HOLD_MS=10
# Reverse engagement with the rover build's timing, double-tap and direct ESC modes.
build_and_run reverse_test.c -DACTUATOR_CALIBRATED=1 -DESC_ARM_MS=1000 -DESC_DIRECTION_HOLD_MS=1000
build_and_run reverse_test.c -DACTUATOR_CALIBRATED=1 -DESC_ARM_MS=1000 -DESC_DIRECTION_HOLD_MS=1000 -DESC_REVERSE_DOUBLE_TAP=0
build_and_run reverse_test.c
echo "Actuator task passed locked, simulated-calibration and reverse-engagement tests"

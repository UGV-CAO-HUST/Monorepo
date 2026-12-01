#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../ugv_firmware"
binary=$(mktemp)
trap 'rm -f "$binary"' EXIT
build_and_run() {
    cc -std=c11 -DUGV_ROVER -Itest/host -Iinclude "$@" \
        test/host/actuator_test.c src/rover_actuator.c -lm -o "$binary"
    "$binary"
}
build_and_run
# Synthetic endpoints exercise the armed code path only in this host test.
build_and_run -DACTUATOR_CALIBRATED=1 -DESC_MAX_FORWARD_PWM_US=1700 \
    -DESC_MAX_REVERSE_PWM_US=1300 -DESC_ARM_MS=10 -DESC_DIRECTION_HOLD_MS=10
echo "Actuator task passed both locked and simulated-calibration tests"

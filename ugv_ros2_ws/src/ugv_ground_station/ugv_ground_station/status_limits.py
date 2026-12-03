"""Actuator status freshness limits shared by the ROS and standalone (DDS) builds."""
# Matches ACTUATOR_COMMAND_STAMP_TOLERANCE_MS in the firmware and the Pi controller's tolerance.
STATUS_TIMEOUT_MS = 800
STATUS_STAMP_TOLERANCE_NS = STATUS_TIMEOUT_MS * 1_000_000
STATUS_TIMEOUT_S = STATUS_TIMEOUT_MS / 1000

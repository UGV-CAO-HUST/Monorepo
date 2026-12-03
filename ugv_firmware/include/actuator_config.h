#pragma once

/* TIM4 neutral outputs and steering endpoints documented in wiring.md/devlog.md.
 * Commission the installed ESC and confirm left/right before enabling motion. */
#define ESC_MAX_REVERSE_PWM_US 1000
#define ESC_NEUTRAL_PWM_US 1500
#define ESC_MAX_FORWARD_PWM_US 2000
#define SERVO_CENTER_PWM_US 1400
#define SERVO_MAX_LEFT_PWM_US 1650
#define SERVO_MAX_RIGHT_PWM_US 1150
#ifndef ACTUATOR_CALIBRATED
#define ACTUATOR_CALIBRATED 0
#endif
#if ACTUATOR_CALIBRATED
#if !defined(ESC_ARM_MS) || !defined(ESC_DIRECTION_HOLD_MS)
#error "Supply neutral arming dwell and direction-change dwell"
#endif
#else
#define ESC_ARM_MS 1000
#define ESC_DIRECTION_HOLD_MS 1000
#endif
/* Reverse engagement for Forward/Brake/Reverse ESCs ("double-click" reverse, as on the
 * installed ESC and the legacy actuator_control.c driver): after forward motion the first
 * reverse pulse only brakes. With ESC_REVERSE_DOUBLE_TAP=1 the MCU sends a brake pulse for
 * ESC_BRAKE_MS, holds neutral for ESC_REVERSE_NEUTRAL_MS, then drives in reverse. Reverse
 * stays engaged until the next forward pulse. Set 0 for ESCs in direct Forward/Reverse mode. */
#ifndef ESC_REVERSE_DOUBLE_TAP
#define ESC_REVERSE_DOUBLE_TAP 1
#endif
#ifndef ESC_BRAKE_PWM_US
#define ESC_BRAKE_PWM_US ESC_MAX_REVERSE_PWM_US
#endif
#ifndef ESC_BRAKE_MS
#define ESC_BRAKE_MS 300
#endif
#ifndef ESC_REVERSE_NEUTRAL_MS
#define ESC_REVERSE_NEUTRAL_MS 300
#endif
#define ACTUATOR_FORWARD_LIMIT 1.00f
#define ACTUATOR_REVERSE_LIMIT 1.00f
#define ACTUATOR_STEERING_LIMIT 1.00f
#define ACTUATOR_THROTTLE_SLEW 0.50f
#define ACTUATOR_STEERING_SLEW 2.0f
#define ACTUATOR_WATCHDOG_MS 200
#define ACTUATOR_COMMAND_STAMP_TOLERANCE_MS 800
#define ACTUATOR_CONTROL_HZ 100
#define ACTUATOR_STATUS_HZ 10

_Static_assert(ACTUATOR_FORWARD_LIMIT >= 0 && ACTUATOR_FORWARD_LIMIT <= 1 &&
               ACTUATOR_REVERSE_LIMIT >= 0 && ACTUATOR_REVERSE_LIMIT <= 1 &&
               ACTUATOR_STEERING_LIMIT >= 0 && ACTUATOR_STEERING_LIMIT <= 1,
               "Normalized actuator limits must lie within [0, 1]");
_Static_assert(ESC_BRAKE_PWM_US >= ESC_MAX_REVERSE_PWM_US && ESC_BRAKE_PWM_US < ESC_NEUTRAL_PWM_US &&
               ESC_BRAKE_MS > 0 && ESC_REVERSE_NEUTRAL_MS > 0, "Invalid reverse engagement profile");
_Static_assert(ACTUATOR_THROTTLE_SLEW > 0 && ACTUATOR_STEERING_SLEW > 0,
               "Actuator slew rates must be positive");

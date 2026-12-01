#pragma once

/* TIM4 neutral outputs and steering endpoints documented in wiring.md/devlog.md.
 * Commission the installed ESC and confirm left/right before enabling motion. */
#define ESC_NEUTRAL_PWM_US 1500
#define SERVO_CENTER_PWM_US 1400
#define SERVO_MAX_LEFT_PWM_US 1650
#define SERVO_MAX_RIGHT_PWM_US 1150
#ifndef ACTUATOR_CALIBRATED
#define ACTUATOR_CALIBRATED 0
#endif
#if ACTUATOR_CALIBRATED
#if !defined(ESC_MAX_FORWARD_PWM_US) || !defined(ESC_MAX_REVERSE_PWM_US) || !defined(ESC_ARM_MS) || !defined(ESC_DIRECTION_HOLD_MS)
#error "Supply measured ESC endpoints, neutral arming dwell and direction-change dwell"
#endif
#else
#define ESC_MAX_FORWARD_PWM_US ESC_NEUTRAL_PWM_US
#define ESC_MAX_REVERSE_PWM_US ESC_NEUTRAL_PWM_US
#define ESC_ARM_MS 1000
#define ESC_DIRECTION_HOLD_MS 1000
#endif
#define ACTUATOR_FORWARD_LIMIT 0.20f
#define ACTUATOR_REVERSE_LIMIT 0.00f
#define ACTUATOR_STEERING_LIMIT 0.50f
#define ACTUATOR_THROTTLE_SLEW 0.50f
#define ACTUATOR_STEERING_SLEW 2.0f
#define ACTUATOR_WATCHDOG_MS 200
#define ACTUATOR_CONTROL_HZ 100
#define ACTUATOR_STATUS_HZ 10

_Static_assert(ACTUATOR_FORWARD_LIMIT >= 0 && ACTUATOR_FORWARD_LIMIT <= 1 &&
               ACTUATOR_REVERSE_LIMIT >= 0 && ACTUATOR_REVERSE_LIMIT <= 1 &&
               ACTUATOR_STEERING_LIMIT >= 0 && ACTUATOR_STEERING_LIMIT <= 1,
               "Normalized actuator limits must lie within [0, 1]");
_Static_assert(ACTUATOR_THROTTLE_SLEW > 0 && ACTUATOR_STEERING_SLEW > 0,
               "Actuator slew rates must be positive");

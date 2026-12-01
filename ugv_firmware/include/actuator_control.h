#ifndef ACTUATOR_CONTROL_H
#define ACTUATOR_CONTROL_H

#include "FreeRTOS.h"

/* Start neutral PWM and create the actuator task before starting the scheduler. */
BaseType_t actuator_init(void);

/* Call from a FreeRTOS task. Refresh within 500 ms to maintain the command.
 * ESC takes 1000–2000 us (1500 us neutral). Invalid PWM returns pdFAIL
 * and requests neutral on both channels. Steering takes signed whole degrees
 * (0 centered) and saturates at the calibrated limits of +/-22.85 degrees.
 */
BaseType_t actuator_teleop(int esc_pwm_us, int servo_angle_deg);

#endif

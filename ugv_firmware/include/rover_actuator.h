#pragma once
#include "FreeRTOS.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float throttle, steering;
    uint16_t esc_us, servo_us;
    bool armed, stopped, watchdog;
} RoverStatus;

BaseType_t rover_actuator_init(void);
void rover_submit(float throttle, float steering, bool enabled, bool stop, bool reset,
                  bool fresh, TickType_t remaining);
RoverStatus rover_status(void);
void rover_disconnect(void);
int actuator_pwm_start(void);
void actuator_pwm_write(uint16_t esc, uint16_t servo);

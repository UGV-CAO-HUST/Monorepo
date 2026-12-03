/* Exercise the production task, driving the scheduler from its delay hook. */
#include "actuator_config.h"
#include "rover_actuator.h"
#include "task.h"
#include <assert.h>
#include <math.h>
#include <stdlib.h>

static TickType_t tick;
static void (*task_entry)(void *);
static uint16_t esc, servo;

TickType_t xTaskGetTickCount(void) { return tick; }
int actuator_pwm_start(void) { return 1; }
void actuator_pwm_write(uint16_t t, uint16_t s) { esc = t; servo = s; }
BaseType_t xTaskCreate(void (*task)(void *), const char *name, unsigned stack,
                       void *arg, unsigned priority, void *handle)
{
    task_entry = task;
    return pdPASS;
}

static void submit(float t, float s, bool enabled, bool stop, bool reset)
{
    rover_submit(t, s, enabled, stop, reset, true, ACTUATOR_WATCHDOG_MS);
}

static void neutral(void)
{
    assert(esc == ESC_NEUTRAL_PWM_US && servo == SERVO_CENTER_PWM_US);
    assert(!rover_status().armed);
}

void vTaskDelayUntil(TickType_t *wake, TickType_t step)
{
    RoverStatus state = rover_status();
    assert(esc == state.esc_us && servo == state.servo_us);
    if (!ACTUATOR_CALIBRATED) neutral();
    switch (tick) {
    case 0:
        neutral();
        assert(state.watchdog);
        break;
    case 20:
        assert(state.armed == ACTUATOR_CALIBRATED);
        break;
    case 100:
        if (ACTUATOR_CALIBRATED) {
            assert(esc > ESC_NEUTRAL_PWM_US && servo > SERVO_CENTER_PWM_US);
            assert(state.throttle <= ACTUATOR_THROTTLE_SLEW * .1f);
        }
        break;
    case 310:
        neutral();
        assert(state.watchdog);
        break;
    case 330:
        neutral(); /* Non-neutral packet cannot rearm after timeout. */
        break;
    case 360:
        neutral();
        assert(state.stopped);
        break;
    case 380:
        neutral();
        assert(state.stopped); /* Enabled reset refused. */
        break;
    case 400:
        neutral();
        assert(!state.stopped);
        break;
    case 430:
        neutral();
        assert(state.watchdog); /* Invalid value. */
        break;
    case 2600:
        if (ACTUATOR_CALIBRATED) {
            assert(state.armed);
            assert(esc == ESC_MAX_FORWARD_PWM_US);
            assert(servo == SERVO_MAX_RIGHT_PWM_US);
        }
        exit(0);
    }
    *wake += step;
    tick = *wake;
    if (tick <= 20 || tick == 340 || tick == 410) submit(0,0,true,false,false);
    if ((tick > 20 && tick <= 110) || tick == 320) submit(1,1,true,false,false);
    if (tick == 350) submit(1,1,true,true,false);
    if (tick == 370) submit(0,0,true,false,true);
    if (tick == 390) submit(0,0,false,false,true);
    if (tick == 420) submit(NAN,0,true,false,false);
    if (tick == 440) submit(0,0,true,false,false);
    if (tick >= 450) submit(1,-1,true,false,false);
}

int main(void)
{
    assert(rover_actuator_init() == pdPASS);
    task_entry(NULL);
    return 1;
}

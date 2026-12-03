/* Reverse engagement for Forward/Brake/Reverse ESCs: brake pulse, neutral, then reverse. */
#include "actuator_config.h"
#include "rover_actuator.h"
#include "task.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

#define END 16000
static TickType_t tick;
static void (*task_entry)(void *);
static uint16_t esc, servo, trace[END / 10 + 1];
static float applied[END / 10 + 1];      /* normalized throttle reported in status */

TickType_t xTaskGetTickCount(void) { return tick; }
int actuator_pwm_start(void) { return 1; }
void actuator_pwm_write(uint16_t t, uint16_t s) { esc = t; servo = s; }
BaseType_t xTaskCreate(void (*task)(void *), const char *name, unsigned stack,
                       void *arg, unsigned priority, void *handle)
{
    task_entry = task;
    return pdPASS;
}

/* Operator demand over time (ms). */
static float demand(TickType_t t)
{
    if (t < 1200) return 0;          /* arm at neutral */
    if (t < 3000) return -1;         /* reverse from rest after power-up */
    if (t < 3500) return 0;
    if (t < 6500) return 1;          /* forward */
    if (t < 11000) return -1;        /* reverse straight after forward */
    if (t < 13000) return 0;         /* release */
    return -1;                       /* reverse again: no forward since, no brake */
}

static int first(TickType_t from, TickType_t to, int (*match)(int))
{
    for (TickType_t t = from; t <= to; t += 10) if (match((int)(t / 10))) return (int)t;
    return -1;
}
/* A brake pulse is a reverse-side pulse while the applied throttle is still zero. */
static int is_brake(int i) { return trace[i] == ESC_BRAKE_PWM_US && applied[i] == 0; }
static int is_reverse(int i) { return trace[i] < ESC_NEUTRAL_PWM_US && applied[i] < 0; }
static int is_forward(int i) { return trace[i] > ESC_NEUTRAL_PWM_US; }

static void check(void)
{
#if ACTUATOR_CALIBRATED && ESC_REVERSE_DOUBLE_TAP
    /* 1. From rest: brake for ESC_BRAKE_MS, neutral for ESC_REVERSE_NEUTRAL_MS, then reverse. */
    int b = first(1200, 3000, is_brake), r = first(1200, 3000, is_reverse);
    assert(b >= 1200 && b <= 1220);
    for (int t = b; t < b + ESC_BRAKE_MS; t += 10) assert(trace[t / 10] == ESC_BRAKE_PWM_US);
    for (int t = b + ESC_BRAKE_MS + 10; t < b + ESC_BRAKE_MS + ESC_REVERSE_NEUTRAL_MS; t += 10)
        assert(trace[t / 10] == ESC_NEUTRAL_PWM_US && applied[t / 10] == 0);
    assert(r > b + ESC_BRAKE_MS + ESC_REVERSE_NEUTRAL_MS - 20 && r < b + ESC_BRAKE_MS + ESC_REVERSE_NEUTRAL_MS + 40);
    /* 2. Forward after reverse needs no brake pulse. */
    int f = first(3500, 6500, is_forward);
    assert(f > 0 && first(3500, 6500, is_brake) < 0);
    /* 3. Reverse after forward: slow to neutral, dwell, brake, neutral, reverse. */
    int b2 = first(6500, 11000, is_brake), r2 = first(6500, 11000, is_reverse);
    assert(b2 > 6500 && r2 > b2 + ESC_BRAKE_MS + ESC_REVERSE_NEUTRAL_MS - 20);
    for (int t = 6500; t < b2; t += 10) assert(trace[t / 10] >= ESC_NEUTRAL_PWM_US);
    assert(is_reverse(10900 / 10));
    /* 4. Reverse again without forward in between: straight to reverse. */
    assert(first(13000, END - 10, is_brake) < 0);
    int r3 = first(13000, END - 10, is_reverse);
    assert(r3 >= 13000 && r3 <= 13030);
    printf("reverse engagement: brake at %d ms, reverse at %d ms; after forward brake at %d, reverse at %d\n",
           b, r, b2, r2);
#else
    /* Direct reverse (or locked build): no brake pulse is ever emitted. */
    assert(first(0, END - 10, is_brake) < 0);
#endif
}

void vTaskDelayUntil(TickType_t *wake, TickType_t step)
{
    trace[tick / 10] = esc;
    applied[tick / 10] = rover_status().throttle;
    if (tick >= END) {
        check();
        exit(0);
    }
    *wake += step;
    tick = *wake;
    rover_submit(demand(tick), 0, true, false, false, true, ACTUATOR_WATCHDOG_MS);
}

int main(void)
{
    assert(rover_actuator_init() == pdPASS);
    task_entry(NULL);
    return 1;
}

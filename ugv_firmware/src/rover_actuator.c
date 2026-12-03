#ifdef UGV_ROVER
#include "rover_actuator.h"
#include "actuator_config.h"
#include "task.h"
#include <math.h>

_Static_assert(ACTUATOR_CONTROL_HZ > 0 && 1000 % ACTUATOR_CONTROL_HZ == 0, "Invalid task period");
_Static_assert(ESC_MAX_FORWARD_PWM_US >= ESC_NEUTRAL_PWM_US &&
               ESC_MAX_FORWARD_PWM_US < 20000 && ESC_MAX_REVERSE_PWM_US > 0 &&
               ESC_MAX_REVERSE_PWM_US <= ESC_NEUTRAL_PWM_US, "Invalid ESC calibration");
_Static_assert(!ACTUATOR_CALIBRATED || (ESC_MAX_FORWARD_PWM_US > ESC_NEUTRAL_PWM_US &&
               ESC_ARM_MS > 0 && ESC_DIRECTION_HOLD_MS > 0), "Invalid ESC arming profile");

static RoverStatus state = {.esc_us = ESC_NEUTRAL_PWM_US, .servo_us = SERVO_CENTER_PWM_US,
                            .watchdog = true};
static float target_throttle, target_steering;
static TickType_t received, lifetime, neutral_since;
static int last_direction;
static bool enabled, force_neutral = true;
/* Reverse engagement (ESC_REVERSE_DOUBLE_TAP): 0 idle, 1 brake pulse, 2 neutral hold. */
static int engage_phase;
static TickType_t engage_since;
static bool reverse_engaged = !ESC_REVERSE_DOUBLE_TAP;

static void disable(void)
{
    enabled = false;
    state.armed = false;
    force_neutral = true;
    target_throttle = target_steering = 0;
}

void rover_disconnect(void)
{
    taskENTER_CRITICAL();
    disable();
    state.watchdog = true;
    taskEXIT_CRITICAL();
}

void rover_submit(float t, float s, bool enable, bool stop, bool reset, bool fresh,
                  TickType_t remaining)
{
    taskENTER_CRITICAL();
    TickType_t now = xTaskGetTickCount();
    if (stop) state.stopped = true;
    if (now - received >= lifetime) disable();
    if (!fresh || !remaining || !isfinite(t) || !isfinite(s) || fabsf(t)>1 || fabsf(s)>1) {
        disable();
        state.watchdog = true;
    } else {
        received = now;
        lifetime = remaining;
        state.watchdog = false;
        if (!stop && reset && !enable && t == 0 && s == 0) state.stopped = false;
        if (state.stopped || !enable || reset || !ACTUATOR_CALIBRATED) {
            disable();
        } else if (state.armed || (t == 0 && s == 0 && !force_neutral)) {
            enabled = true;
            target_throttle = fminf(ACTUATOR_FORWARD_LIMIT, fmaxf(-ACTUATOR_REVERSE_LIMIT,t));
            target_steering = fminf(ACTUATOR_STEERING_LIMIT, fmaxf(-ACTUATOR_STEERING_LIMIT,s));
        } else {
            disable();
        }
    }
    taskEXIT_CRITICAL();
}

RoverStatus rover_status(void)
{
    taskENTER_CRITICAL();
    RoverStatus copy = state;
    taskEXIT_CRITICAL();
    return copy;
}

static float slew(float value, float target, float rate)
{
    float step = rate / ACTUATOR_CONTROL_HZ;
    return value + fminf(step, fmaxf(-step, target - value));
}

static uint16_t pulse(float value, int center, int positive, int negative)
{
    float span = value >= 0 ? positive - center : center - negative;
    return (uint16_t)(center + span * value + 0.5f);
}

static void actuator_task(void *unused)
{
    (void)unused;
    TickType_t wake = xTaskGetTickCount(), boot = wake;
    for (;;) {
        taskENTER_CRITICAL();
        TickType_t now = xTaskGetTickCount();
        bool had_throttle = state.throttle != 0;
        if (now - received >= lifetime) {
            state.watchdog = true;
            disable();
        }
        uint16_t engage_pulse = 0;
        if (force_neutral || !enabled || now - boot < pdMS_TO_TICKS(ESC_ARM_MS)) {
            state.throttle = state.steering = 0;
            state.armed = false;
            force_neutral = false;
            engage_phase = 0;
        } else {
            state.armed = true;
            int direction = (target_throttle > 0) - (target_throttle < 0);
            bool reversing = direction && last_direction && direction != last_direction;
            float target = reversing ? 0 : target_throttle;
            if (direction >= 0) engage_phase = 0;              /* request withdrawn */
            if (target < 0 && !reverse_engaged && state.throttle == 0) {
                /* Fwd/Brake/Rev ESC: brake pulse, neutral, then reverse is accepted. */
                if (engage_phase == 0) {
                    engage_phase = 1;
                    engage_since = now;
                } else if (engage_phase == 1 && now - engage_since >= pdMS_TO_TICKS(ESC_BRAKE_MS)) {
                    engage_phase = 2;
                    engage_since = now;
                } else if (engage_phase == 2 && now - engage_since >= pdMS_TO_TICKS(ESC_REVERSE_NEUTRAL_MS)) {
                    engage_phase = 0;
                    reverse_engaged = true;
                }
                if (!reverse_engaged) {
                    target = 0;
                    if (engage_phase == 1) engage_pulse = ESC_BRAKE_PWM_US;
                }
            }
            state.throttle = slew(state.throttle, target, ACTUATOR_THROTTLE_SLEW);
            state.steering = slew(state.steering, target_steering, ACTUATOR_STEERING_SLEW);
            if (state.throttle > 0) reverse_engaged = !ESC_REVERSE_DOUBLE_TAP;
        }
        if (state.throttle != 0) {
            last_direction = state.throttle > 0 ? 1 : -1;
        } else if (had_throttle) {
            neutral_since = now;
        } else if (now - neutral_since >= pdMS_TO_TICKS(ESC_DIRECTION_HOLD_MS)) {
            last_direction = 0;
        }
        state.esc_us = pulse(state.throttle, ESC_NEUTRAL_PWM_US, ESC_MAX_FORWARD_PWM_US, ESC_MAX_REVERSE_PWM_US);
        if (engage_pulse) state.esc_us = engage_pulse;
        state.servo_us = pulse(state.steering, SERVO_CENTER_PWM_US, SERVO_MAX_LEFT_PWM_US, SERVO_MAX_RIGHT_PWM_US);
        actuator_pwm_write(state.esc_us, state.servo_us);
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000 / ACTUATOR_CONTROL_HZ));
    }
}

BaseType_t rover_actuator_init(void)
{
    if (!actuator_pwm_start()) return pdFAIL;
    return xTaskCreate(actuator_task, "Actuator", 512, NULL, tskIDLE_PRIORITY + 3, NULL);
}
#endif

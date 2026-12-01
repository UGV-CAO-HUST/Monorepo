#include "actuator_control.h"
#include "stm32h7xx_hal.h"
#include "task.h"
#include "queue.h"
#ifdef UGV_ROVER
#include "actuator_config.h"
#include "rover_actuator.h"
#endif

#define ACTUATOR_TASK_STACK_WORDS 384U
#define ACTUATOR_TASK_PRIORITY (tskIDLE_PRIORITY + 2U)
#define ACTUATOR_COMMAND_TIMEOUT_MS 500U
#define ACTUATOR_TASK_PERIOD_MS 10U
#define PWM_PERIOD_US 20000U
#define PWM_SERVO_CHANNEL TIM_CHANNEL_1 /* TIM4_CH1: PB6, AF2 */
#define PWM_ESC_CHANNEL   TIM_CHANNEL_2 /* TIM4_CH2: PB7, AF2 */
#define ESC_MIN_US 1000
#define ESC_NEUTRAL_US 1500
#define ESC_MAX_US 2000
#define STEERING_MIN_US 1150U
#define STEERING_NEUTRAL_US 1400U
#define STEERING_MAX_US 1650U
#define STEERING_MAX_ANGLE_DEG 22.85f
#define ESC_REVERSAL_HOLD_MS 300U
#define ESC_SLEW_STEP_US 10U

typedef struct {
    uint16_t esc_us;
    uint16_t steering_us;
    TickType_t submitted_at;
    BaseType_t valid;
} ActuatorCommand;

typedef enum {
    ESC_DRIVING,
    ESC_BRAKING,
    ESC_NEUTRAL_HOLD
} EscPhase;

static TIM_HandleTypeDef htim4;
#ifndef UGV_ROVER
static QueueHandle_t command_queue;
#endif

static HAL_StatusTypeDef pwm_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    RCC_ClkInitTypeDef clock_config = {0};
    uint32_t flash_latency;
    HAL_RCC_GetClockConfig(&clock_config, &flash_latency);

    uint32_t timer_clock_hz = HAL_RCC_GetPCLK1Freq();
    if (clock_config.APB1CLKDivider != RCC_HCLK_DIV1) timer_clock_hz *= 2U;
    if ((timer_clock_hz % 1000000U) != 0U) return HAL_ERROR;

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOB, &gpio);

    htim4.Instance = TIM4;
    htim4.Init.Prescaler = (timer_clock_hz / 1000000U) - 1U;
    htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim4.Init.Period = PWM_PERIOD_US - 1U;
    htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_StatusTypeDef status = HAL_TIM_PWM_Init(&htim4);
    if (status != HAL_OK) return status;

    TIM_OC_InitTypeDef channel_config = {0};
    channel_config.OCMode = TIM_OCMODE_PWM1;
    channel_config.OCPolarity = TIM_OCPOLARITY_HIGH;
    channel_config.OCFastMode = TIM_OCFAST_DISABLE;
#ifdef UGV_ROVER
    channel_config.Pulse = SERVO_CENTER_PWM_US;
#else
    channel_config.Pulse = STEERING_NEUTRAL_US;
#endif
    status = HAL_TIM_PWM_ConfigChannel(&htim4, &channel_config, PWM_SERVO_CHANNEL);
    if (status != HAL_OK) return status;
#ifdef UGV_ROVER
    channel_config.Pulse = ESC_NEUTRAL_PWM_US;
#else
    channel_config.Pulse = ESC_NEUTRAL_US;
#endif
    status = HAL_TIM_PWM_ConfigChannel(&htim4, &channel_config, PWM_ESC_CHANNEL);
    if (status != HAL_OK) return status;

    status = HAL_TIM_PWM_Start(&htim4, PWM_SERVO_CHANNEL);
    if (status != HAL_OK) return status;
    return HAL_TIM_PWM_Start(&htim4, PWM_ESC_CHANNEL);
}

#ifdef UGV_ROVER
int actuator_pwm_start(void)
{
    return pwm_init() == HAL_OK;
}

void actuator_pwm_write(uint16_t esc, uint16_t servo)
{
    __HAL_TIM_SET_COMPARE(&htim4, PWM_ESC_CHANNEL, esc);
    __HAL_TIM_SET_COMPARE(&htim4, PWM_SERVO_CHANNEL, servo);
}
#else
static uint16_t steering_angle_to_pulse(int angle_deg)
{
    if (angle_deg <= -STEERING_MAX_ANGLE_DEG) return STEERING_MIN_US;
    if (angle_deg >= STEERING_MAX_ANGLE_DEG) return STEERING_MAX_US;

    return (uint16_t)(STEERING_NEUTRAL_US +
                      angle_deg * (STEERING_MAX_US - STEERING_NEUTRAL_US) /
                          STEERING_MAX_ANGLE_DEG + 0.5f);
}

static int8_t esc_direction(uint16_t pulse_us)
{
    return (pulse_us > ESC_NEUTRAL_US) ? 1 :
           (pulse_us < ESC_NEUTRAL_US) ? -1 : 0;
}

static uint16_t slew_toward(uint16_t current, uint16_t target)
{
    if (current < target) {
        uint32_t next = (uint32_t)current + ESC_SLEW_STEP_US;
        return (next > target) ? target : (uint16_t)next;
    }
    if (current > target) {
        return (current - target > ESC_SLEW_STEP_US)
                   ? (uint16_t)(current - ESC_SLEW_STEP_US) : target;
    }
    return current;
}

static void actuator_task(void *argument)
{
    (void)argument;
    ActuatorCommand desired = {0};
    TickType_t last_update = xTaskGetTickCount();
    TickType_t phase_started_at = 0U;
    EscPhase phase = ESC_DRIVING;
    uint16_t applied_esc_us = ESC_NEUTRAL_US;

    for (;;) {
        (void)xQueueReceive(command_queue, &desired, 0U);
        TickType_t now = xTaskGetTickCount();
        uint16_t steering_us = STEERING_NEUTRAL_US;

        if (!desired.valid ||
            (TickType_t)(now - desired.submitted_at) >=
                pdMS_TO_TICKS(ACTUATOR_COMMAND_TIMEOUT_MS)) {
            desired.valid = pdFALSE;
            applied_esc_us = ESC_NEUTRAL_US;
            phase = ESC_DRIVING;
        } else {
            steering_us = desired.steering_us;

            /* Brake in the opposite direction, then hold neutral before driving. */
            if (phase != ESC_DRIVING &&
                (TickType_t)(now - phase_started_at) >=
                    pdMS_TO_TICKS(ESC_REVERSAL_HOLD_MS)) {
                if (phase == ESC_BRAKING) {
                    applied_esc_us = ESC_NEUTRAL_US;
                    phase = ESC_NEUTRAL_HOLD;
                    phase_started_at = now;
                } else {
                    phase = ESC_DRIVING;
                }
            }

            if (phase == ESC_DRIVING) {
                int8_t current_direction = esc_direction(applied_esc_us);
                int8_t target_direction = esc_direction(desired.esc_us);
                if (current_direction * target_direction < 0) {
                    applied_esc_us = current_direction < 0 ? ESC_MAX_US : ESC_MIN_US;
                    phase = ESC_BRAKING;
                    phase_started_at = now;
                } else {
                    applied_esc_us = slew_toward(applied_esc_us, desired.esc_us);
                }
            }
        }

        __HAL_TIM_SET_COMPARE(&htim4, PWM_ESC_CHANNEL, applied_esc_us);
        __HAL_TIM_SET_COMPARE(&htim4, PWM_SERVO_CHANNEL, steering_us);
        vTaskDelayUntil(&last_update, pdMS_TO_TICKS(ACTUATOR_TASK_PERIOD_MS));
    }
}

BaseType_t actuator_init(void)
{
    if (command_queue != NULL) return pdFAIL;
    command_queue = xQueueCreate(1U, sizeof(ActuatorCommand));
    if (command_queue == NULL) return pdFAIL;

    if (pwm_init() != HAL_OK ||
        xTaskCreate(actuator_task, "Actuator", ACTUATOR_TASK_STACK_WORDS, NULL,
                    ACTUATOR_TASK_PRIORITY, NULL) != pdPASS) {
        vQueueDelete(command_queue);
        command_queue = NULL;
        return pdFAIL;
    }
    return pdPASS;
}

BaseType_t actuator_teleop(int esc_pwm_us, int servo_angle_deg)
{
    if (command_queue == NULL) return pdFAIL;

    ActuatorCommand command = {0};
    command.submitted_at = xTaskGetTickCount();
    command.valid = esc_pwm_us >= ESC_MIN_US && esc_pwm_us <= ESC_MAX_US;
    if (command.valid) {
        command.esc_us = (uint16_t)esc_pwm_us;
        command.steering_us = steering_angle_to_pulse(servo_angle_deg);
    }

    xQueueOverwrite(command_queue, &command);
    return command.valid ? pdPASS : pdFAIL;
}
#endif

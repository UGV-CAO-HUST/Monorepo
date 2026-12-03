#include "stm32h7xx_hal.h"
#include "imu.h"
#include "actuator_control.h"
#ifdef UGV_ROVER
#include "rover_actuator.h"
#endif
#include "task.h"

extern void xPortSysTickHandler(void);
#ifdef UGV_TELEMETRY
BaseType_t start_telemetry(void);
#endif

void Error_Handler(void)
{
    __disable_irq();
    for (;;) {}
}

void vApplicationMallocFailedHook(void)
{
    Error_Handler();
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task;
    (void)task_name;
    Error_Handler();
}

/* HAL timeouts still use HAL_GetTick() after FreeRTOS takes over SysTick. */
void SysTick_Handler(void)
{
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xPortSysTickHandler();
    }
}

int main(void)
{
    HAL_Init();

#ifdef UGV_TELEMETRY
    #ifdef UGV_ROVER
    if (rover_actuator_init() != pdPASS) Error_Handler();
    #endif
    if (start_telemetry() != pdPASS) Error_Handler();
#else
    if (actuator_init() != pdPASS) Error_Handler();
    if (imu_init() != pdPASS) Error_Handler();
#endif

    vTaskStartScheduler();
    Error_Handler(); /* Reached only if the scheduler could not start. */
}

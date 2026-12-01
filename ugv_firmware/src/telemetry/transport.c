#include "transport.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx_hal.h"
#include "tusb.h"
#include <rmw_microros/rmw_microros.h>
#include <time.h>
#include <stddef.h>

_Static_assert(sizeof(time_t) == 8 && offsetof(struct timespec, tv_nsec) == 8,
               "Time ABI must match the Jazzy Cortex-M7 archive");

void OTG_FS_IRQHandler(void) { tud_int_handler(0); }

static void usb_task(void *unused)
{
    (void)unused;
    for (;;) tud_task();
}

bool usb_serial_start(void)
{
    RCC_OscInitTypeDef osc = {.OscillatorType = RCC_OSCILLATORTYPE_HSI48,
                              .HSI48State = RCC_HSI48_ON};
    RCC_PeriphCLKInitTypeDef clocks = {.PeriphClockSelection = RCC_PERIPHCLK_USB,
                                       .UsbClockSelection = RCC_USBCLKSOURCE_HSI48};
    if (HAL_RCC_OscConfig(&osc) != HAL_OK || HAL_RCCEx_PeriphCLKConfig(&clocks) != HAL_OK)
        return false;
    __HAL_RCC_CRS_CLK_ENABLE();
    RCC_CRSInitTypeDef crs = {.Source = RCC_CRS_SYNC_SOURCE_USB2,
        .ReloadValue = 47999, .ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT,
        .HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT};
    HAL_RCCEx_CRSConfig(&crs);
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef pins = {.Pin = GPIO_PIN_11 | GPIO_PIN_12, .Mode = GPIO_MODE_AF_PP,
        .Speed = GPIO_SPEED_FREQ_HIGH, .Alternate = GPIO_AF10_OTG2_HS};
    HAL_GPIO_Init(GPIOA, &pins);
    HAL_PWREx_EnableUSBVoltageDetector();
    __HAL_RCC_USB2_OTG_FS_CLK_ENABLE();
    USB_OTG_FS->GCCFG &= ~USB_OTG_GCCFG_VBDEN;
    USB_OTG_FS->GOTGCTL |= USB_OTG_GOTGCTL_BVALOEN | USB_OTG_GOTGCTL_BVALOVAL;
    HAL_NVIC_SetPriority(OTG_FS_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
    return tud_init(0) && xTaskCreate(usb_task, "USB", 768, NULL, 4, NULL) == pdPASS;
}

static bool serial_open(struct uxrCustomTransport *transport)
{
    (void)transport;
    return tud_mounted();
}
static bool serial_close(struct uxrCustomTransport *transport)
{
    (void)transport;
    return true;
}
static size_t serial_read(struct uxrCustomTransport *transport, uint8_t *buf,
                          size_t length, int timeout, uint8_t *error)
{
    (void)transport;
    TickType_t start = xTaskGetTickCount();
    while (tud_mounted()) {
        size_t n = tud_cdc_read(buf, length);
        if (n || timeout <= 0 || xTaskGetTickCount() - start >= pdMS_TO_TICKS(timeout))
            return n;
        vTaskDelay(1);
    }
    *error = 1;
    return 0;
}
static size_t serial_write(struct uxrCustomTransport *transport, const uint8_t *buf,
                           size_t length, uint8_t *error)
{
    (void)transport;
    size_t sent = 0;
    TickType_t start = xTaskGetTickCount();
    while (sent < length && tud_mounted() && xTaskGetTickCount() - start < pdMS_TO_TICKS(50)) {
        /* Some hosts leave DTR low, which makes TinyUSB's FIFO overwritable. */
        size_t available = tud_cdc_write_available();
        size_t remaining = length - sent;
        if (available)
            sent += tud_cdc_write(buf + sent, remaining < available ? remaining : available);
        tud_cdc_write_flush();
        if (sent < length) vTaskDelay(1);
    }
    if (sent != length) *error = 1;
    return sent;
}
bool register_ros_transport(void)
{
    return rmw_uros_set_custom_transport(true, NULL, serial_open, serial_close,
                                         serial_write, serial_read) == RMW_RET_OK;
}

/* XRCE uses this monotonic clock for timeouts and Agent time synchronization. */
int clock_gettime(clockid_t id, struct timespec *ts)
{
    (void)id;
    TimeOut_t now;
    vTaskSetTimeOutState(&now);
    uint64_t ms = ((uint64_t)(uint32_t)now.xOverflowCount << 32) | now.xTimeOnEntering;
    ts->tv_sec = ms / 1000;
    ts->tv_nsec = (ms % 1000) * 1000000;
    return 0;
}

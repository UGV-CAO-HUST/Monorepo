#include "imu.h"
#include "stm32h7xx_hal.h"
#include "queue.h"
#include "task.h"
#include <stdbool.h>
#include <stdio.h>
#include "telemetry_config.h"

#define ACC_CS_PORT GPIOB
#define ACC_CS_PIN  GPIO_PIN_0
#define GYR_CS_PORT GPIOB
#define GYR_CS_PIN  GPIO_PIN_1
#define SPI_TIMEOUT_MS 100U
#define CALIBRATION_SAMPLES 500U
#define CALIBRATION_DELAY_MS 2U
#ifdef UGV_TELEMETRY
#define IMU_SAMPLE_PERIOD_MS (1000U / IMU_ACQUISITION_HZ)
#else
#define IMU_SAMPLE_PERIOD_MS 10U
#endif
#define IMU_TASK_STACK_WORDS 512U
#define IMU_TASK_PRIORITY (tskIDLE_PRIORITY + 3U)
#define IMU_SERIAL_BAUD 115200U
#define IMU_SERIAL_TIMEOUT_MS 50U
#define ACCEL_LSB_PER_G 10920.0f /* BMI088 +/-3 g default range */
#define GYRO_LSB_PER_DPS 16.4f   /* BMI088 +/-2000 degrees/s default range */
#define STANDARD_GRAVITY 9.80665f

/* Accelerometer register map */
#define ACC_CHIP_ID       0x00U
#define ACC_DATA          0x12U
#define ACC_PWR_CONF      0x7CU
#define ACC_PWR_CTRL      0x7DU
#define ACC_CHIP_ID_VALUE 0x1EU

/* Gyroscope register map */
#define GYR_CHIP_ID       0x00U
#define GYR_DATA          0x02U
#define GYR_RANGE         0x0FU
#define GYR_BANDWIDTH     0x10U
#define GYR_LPM1          0x11U
#define GYR_CHIP_ID_VALUE 0x0FU

static SPI_HandleTypeDef hspi1;
static QueueHandle_t latest_sample_queue;
typedef struct {
    IMU_RawData raw;
    IMU_TimedData timed;
} IMU_Sample;
static float accel_bias[3];
static float gyro_bias[3];
static UART_HandleTypeDef serial_uart;
static bool serial_ready;
static bool serial_busy;

/* SPI1 on PA5/PA6/PA7, with separate active-low BMI088 chip selects. */
static HAL_StatusTypeDef spi_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI1_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GYR_CS_PORT, GYR_CS_PIN, GPIO_PIN_SET);
    gpio.Pin = ACC_CS_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(ACC_CS_PORT, &gpio);
    gpio.Pin = GYR_CS_PIN;
    HAL_GPIO_Init(GYR_CS_PORT, &gpio);

    gpio.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &gpio);

    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 7;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    return HAL_SPI_Init(&hspi1);
}

static HAL_StatusTypeDef acc_read(SPI_HandleTypeDef *spi, uint8_t reg, uint8_t *data, uint16_t len)
{
    uint8_t tx[8] = {0};
    uint8_t rx[8] = {0};
    if (len > sizeof(tx) - 2U) return HAL_ERROR;
    tx[0] = reg | 0x80U;
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(spi, tx, rx, (uint16_t)(len + 2U), SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_SET);
    if (status == HAL_OK) {
        for (uint16_t i = 0; i < len; ++i) data[i] = rx[i + 2U]; /* address plus required dummy byte */
    }
    return status;
}

static HAL_StatusTypeDef gyr_read(SPI_HandleTypeDef *spi, uint8_t reg, uint8_t *data, uint16_t len)
{
    uint8_t tx[8] = {0};
    uint8_t rx[8] = {0};
    if (len > 7U) return HAL_ERROR;
    tx[0] = reg | 0x80U;
    HAL_GPIO_WritePin(GYR_CS_PORT, GYR_CS_PIN, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(spi, tx, rx, (uint16_t)(len + 1U), SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(GYR_CS_PORT, GYR_CS_PIN, GPIO_PIN_SET);
    if (status == HAL_OK) {
        for (uint16_t i = 0; i < len; ++i) data[i] = rx[i + 1U];
    }
    return status;
}

static HAL_StatusTypeDef acc_write(SPI_HandleTypeDef *spi, uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg & 0x7FU, value};
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(spi, tx, 2U, SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(ACC_CS_PORT, ACC_CS_PIN, GPIO_PIN_SET);
    if (status == HAL_OK) HAL_Delay(1U); /* sensor register write settling time */
    return status;
}

static HAL_StatusTypeDef gyr_write(SPI_HandleTypeDef *spi, uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg & 0x7FU, value};
    HAL_GPIO_WritePin(GYR_CS_PORT, GYR_CS_PIN, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(spi, tx, 2U, SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(GYR_CS_PORT, GYR_CS_PIN, GPIO_PIN_SET);
    if (status == HAL_OK) HAL_Delay(1U);
    return status;
}

static int16_t to_i16(uint8_t low, uint8_t high)
{
    return (int16_t)((uint16_t)low | ((uint16_t)high << 8));
}

static HAL_StatusTypeDef check_sensor_ids(SPI_HandleTypeDef *spi)
{
    uint8_t id = 0U;
    HAL_StatusTypeDef status = acc_read(spi, ACC_CHIP_ID, &id, 1U);
    if (status != HAL_OK || id != ACC_CHIP_ID_VALUE) return HAL_ERROR;

    status = gyr_read(spi, GYR_CHIP_ID, &id, 1U);
    if (status != HAL_OK || id != GYR_CHIP_ID_VALUE) return HAL_ERROR;
    return HAL_OK;
}

static HAL_StatusTypeDef bmi088_init(SPI_HandleTypeDef *spi)
{
    if (spi == NULL) return HAL_ERROR;
    /* Dummy accelerometer read creates the required CSB1 rising edge to select SPI. */
    uint8_t dummy;
    (void)acc_read(spi, ACC_CHIP_ID, &dummy, 1U);
    HAL_Delay(1U);
    HAL_StatusTypeDef status = check_sensor_ids(spi);
    if (status != HAL_OK) return status;
    /* Accelerometer: normal power. Gyroscope: normal mode, default 2000 dps range. */
    status = acc_write(spi, ACC_PWR_CONF, 0x00U);
    if (status != HAL_OK) return status;
    HAL_Delay(5U);
    status = acc_write(spi, ACC_PWR_CTRL, 0x04U);
    if (status != HAL_OK) return status;
#ifdef UGV_TELEMETRY
    status = acc_write(spi, 0x41U, 0x00U); /* ACC_RANGE: +/-3 g */
    if (status != HAL_OK) return status;
    status = acc_write(spi, 0x40U, 0xA9U); /* ACC_CONF: normal bandwidth, 200 Hz */
    if (status != HAL_OK) return status;
    HAL_Delay(50U);
#endif
    status = gyr_write(spi, GYR_LPM1, 0x00U);
    if (status != HAL_OK) return status;
    status = gyr_write(spi, GYR_RANGE, 0x00U);
    if (status != HAL_OK) return status;
    return gyr_write(spi, GYR_BANDWIDTH, 0x02U);
}

static HAL_StatusTypeDef bmi088_read_raw(SPI_HandleTypeDef *spi, IMU_RawData *raw)
{
    if (spi == NULL || raw == NULL) return HAL_ERROR;
    uint8_t bytes[6];
    HAL_StatusTypeDef status = acc_read(spi, ACC_DATA, bytes, 6U);
    if (status != HAL_OK) return status;
    raw->accel[0] = to_i16(bytes[0], bytes[1]);
    raw->accel[1] = to_i16(bytes[2], bytes[3]);
    raw->accel[2] = to_i16(bytes[4], bytes[5]);

    status = gyr_read(spi, GYR_DATA, bytes, 6U);
    if (status != HAL_OK) return status;
    raw->gyro[0] = to_i16(bytes[0], bytes[1]);
    raw->gyro[1] = to_i16(bytes[2], bytes[3]);
    raw->gyro[2] = to_i16(bytes[4], bytes[5]);
    return HAL_OK;
}

static HAL_StatusTypeDef calibrate(void)
{
    double accel_mean[3] = {0};
    double gyro_mean[3] = {0};
    for (uint32_t n = 1U; n <= CALIBRATION_SAMPLES; ++n) {
        IMU_RawData raw;
        HAL_StatusTypeDef status = bmi088_read_raw(&hspi1, &raw);
        if (status != HAL_OK) return status;
#ifdef UGV_TELEMETRY
        if (check_sensor_ids(&hspi1) != HAL_OK) return HAL_ERROR;
#endif
        for (uint32_t axis = 0U; axis < 3U; ++axis) {
            accel_mean[axis] += (raw.accel[axis] - accel_mean[axis]) / (double)n;
            gyro_mean[axis] += (raw.gyro[axis] - gyro_mean[axis]) / (double)n;
        }
        HAL_Delay(CALIBRATION_DELAY_MS);
    }

    const float accel_scale = STANDARD_GRAVITY / ACCEL_LSB_PER_G;
    const float gyro_scale = 1.0f / GYRO_LSB_PER_DPS;
    for (uint32_t axis = 0U; axis < 3U; ++axis) {
        float expected_accel = (axis == 2U) ? STANDARD_GRAVITY : 0.0f;
        accel_bias[axis] = (float)accel_mean[axis] * accel_scale - expected_accel;
        gyro_bias[axis] = (float)gyro_mean[axis] * gyro_scale;
    }
    return HAL_OK;
}

static void correct_sample(const IMU_RawData *raw, IMU_Data *data)
{
    const float a = STANDARD_GRAVITY / ACCEL_LSB_PER_G;
    const float g = 1.0f / GYRO_LSB_PER_DPS;
    data->accel_x = raw->accel[0] * a - accel_bias[0];
    data->accel_y = raw->accel[1] * a - accel_bias[1];
    data->accel_z = raw->accel[2] * a - accel_bias[2];
    data->gyro_x = raw->gyro[0] * g - gyro_bias[0];
    data->gyro_y = raw->gyro[1] * g - gyro_bias[1];
    data->gyro_z = raw->gyro[2] * g - gyro_bias[2];
}

static void imu_reader_task(void *argument)
{
    (void)argument;
    TickType_t wake_time = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(IMU_SAMPLE_PERIOD_MS);

    for (;;) {
        IMU_Sample sample;
        HAL_StatusTypeDef status = bmi088_read_raw(&hspi1, &sample.raw);
        sample.timed.acquired_tick = xTaskGetTickCount();
#ifdef UGV_TELEMETRY
        /* SPI has no ACK: an unplugged sensor can return all ones with HAL_OK.
         * Check both dies before replacing the last good sample. Restore their
         * configuration on recovery while retaining the stationary boot biases. */
        if (status != HAL_OK || check_sensor_ids(&hspi1) != HAL_OK) {
            do {
                vTaskDelay(pdMS_TO_TICKS(250));
            } while (bmi088_init(&hspi1) != HAL_OK);
            wake_time = xTaskGetTickCount();
            continue;
        }
#endif
        if (status == HAL_OK) {
            correct_sample(&sample.raw, &sample.timed.data);
            (void)xQueueOverwrite(latest_sample_queue, &sample);
        }
        if (xTaskGetTickCount() - wake_time >= period) wake_time = xTaskGetTickCount();
        vTaskDelayUntil(&wake_time, period);
    }
}

BaseType_t imu_init(void)
{
    if (latest_sample_queue != NULL) return pdFAIL;
    if (spi_init() != HAL_OK) return pdFAIL;
    if (bmi088_init(&hspi1) != HAL_OK) return pdFAIL;
    if (calibrate() != HAL_OK) return pdFAIL;

    latest_sample_queue = xQueueCreate(1U, sizeof(IMU_Sample));
    if (latest_sample_queue == NULL) return pdFAIL;
    if (xTaskCreate(imu_reader_task, "IMU", IMU_TASK_STACK_WORDS, NULL,
                    IMU_TASK_PRIORITY, NULL) != pdPASS) {
        vQueueDelete(latest_sample_queue);
        latest_sample_queue = NULL;
        return pdFAIL;
    }
    return pdPASS;
}

BaseType_t imu_read_timed(IMU_TimedData *data, TickType_t wait_ticks)
{
    IMU_Sample sample;
    if (!data || !latest_sample_queue || xQueuePeek(latest_sample_queue, &sample, wait_ticks) != pdPASS)
        return pdFAIL;
    *data = sample.timed;
    return pdPASS;
}

BaseType_t imu_read(IMU_Data *data, TickType_t wait_ticks)
{
    IMU_TimedData sample;
    if (!data || imu_read_timed(&sample, wait_ticks) != pdPASS) return pdFAIL;
    *data = sample.data;
    return pdPASS;
}

BaseType_t imu_read_raw(IMU_RawData *data, TickType_t wait_ticks)
{
    IMU_Sample sample;
    if (!data || !latest_sample_queue || xQueuePeek(latest_sample_queue, &sample, wait_ticks) != pdPASS)
        return pdFAIL;
    *data = sample.raw;
    return pdPASS;
}

static HAL_StatusTypeDef imu_serial_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    GPIO_InitTypeDef tx = {
        .Pin = GPIO_PIN_2,
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_LOW,
        .Alternate = GPIO_AF7_USART2,
    };
    HAL_GPIO_Init(GPIOA, &tx);

    serial_uart.Instance = USART2;
    serial_uart.Init.BaudRate = IMU_SERIAL_BAUD;
    serial_uart.Init.WordLength = UART_WORDLENGTH_8B;
    serial_uart.Init.StopBits = UART_STOPBITS_1;
    serial_uart.Init.Parity = UART_PARITY_NONE;
    serial_uart.Init.Mode = UART_MODE_TX;
    serial_uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    serial_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    serial_uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    return HAL_UART_Init(&serial_uart);
}

BaseType_t imu_print_to_serial(void)
{
    IMU_Data sample;
    if (imu_read(&sample, 0U) != pdPASS) return pdFAIL;

    /* Use integer units so callers do not need float printf support. */
    char line[96];
    int length = snprintf(line, sizeof(line),
                          "accel (mm/s^2): %ld %ld %ld | gyro (mdeg/s): %ld %ld %ld\r\n",
                          (long)(sample.accel_x * 1000.0f),
                          (long)(sample.accel_y * 1000.0f),
                          (long)(sample.accel_z * 1000.0f),
                          (long)(sample.gyro_x * 1000.0f),
                          (long)(sample.gyro_y * 1000.0f),
                          (long)(sample.gyro_z * 1000.0f));
    if (length <= 0 || (size_t)length >= sizeof(line)) return pdFAIL;

    taskENTER_CRITICAL();
    bool already_busy = serial_busy;
    serial_busy = true;
    taskEXIT_CRITICAL();
    if (already_busy) return pdFAIL;

    if (!serial_ready) {
        serial_ready = (imu_serial_init() == HAL_OK);
    }

    HAL_StatusTypeDef status = HAL_ERROR;
    if (serial_ready) {
        status = HAL_UART_Transmit(&serial_uart, (uint8_t *)line,
                                   (uint16_t)length, IMU_SERIAL_TIMEOUT_MS);
    }

    taskENTER_CRITICAL();
    serial_busy = false;
    taskEXIT_CRITICAL();
    return status == HAL_OK ? pdPASS : pdFAIL;
}

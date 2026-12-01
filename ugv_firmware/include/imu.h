#ifndef IMU_H
#define IMU_H

#include "FreeRTOS.h"
#include <stdint.h>

typedef struct {
    float accel_x, accel_y, accel_z; /* m/s^2 */
    float gyro_x, gyro_y, gyro_z;    /* degrees/s */
} IMU_Data;

typedef struct {
    int16_t accel[3]; /* x, y, z in uncalibrated sensor counts */
    int16_t gyro[3];  /* x, y, z in uncalibrated sensor counts */
} IMU_RawData;

typedef struct {
    IMU_Data data;
    TickType_t acquired_tick;
} IMU_TimedData;

BaseType_t imu_read_timed(IMU_TimedData *data, TickType_t wait_ticks);

/* Initializes the sensor, calibrates it, and creates the periodic sampling task.
 * Call at startup, before scheduling or from a task, with the IMU still and +Z upward.
 * Returns pdPASS on success or pdFAIL if setup fails.
 */
BaseType_t imu_init(void);

/* Copy the latest successful sample from task context, with or without bias
 * correction and unit conversion. Reads do not consume the sample or use SPI.
 * wait_ticks only applies before the first sample is available. Returns pdPASS
 * on success or pdFAIL for a null output, an uninitialized IMU, or a timeout.
 */
BaseType_t imu_read(IMU_Data *data, TickType_t wait_ticks);
BaseType_t imu_read_raw(IMU_RawData *data, TickType_t wait_ticks);

/* Print one calibrated sample over USART2 TX (PA2, 115200 8N1).
 * Call from a task. The first call with data initializes UART. A call may
 * spend up to 50 ms transmitting and returns pdFAIL if no sample is ready,
 * another caller is printing, or serial output fails.
 */
BaseType_t imu_print_to_serial(void);

#endif

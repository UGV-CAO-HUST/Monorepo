#include "transport.h"
#ifdef UGV_ROVER
#include "actuator_link.h"
#endif
#include "telemetry_config.h"
#include "imu.h"
#include "task.h"
#include "stm32h7xx_hal.h"
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>

#ifndef UGV_LINK_PROBE
static void start_sensor(void *unused)
{
    (void)unused;
    /* CLKP defaults to the 64 MHz HSI. SPI1 keeps the driver's /32 divider. */
    __HAL_RCC_SPI123_CONFIG(RCC_SPI123CLKSOURCE_CLKP);
    while (imu_init() != pdPASS) vTaskDelay(pdMS_TO_TICKS(1000));
    vTaskDelete(NULL);
}
#endif

typedef struct {
    TickType_t tick;
    int64_t epoch_ns;
} ClockAnchor;

static bool publish_latest(rcl_publisher_t *publisher, const ClockAnchor *clock,
                           TickType_t *last_tick)
{
    IMU_TimedData sample;
    if (imu_read_timed(&sample, 0) != pdPASS || sample.acquired_tick == *last_tick)
        return true;
    TickType_t age_ticks = xTaskGetTickCount() - sample.acquired_tick;
    if (age_ticks > pdMS_TO_TICKS(100)) return true;
    /* Anchor is refreshed every ten seconds. Signed delta also covers samples
     * acquired just before sync and intervals spanning a 32-bit tick wrap. */
    int32_t delta = (int32_t)(sample.acquired_tick - clock->tick);
    int64_t stamp = clock->epoch_ns + (int64_t)delta * 1000000;
    if (stamp <= 0) return false;
    static char frame[] = "imu_link";
    static sensor_msgs__msg__Imu msg = {
        .header.frame_id = {.data = frame, .size = sizeof(frame)-1, .capacity = sizeof(frame)},
        .orientation_covariance = {-1.0},
    };
    msg.header.stamp.sec = (int32_t)(stamp / 1000000000);
    msg.header.stamp.nanosec = (uint32_t)(stamp % 1000000000);
    msg.linear_acceleration.x = sample.data.accel_x;
    msg.linear_acceleration.y = sample.data.accel_y;
    msg.linear_acceleration.z = sample.data.accel_z;
    const double rad_per_deg = 0.017453292519943295;
    msg.angular_velocity.x = sample.data.gyro_x * rad_per_deg;
    msg.angular_velocity.y = sample.data.gyro_y * rad_per_deg;
    msg.angular_velocity.z = sample.data.gyro_z * rad_per_deg;
    *last_tick = sample.acquired_tick;
    return rcl_publish(publisher, &msg, NULL) == RCL_RET_OK;
}

static void stream(rcl_publisher_t *publisher)
{
    const TickType_t period = pdMS_TO_TICKS(1000U / IMU_PUBLISH_HZ);
    TickType_t wake = xTaskGetTickCount(), ping = wake, sync = wake, previous = wake;
    bool synchronized = false;
    ClockAnchor clock = {0};
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        if (now - ping >= pdMS_TO_TICKS(1000)) {
            if (rmw_uros_ping_agent(50, 1) != RMW_RET_OK) return;
            ping = now;
        }
        if (!synchronized || now - sync >= pdMS_TO_TICKS(10000)) {
            synchronized = rmw_uros_sync_session(100) == RMW_RET_OK && rmw_uros_epoch_synchronized();
            if (!synchronized) return;
            taskENTER_CRITICAL();
            clock.tick = xTaskGetTickCount();
            clock.epoch_ns = rmw_uros_epoch_nanos();
            taskEXIT_CRITICAL();
            if (clock.epoch_ns <= 0) return;
            sync = now;
        }
#ifdef UGV_ROVER
        if (!actuator_link_poll()) return;
#endif
        if (!publish_latest(publisher, &clock, &previous)) return;
        if (xTaskGetTickCount() - wake >= period) wake = xTaskGetTickCount();
        vTaskDelayUntil(&wake, period);
    }
}

static void run_session(void)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t options = rcl_get_zero_initialized_init_options();
    rclc_support_t support = {0};
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_publisher_t publisher = rcl_get_zero_initialized_publisher();
    if (rcl_init_options_init(&options, allocator) != RCL_RET_OK) return;
    bool ready = rcl_init_options_set_domain_id(&options, UGV_ROS_DOMAIN_ID) == RCL_RET_OK &&
        rclc_support_init_with_options(&support, 0, NULL, &options, &allocator) == RCL_RET_OK;
    if (rcl_init_options_fini(&options) != RCL_RET_OK) rcl_reset_error();
    if (!ready) return;
    if (rclc_node_init_default(&node, "ugv_imu", "", &support) == RCL_RET_OK) {
        if (rclc_publisher_init(&publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
                                "/imu/data_raw", &rmw_qos_profile_sensor_data) == RCL_RET_OK) {
#ifdef UGV_ROVER
            if (actuator_link_start(&node, &support)) stream(&publisher);
#else
            stream(&publisher);
#endif
            rmw_uros_set_context_entity_destroy_session_timeout(rcl_context_get_rmw_context(&support.context), 0);
#ifdef UGV_ROVER
            actuator_link_close(&node);
#endif
            if (rcl_publisher_fini(&publisher, &node) != RCL_RET_OK) rcl_reset_error();
        }
        if (rcl_node_fini(&node) != RCL_RET_OK) rcl_reset_error();
    }
    (void)rclc_support_fini(&support);
}

static void communication(void *unused)
{
    (void)unused;
    while (!usb_serial_start()) vTaskDelay(pdMS_TO_TICKS(1000));
    while (!register_ros_transport()) vTaskDelay(pdMS_TO_TICKS(1000));
    for (;;) {
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) run_session();
        rcl_reset_error();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

BaseType_t start_telemetry(void)
{
#ifndef UGV_LINK_PROBE
    if (xTaskCreate(start_sensor, "BMI088 init", 768, NULL, 1, NULL) != pdPASS) return pdFAIL;
#endif
    return xTaskCreate(communication, "micro-ROS", 3072, NULL, 2, NULL);
}

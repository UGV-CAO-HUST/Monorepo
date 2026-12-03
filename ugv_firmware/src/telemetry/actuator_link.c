#ifdef UGV_ROVER
#include "actuator_link.h"
#include "rover_actuator.h"
#include "actuator_config.h"
#include "task.h"
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <ugv_interfaces/msg/actuator_command.h>
#include <ugv_interfaces/msg/actuator_status.h>

static rcl_subscription_t sub;
static rcl_publisher_t pub;
static rclc_executor_t executor;
static ugv_interfaces__msg__ActuatorCommand input;
static int64_t last_stamp;
static TickType_t last_status;
static bool has_sub, has_pub, has_executor;

static void receive(const void *data)
{
    const ugv_interfaces__msg__ActuatorCommand *m = data;
    int64_t stamp = (int64_t)m->stamp.sec * 1000000000 + m->stamp.nanosec;
    int64_t age = rmw_uros_epoch_nanos() - stamp;
    const int64_t tolerance_ns = (int64_t)ACTUATOR_COMMAND_STAMP_TOLERANCE_MS * 1000000;
    bool fresh = stamp > last_stamp && age >= -tolerance_ns && age <= tolerance_ns;
    if (fresh) last_stamp = stamp;
    rover_submit(m->throttle, m->steering, m->enabled, m->emergency_stop, m->reset_stop,
                 fresh, pdMS_TO_TICKS(ACTUATOR_WATCHDOG_MS));
}

bool actuator_link_start(rcl_node_t *node, rclc_support_t *support)
{
    sub = rcl_get_zero_initialized_subscription();
    pub = rcl_get_zero_initialized_publisher();
    executor = rclc_executor_get_zero_initialized_executor();
    rmw_qos_profile_t qos = rmw_qos_profile_sensor_data;
    qos.depth = 1;
    last_stamp = 0;
    has_sub = rclc_subscription_init(&sub, node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(ugv_interfaces,msg,ActuatorCommand), "/actuators/cmd", &qos) == RCL_RET_OK;
    if (!has_sub) return false;
    has_pub = rclc_publisher_init(&pub, node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(ugv_interfaces,msg,ActuatorStatus), "/actuators/status", &qos) == RCL_RET_OK;
    if (!has_pub) return false;
    static rcl_allocator_t allocator;
    allocator = rcl_get_default_allocator();
    has_executor = rclc_executor_init(&executor, &support->context, 1, &allocator) == RCL_RET_OK;
    return has_executor && rclc_executor_add_subscription(&executor, &sub, &input, receive, ON_NEW_DATA) == RCL_RET_OK;
}

bool actuator_link_poll(void)
{
    rcl_ret_t rc = rclc_executor_spin_some(&executor, 0);
    if (rc != RCL_RET_OK && rc != RCL_RET_TIMEOUT) return false;
    TickType_t now = xTaskGetTickCount();
    if (now - last_status < pdMS_TO_TICKS(1000 / ACTUATOR_STATUS_HZ)) return true;
    last_status = now;
    RoverStatus s = rover_status();
    int64_t epoch = rmw_uros_epoch_nanos();
    ugv_interfaces__msg__ActuatorStatus msg = {
        .stamp = {.sec = epoch / 1000000000, .nanosec = epoch % 1000000000},
        .armed = s.armed, .calibrated = ACTUATOR_CALIBRATED, .emergency_stop = s.stopped,
        .watchdog = s.watchdog, .throttle = s.throttle, .steering = s.steering,
        .esc_pwm_us = s.esc_us, .steering_pwm_us = s.servo_us
    };
    return rcl_publish(&pub, &msg, NULL) == RCL_RET_OK;
}

void actuator_link_close(rcl_node_t *node)
{
    rover_disconnect();
    if (has_executor && rclc_executor_fini(&executor) != RCL_RET_OK) rcl_reset_error();
    if (has_pub && rcl_publisher_fini(&pub,node) != RCL_RET_OK) rcl_reset_error();
    if (has_sub && rcl_subscription_fini(&sub,node) != RCL_RET_OK) rcl_reset_error();
    has_sub = has_pub = has_executor = false;
}
#endif

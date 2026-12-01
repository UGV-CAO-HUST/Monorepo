#pragma once
#include <rclc/rclc.h>
#include <stdbool.h>
bool actuator_link_start(rcl_node_t *node, rclc_support_t *support);
bool actuator_link_poll(void);
void actuator_link_close(rcl_node_t *node);

"""Development-only DDS source. Run explicitly on /test/imu/data_raw."""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def main():
    rclpy.init()
    node = Node("synthetic_imu_test")
    pub = node.create_publisher(Imu, "/test/imu/data_raw", qos_profile_sensor_data)
    start = time.monotonic()
    node.get_logger().info("SYNTHETIC TEST DATA on " + pub.topic_name)

    def publish():
        t = time.monotonic() - start
        msg = Imu()
        msg.header.frame_id = "imu_test_link"
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.orientation_covariance[0] = -1.0
        for i, axis in enumerate("xyz"):
            setattr(msg.linear_acceleration, axis,
                    (i + 1) * math.sin(t + i) + (9.80665 if i == 2 else 0))
            setattr(msg.angular_velocity, axis, (i + 1) * 0.2 * math.cos(t + i))
        pub.publish(msg)

    node.create_timer(0.02, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

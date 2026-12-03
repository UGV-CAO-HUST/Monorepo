from pathlib import Path
import math

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def onboard(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    agent = Node(package="micro_ros_agent", executable="micro_ros_agent",
                 arguments=["serial", "--dev", arg("device"), "-b", arg("baud"),
                            "-v", arg("verbosity")],
                 output="screen", respawn=True, respawn_delay=2.0)
    mount = {name: arg(name).strip() for name in ("imu_xyz", "imu_rpy")}
    if not any(mount.values()):
        return [agent]
    import xacro
    for name, text in mount.items():
        values = text.split()
        if len(values) != 3 or not all(math.isfinite(float(v)) for v in values):
            raise ValueError(f"{name} requires three finite measured values")
    model = Path(get_package_share_directory("ugv_description")) / "urdf" / "ugv.urdf.xacro"
    description = xacro.process_file(str(model), mappings=mount).toxml()
    return [agent, Node(package="robot_state_publisher", executable="robot_state_publisher",
                        parameters=[{"robot_description": description}], output="screen")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("device", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("baud", default_value="921600"),
        DeclareLaunchArgument("verbosity", default_value="4", choices=list("0123456")),
        DeclareLaunchArgument("imu_xyz", default_value="", description="Measured x y z in metres"),
        DeclareLaunchArgument("imu_rpy", default_value="", description="Measured roll pitch yaw in radians"),
        OpaqueFunction(function=onboard),
    ])

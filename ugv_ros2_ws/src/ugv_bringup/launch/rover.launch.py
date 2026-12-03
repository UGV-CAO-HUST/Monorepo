from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    agent = Path(get_package_share_directory("ugv_bringup")) / "launch/telemetry.launch.py"
    config = Path(get_package_share_directory("ugv_control")) / "config/teleoperation.yaml"
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(agent))),
        Node(package="ugv_control", executable="teleop_controller", output="screen",
             parameters=[str(config)], respawn=True, respawn_delay=2.0),
    ])

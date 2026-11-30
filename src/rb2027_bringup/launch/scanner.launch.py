"""Mid-360 点云 -> /scan。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("rb2027_bringup"), "config", "scanner.yaml")
    cloud = LaunchConfiguration("cloud_in")

    return LaunchDescription([
        DeclareLaunchArgument("cloud_in", default_value="/cloud_registered_body"),
        Node(
            package="pointcloud_to_laserscan",
            executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan",
            parameters=[params],
            remappings=[("cloud_in", cloud), ("scan", "/scan")],
            output="screen",
        ),
    ])

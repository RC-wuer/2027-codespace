"""Unified LIO/perception/navigation entry; the BR chassis remains opt-in."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('robocon_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('start_chassis', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_navigation', default_value='false', choices=['true', 'false']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share / 'launch/navigation_mid360.launch.py')),
            launch_arguments={'enable_navigation': LaunchConfiguration('start_navigation')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / 'launch/chassis.launch.py')),
                                 condition=IfCondition(LaunchConfiguration('start_chassis'))),
    ])

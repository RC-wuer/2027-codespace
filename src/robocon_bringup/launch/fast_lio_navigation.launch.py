"""FAST-LIO Nav2 profile; map and global localization must be supplied explicitly."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('robocon_bringup'))
    nav = Path(get_package_share_directory('robocon_nav'))
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / 'launch/map.launch.py')),
                                 launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav / 'launch/navigation.launch.py')),
                                 launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items()),
    ])

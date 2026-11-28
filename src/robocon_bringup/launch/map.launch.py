"""Map server and optional RViz; no hardware or localization."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def validate_map(context):
    value = LaunchConfiguration('map').perform(context)
    if not value or not Path(value).expanduser().is_file():
        raise ValueError('Provide map:=/absolute/path/to/R2027_map.yaml; old maps were removed')
    return []


def generate_launch_description():
    share = Path(get_package_share_directory('robocon_bringup'))
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='', description='Explicit R2027-derived Nav2 map YAML'),
        OpaqueFunction(function=validate_map),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': ParameterValue(LaunchConfiguration('map'), value_type=str), 'use_sim_time': sim}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             parameters=[{'autostart': True, 'node_names': ['map_server'], 'use_sim_time': sim}]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', str(share / 'rviz/map.rviz')], parameters=[{'use_sim_time': sim}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

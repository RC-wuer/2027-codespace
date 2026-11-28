"""Wuer Nav2 profile. Requires /scan, /Odometry and map -> odom -> base_link."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue, ParameterFile
from nav2_common.launch import RewrittenYaml


def validate_map(context):
    value = LaunchConfiguration('map').perform(context)
    if not value or not Path(value).expanduser().is_file():
        raise ValueError('Provide map:=/absolute/path/to/R2027_map.yaml; old maps were removed')
    return []


def generate_launch_description():
    share = Path(get_package_share_directory('robot_navigation2'))
    params = str(share / 'config/nav2_params.yaml')
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    configured_params = ParameterFile(RewrittenYaml(
        source_file=LaunchConfiguration('params_file'), root_key='',
        param_rewrites={'use_sim_time': LaunchConfiguration('use_sim_time')},
        convert_types=True), allow_substs=True)
    nodes = [
        ('nav2_controller', 'controller_server', [('cmd_vel', '/wuer/nav_cmd_vel_raw')]),
        ('nav2_planner', 'planner_server', []),
        ('nav2_map_server', 'map_server', []),
        ('nav2_smoother', 'smoother_server', []),
        ('nav2_behaviors', 'behavior_server', [('cmd_vel', '/wuer/nav_cmd_vel_raw')]),
        ('nav2_bt_navigator', 'bt_navigator', []),
        ('nav2_waypoint_follower', 'waypoint_follower', []),
        ('nav2_velocity_smoother', 'velocity_smoother', [
            ('cmd_vel', '/wuer/nav_cmd_vel_raw'), ('cmd_vel_smoothed', '/nav_cmd_vel')]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=params),
        DeclareLaunchArgument('map', default_value='', description='Explicit R2027-derived Nav2 map YAML'),
        OpaqueFunction(function=validate_map),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('autostart', default_value='false', choices=['true', 'false']),
        *[Node(package=package, executable=name, name=name, output='screen', remappings=remaps,
               parameters=[configured_params,
                           {'yaml_filename': LaunchConfiguration('map'), 'use_sim_time': sim}])
          for package, name, remaps in nodes],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', parameters=[{
                 'use_sim_time': sim,
                 'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
                 'node_names': [name for _, name, _ in nodes],
             }]),
    ])

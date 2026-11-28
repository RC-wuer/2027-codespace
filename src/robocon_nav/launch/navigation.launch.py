"""Humble Nav2 stack with an explicit, isolated command pipeline."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue, ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    params = str(Path(get_package_share_directory('robocon_nav')) / 'config/nav2_params.yaml')
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    configured_params = ParameterFile(RewrittenYaml(
        source_file=LaunchConfiguration('params_file'), root_key='',
        param_rewrites={'use_sim_time': LaunchConfiguration('use_sim_time')},
        convert_types=True), allow_substs=True)
    nodes = [
        ('nav2_controller', 'controller_server', [('cmd_vel', '/navigation/cmd_vel_raw')]),
        ('nav2_planner', 'planner_server', []),
        ('nav2_smoother', 'smoother_server', []),
        ('nav2_behaviors', 'behavior_server', [('cmd_vel', '/navigation/cmd_vel_raw')]),
        ('nav2_bt_navigator', 'bt_navigator', []),
        ('nav2_waypoint_follower', 'waypoint_follower', []),
        ('nav2_velocity_smoother', 'velocity_smoother', [
            ('cmd_vel', '/navigation/cmd_vel_raw'), ('cmd_vel_smoothed', '/navigation/cmd_vel')]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=params),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('autostart', default_value='true', choices=['true', 'false']),
        *[Node(package=package, executable=name, name=name, output='screen', remappings=remaps,
               parameters=[configured_params, {'use_sim_time': sim}])
          for package, name, remaps in nodes],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', parameters=[{
                 'use_sim_time': sim,
                 'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
                 'node_names': [name for _, name, _ in nodes],
             }]),
    ])

"""Wuer process manager; groups remain stopped until an operator requests them.

This is an operational backend, not an offline test: group services can start hardware.
"""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from wuer_config import config_path


def validate_config(context):
    path = Path(LaunchConfiguration('config').perform(context))
    if not path.is_file():
        raise ValueError('Wuer configuration missing; run tools/robocon prepare-wuer')
    return []


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config_path('init_node.yaml')),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=validate_config),
        Node(package='node_server', executable='node_server_exec', name='node_server',
             output='screen', parameters=[{'yaml_config_path': LaunchConfiguration('config')}]),
        Node(package='gui_server', executable='gui_server_node', name='gui_server',
             output='screen', condition=IfCondition(LaunchConfiguration('gui'))),
    ])

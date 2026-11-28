"""Publish an explicitly selected PCD as OccupancyGrid; does not write a PGM."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def create_node(context):
    value = LaunchConfiguration('pcd_file').perform(context)
    path = Path(value).expanduser()
    if not value or path.suffix != '.pcd' or not path.is_file():
        raise ValueError('pcd_file must name an existing .pcd file; no input map was supplied')
    return [Node(package='pcd2pgm', executable='pcd2pgm_node', output='screen',
                 parameters=[LaunchConfiguration('params_file'), {
                     'file_directory': str(path.resolve().parent) + '/',
                     'file_name': path.stem,
                     'use_sim_time': ParameterValue(
                         LaunchConfiguration('use_sim_time'), value_type=bool),
                 }])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pcd_file', default_value=''),
        DeclareLaunchArgument('params_file', default_value=str(
            Path(get_package_share_directory('pcd2pgm')) / 'config/pcd.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=create_node),
    ])

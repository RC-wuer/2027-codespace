"""FAST-LIO odometry/mapping with an optional live MID360 driver."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('robocon_bringup'))
    runtime = Path(os.environ.get('ROBOCON_RUNTIME_DIR', str(Path.home() / '.ros')))
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('start_lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lidar_format', default_value='custom', choices=['custom', 'pointcloud2']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('body_frame', default_value='base_link'),
        DeclareLaunchArgument('save_map', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('output_dir', default_value=str(runtime / 'fast_lio')),
        DeclareLaunchArgument('map_file_path', default_value=''),
        DeclareLaunchArgument('fast_lio_params', default_value=str(share / 'config/localization/mid360.yaml')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / 'launch/lidar.launch.py')),
                                 condition=IfCondition(LaunchConfiguration('start_lidar')),
                                 launch_arguments={'lidar_format': LaunchConfiguration('lidar_format'),
                                                   'use_sim_time': LaunchConfiguration('use_sim_time')}.items()),
        Node(package='fast_lio', executable='fastlio_mapping', name='laser_mapping', output='screen',
             parameters=[LaunchConfiguration('fast_lio_params'), {
                 'use_sim_time': sim,
                 'body_frame': LaunchConfiguration('body_frame'),
                 'pcd_save.pcd_save_en': ParameterValue(LaunchConfiguration('save_map'), value_type=bool),
                 'output_dir': ParameterValue(LaunchConfiguration('output_dir'), value_type=str),
                 'map_file_path': ParameterValue(LaunchConfiguration('map_file_path'), value_type=str),
                 'preprocess.lidar_type': ParameterValue(PythonExpression([
                     "1 if '", LaunchConfiguration('lidar_format'), "' == 'custom' else 4"]), value_type=int),
             }]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', str(share / 'rviz/mapping.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz')), parameters=[{'use_sim_time': sim}]),
    ])

"""MID360 only; this entry opens real hardware."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('robocon_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lidar_format', default_value='custom', choices=['custom', 'pointcloud2']),
        DeclareLaunchArgument('lidar_config', default_value=str(share / 'config/hardware/MID360_config.json')),
        DeclareLaunchArgument('lidar_params', default_value=str(share / 'config/hardware/livox.yaml')),
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
             name='livox_lidar_publisher', output='screen', parameters=[
                 LaunchConfiguration('lidar_params'), {
                     'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                     'user_config_path': ParameterValue(LaunchConfiguration('lidar_config'), value_type=str),
                     'xfer_format': ParameterValue(PythonExpression([
                         "1 if '", LaunchConfiguration('lidar_format'), "' == 'custom' else 0"]), value_type=int),
                 }]),
    ])

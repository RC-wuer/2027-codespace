"""Sensor-neutral projection. Requires explicit input and calibrated target frame."""
import math
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def create_node(context):
    cloud = LaunchConfiguration('cloud_in').perform(context)
    frame = LaunchConfiguration('target_frame').perform(context)
    if not cloud or not frame:
        raise ValueError('Provide cloud_in and target_frame; no historical sensor TF is supplied')
    minimum = float(LaunchConfiguration('min_height').perform(context))
    maximum = float(LaunchConfiguration('max_height').perform(context))
    if not math.isfinite(minimum) or not math.isfinite(maximum) or minimum >= maximum:
        raise ValueError('Provide finite min_height < max_height in the target frame')
    sim = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    return [Node(
        package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan', output='screen',
        remappings=[('cloud_in', cloud), ('scan', '/scan')],
        parameters=[{'target_frame': frame, 'min_height': minimum, 'max_height': maximum,
                     'use_sim_time': sim}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('cloud_in', default_value='/perception/cloud_filtered'),
        DeclareLaunchArgument('target_frame', default_value='base_link'),
        DeclareLaunchArgument(
            'min_height', description='Lower obstacle height in target frame, metres'),
        DeclareLaunchArgument(
            'max_height', description='Upper obstacle height in target frame, metres'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=create_node),
    ])

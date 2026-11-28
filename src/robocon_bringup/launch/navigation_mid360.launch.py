"""Mutually exclusive MID360 LIO selection and measured chassis-frame outputs."""
import math
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def mounting(context):
    path = Path(LaunchConfiguration('mounting_file').perform(context)).expanduser()
    config = yaml.safe_load(path.read_text())
    enabled = config['enabled']
    if not isinstance(enabled, bool):
        raise ValueError('Mounting enabled must be a YAML boolean')
    keys = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
    values = {key: float(config[key]) for key in keys}
    if not all(math.isfinite(value) for value in values.values()):
        raise ValueError('Mounting values must be finite measured metres/radians')
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    actions = [Node(package='robocon_bringup', executable='lio_frame_adapter.py',
                    name='lio_frame_adapter', output='screen',
                    parameters=[dict(values, mount_enabled=enabled, use_sim_time=sim)])]
    if enabled:
        for name, parent, child, pose in (
            ('base_to_mid360_imu', 'base_link', 'mid360_imu', values),
            ('mid360_imu_to_lidar', 'mid360_imu', 'livox_frame', config['imu_to_lidar']),
        ):
            args = ['--frame-id', parent, '--child-frame-id', child]
            for key in keys:
                value = float(pose[key])
                if not math.isfinite(value):
                    raise ValueError('Internal MID360 extrinsics must be finite')
                args += ['--' + key, str(value)]
            actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
                                name=name, arguments=args, parameters=[{'use_sim_time': sim}]))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('robocon_bringup'))
    sim = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    def include(package, filename, arguments=None, condition=None):
        path = Path(get_package_share_directory(package)) / 'launch' / filename
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                        launch_arguments=(arguments or {}).items(), condition=condition)

    algorithms = (
        ('fast_lio', 'robocon_bringup', 'mapping.launch.py', {'start_lidar': 'false', 'lidar_format': 'custom'}),
        ('point_lio', 'point_lio', 'mapping_mid360.launch.py', {}),
        ('super_lio', 'super_lio', 'Livox_mid360.py', {}),
    )
    selected = []
    for algorithm, package, filename, extra in algorithms:
        selected.append(include(package, filename, dict(extra,
            use_sim_time=LaunchConfiguration('use_sim_time'), rviz='false', body_frame='mid360_imu'),
            IfCondition(PythonExpression(["'", LaunchConfiguration('lio_algo'), "' == '" + algorithm + "'"]))))
    return LaunchDescription([
        DeclareLaunchArgument('lio_algo', default_value='super_lio',
                              choices=['fast_lio', 'point_lio', 'super_lio']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_driver', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_navigation', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('autostart', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('map', default_value='', description='Explicit R2027 Nav2 map; needed for navigation'),
        DeclareLaunchArgument('mounting_file', default_value=str(share / 'config/hardware/mid360_mounting.yaml')),
        include('robocon_bringup', 'lidar.launch.py',
                {'lidar_format': 'custom', 'use_sim_time': LaunchConfiguration('use_sim_time')},
                IfCondition(LaunchConfiguration('enable_driver'))),
        GroupAction(actions=[
            SetRemap(src='/Odometry', dst='/lio/raw/odometry'),
            SetRemap(src='/cloud_registered', dst='/lio/raw/cloud_world'),
            SetRemap(src='/cloud_registered_body', dst='/lio/raw/cloud_body'),
            SetRemap(src='/tf', dst='/lio/raw/tf'),
            SetRemap(src='/lio/path', dst='/path'),
            *selected,
        ]),
        OpaqueFunction(function=mounting),
        Node(package='cloud_crop_filter', executable='cloud_crop_filter', name='cloud_crop_filter',
             parameters=[str(Path(get_package_share_directory('wuer_config')) / 'config/cloud_crop_filter.yaml'),
                         {'use_sim_time': sim}], output='screen'),
        GroupAction(actions=[include('robocon_bringup', 'fast_lio_navigation.launch.py',
                {'map': LaunchConfiguration('map'), 'use_sim_time': LaunchConfiguration('use_sim_time'),
                 'rviz': 'false', 'autostart': LaunchConfiguration('autostart')})],
                condition=IfCondition(LaunchConfiguration('enable_navigation'))),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', str(share / 'rviz/mapping.rviz')], parameters=[{'use_sim_time': sim}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

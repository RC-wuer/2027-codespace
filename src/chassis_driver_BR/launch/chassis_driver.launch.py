"""BR USB CDC driver. Launching without dry_run accesses real hardware."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def create_node(context):
    params = LaunchConfiguration('chassis_params').perform(context)
    if not Path(params).is_file():
        raise ValueError('chassis_params must name an existing YAML file')
    overrides = {}
    for name in ('device', 'dry_run', 'swap_xy', 'invert_x', 'invert_y', 'invert_z'):
        value = LaunchConfiguration(name).perform(context)
        if not value:
            continue
        if name == 'device':
            overrides[name] = value
        else:
            if value.lower() not in ('true', 'false'):
                raise ValueError(f'{name} must be true or false')
            overrides[name] = value.lower() == 'true'
    return [Node(
        package='chassis_driver_BR', executable='chassis_driver_node',
        name='chassis_driver', output='screen', parameters=[params, overrides])]


def generate_launch_description():
    share = Path(get_package_share_directory('chassis_driver_BR'))
    arguments = [DeclareLaunchArgument(
        'chassis_params', default_value=str(share / 'config/chassis_driver.yaml'))]
    for name in ('device', 'dry_run', 'swap_xy', 'invert_x', 'invert_y', 'invert_z'):
        arguments.append(DeclareLaunchArgument(
            name, default_value='', description='Empty preserves YAML; otherwise overrides it'))
    return LaunchDescription(arguments + [OpaqueFunction(function=create_node)])

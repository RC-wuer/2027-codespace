"""Gazebo 场地 + 机械动作桩。

机器人本体（URDF/控制器）由底盘同学提供，本文件只起场地。
若要用别的 spawn 流程，加参数 world:=<绝对路径> 即可复用场地。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("rb2027_sim")
    world = LaunchConfiguration("world")
    use_sim_time = LaunchConfiguration("use_sim_time")
    gui = LaunchConfiguration("gui")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")),
        launch_arguments={
            "world": world,
            "verbose": "false",
            "pause": "false",
            "gui": gui,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.path.join(share, "worlds", "field.world")),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        gazebo,
        Node(package="rb2027_sim", executable="manip_stub", name="manip_stub",
             parameters=[{"use_sim_time": use_sim_time}], output="screen"),
    ])

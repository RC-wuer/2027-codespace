"""只起需要的 Nav2 服务，不用 nav2_bringup 的整套（不含 AMCL）。

controller/behavior 的 /cmd_vel 一律 remap 到 /nav_cmd_vel，
避免出现"恢复行为发到没人听的话题"这种坑。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    share = get_package_share_directory("rb2027_bringup")
    params = os.path.join(share, "config", "nav2.yaml")
    map_yaml = LaunchConfiguration("map").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)

    common = [params, {"use_sim_time": use_sim_time}]
    cmd_remap = [("/cmd_vel", "/nav_cmd_vel")]

    nodes = [
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=common + [{"yaml_filename": map_yaml}], output="screen"),
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             parameters=common, remappings=cmd_remap, output="screen"),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=common, output="screen"),
        Node(package="nav2_smoother", executable="smoother_server", name="smoother_server",
             parameters=common, output="screen"),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server",
             parameters=common, remappings=cmd_remap, output="screen"),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             parameters=common, output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation",
             parameters=[{"use_sim_time": use_sim_time, "autostart": True,
                          "bond_timeout": 0.0,
                          "node_names": ["map_server", "controller_server", "planner_server",
                                         "smoother_server", "behavior_server", "bt_navigator"]}],
             output="screen"),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map", description="初始层级地图 yaml 绝对路径"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_setup),
    ])

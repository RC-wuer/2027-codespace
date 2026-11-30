"""LIO 启动：FAST-LIO2 / Point-LIO / Super-LIO 三选一 + odom 适配。

上游源码不在本仓库。放置方式：
  src/fast_lio/        (FAST_LIO_ROS2，已在 src_调试小车 里)
  src/point_lio/       (Point-LIO ROS2 分支)
  src/super_lio/       (Super-LIO)
本 launch 会在运行时探测，找不到就报一条明确的日志，adapter 照常启动。
"""

import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


CANDIDATES = {
    "fastlio": [("fast_lio", "mapping.launch.py")],
    "pointlio": [("point_lio", "mapping_pointlio.launch.py"),
                 ("point_lio", "point_lio.launch.py"),
                 ("pointlio", "mapping.launch.py")],
    "superlio": [("super_lio", "mapping.launch.py"),
                 ("super_lio", "super_lio.launch.py"),
                 ("superlio", "mapping.launch.py")],
}

CONFIG_FILE = {
    "fastlio": "fastlio_mid360.yaml",
    "pointlio": "pointlio_mid360.yaml",
    "superlio": "superlio_mid360.yaml",
}


def _setup(context, *args, **kwargs):
    algorithm = LaunchConfiguration("algorithm").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    rviz = LaunchConfiguration("rviz").perform(context)
    extra = LaunchConfiguration("upstream_launch").perform(context)

    share = get_package_share_directory("rb2027_lio")
    config_dir = os.path.join(share, "config")
    actions = []

    targets = []
    if extra:
        pkg, _, fname = extra.partition("/")
        targets = [(pkg, fname)]
    else:
        targets = CANDIDATES.get(algorithm, [])

    included = False
    for pkg, fname in targets:
        try:
            path = os.path.join(get_package_share_directory(pkg), "launch", fname)
        except PackageNotFoundError:
            continue
        if not os.path.exists(path):
            continue
        actions.append(LogInfo(msg=f"[rb2027_lio] 启动上游 {pkg}/{fname}"))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "rviz": rviz,
                "config_path": config_dir,
                "config_file": CONFIG_FILE.get(algorithm, "fastlio_mid360.yaml"),
            }.items(),
        ))
        included = True
        break

    if not included:
        actions.append(LogInfo(msg=(
            f"[rb2027_lio] 未找到 {algorithm} 上游包。把源码放进 src/ 并 colcon build，"
            f"或用 upstream_launch:=<包名>/<launch文件> 指定。")))
    else:
        actions.append(Node(
            package="rb2027_lio",
            executable="lio_adapter",
            name="lio_adapter",
            parameters=[{
                "odom_in": LaunchConfiguration("odom_in").perform(context),
                "parent_frame": "odom",
                # LIO 的位姿是 IMU/LiDAR 原点（body），不是底盘中心；
                # body -> base_link 的静态偏移由 bringup 按 lidar_offset 发布。
                "child_frame": "body",
            }],
            output="screen",
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("algorithm", default_value="fastlio",
                              description="fastlio | pointlio | superlio"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("upstream_launch", default_value="",
                              description="覆盖：<包名>/<launch文件名>"),
        DeclareLaunchArgument("odom_in", default_value="/Odometry"),
        OpaqueFunction(function=_setup),
    ])

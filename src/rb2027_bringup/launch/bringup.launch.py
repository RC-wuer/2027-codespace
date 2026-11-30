"""BR 导航总启动。

  ros2 launch rb2027_bringup bringup.launch.py team:=red start_zone:=S1

参数：
  team            red | blue
  start_zone      S1 | S2
  lio             fastlio | pointlio | superlio（纯仿真时用 use_external_odom:=true 跳过）
  use_external_odom /cmd_vel 与 odom 由外部（Gazebo 插件/别的包）提供
  strategy        safe | l2 | l1_public | mixed（默认 safe：先满足保护法则）
  deadline_sec    比赛剩余秒数，默认 165
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    team = LaunchConfiguration("team").perform(context)
    zone = LaunchConfiguration("start_zone").perform(context)
    lio = LaunchConfiguration("lio").perform(context)
    external_odom = LaunchConfiguration("use_external_odom").perform(context).lower() == "true"
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    strategy = LaunchConfiguration("strategy").perform(context)
    deadline = LaunchConfiguration("deadline_sec").perform(context)

    field_pkg = get_package_share_directory("rb2027_field")
    bringup_pkg = get_package_share_directory("rb2027_bringup")
    field_yaml = os.path.join(field_pkg, "config", "field.yaml")

    # 起始位姿只从 rb2027_field 取，避免两处各算一套（蓝队 yaw 曾差 π）
    from rb2027_field.field_model import Field
    sx, sy, syaw = Field.load(field_yaml).start_pose(team, zone)

    map_yaml = os.path.join(bringup_pkg, "maps", f"map_{team}_ground.yaml")

    actions = []

    if not external_odom:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("rb2027_lio"), "launch", "lio.launch.py")),
            launch_arguments={"algorithm": lio, "use_sim_time": use_sim_time}.items(),
        ))
        # LIO 的 odom -> body，这里补 body -> base_link（半径/高度按实测改 field.yaml）
        import yaml
        with open(field_yaml, "r", encoding="utf-8") as fh:
            robot = yaml.safe_load(fh).get("robot", {})
        off = robot.get("lidar_offset", {}) or {}
        lx = float(off.get("x", 0.0))
        ly = float(off.get("y", 0.0))
        lz = float(off.get("z", robot.get("lidar_height", 0.40)))
        lyaw = float(off.get("yaw", 0.0))
        actions.append(Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="body_to_base_link",
            arguments=[str(-lx), str(-ly), str(-lz), str(-lyaw), "0", "0",
                       "body", "base_link"],
            output="screen",
        ))

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            bringup_pkg, "launch", "scanner.launch.py")),
        launch_arguments={"cloud_in": LaunchConfiguration("cloud_in").perform(context)}.items(),
    ))

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_pkg, "launch", "nav2.launch.py")),
        launch_arguments={"map": map_yaml, "use_sim_time": use_sim_time}.items(),
    ))

    actions += [
        Node(package="rb2027_nav", executable="map_anchor", name="map_anchor",
             parameters=[{"start_x": sx, "start_y": sy, "start_yaw": syaw}], output="screen"),
        Node(package="rb2027_nav", executable="level_manager", name="level_manager",
             parameters=[{"team": team, "map_dir": os.path.join(bringup_pkg, "maps")}],
             output="screen"),
        Node(package="rb2027_nav", executable="pause_manager", name="pause_manager",
             parameters=[{"cmd_topics": ["/cmd_vel", "/nav_cmd_vel"]}], output="screen"),
        Node(package="rb2027_nav", executable="geofence", name="geofence",
             parameters=[{"team": team, "field_yaml": field_yaml}], output="screen"),
        Node(package="rb2027_nav", executable="ramp_climb", name="ramp_climb", output="screen"),
        Node(package="rb2027_nav", executable="docking", name="docking", output="screen"),
        Node(package="rb2027_nav", executable="mission_manager", name="mission_manager",
             parameters=[{
                 "team": team, "start_zone": zone, "field_yaml": field_yaml,
                 "strategy": strategy, "deadline_sec": float(deadline),
             }], output="screen"),
        Node(package="rb2027_field", executable="field_markers", name="field_markers",
             parameters=[{"team": team, "field_yaml": field_yaml}], output="screen"),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("team", default_value="red"),
        DeclareLaunchArgument("start_zone", default_value="S1"),
        DeclareLaunchArgument("lio", default_value="fastlio"),
        DeclareLaunchArgument("use_external_odom", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("strategy", default_value="safe"),
        DeclareLaunchArgument("deadline_sec", default_value="165.0"),
        DeclareLaunchArgument("cloud_in", default_value="/cloud_registered_body"),
        OpaqueFunction(function=_setup),
    ])

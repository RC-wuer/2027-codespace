"""Launch mapper_vision + sub-mappers + navigation_control for testing nav2 sends.

Assumes nav2 stack (with /navigate_to_pose action server) is already running.
"""
import launch
import launch_ros.actions


def generate_launch_description():
    is_red_arg = launch.actions.DeclareLaunchArgument(
        "is_red", default_value="true", description="true=RED, false=BLUE team")
    nav_mode_arg = launch.actions.DeclareLaunchArgument(
        "nav_mode", default_value="1", description="0=TF, 1=nav2")

    is_red = launch.substitutions.LaunchConfiguration("is_red")
    nav_mode = launch.substitutions.LaunchConfiguration("nav_mode")

    return launch.LaunchDescription([
        is_red_arg,
        nav_mode_arg,

        launch_ros.actions.Node(
            package="mapper_vision",
            executable="mapper_main_node",
            name="mapper_main",
            output="screen",
            parameters=[{"is_red": is_red}],
        ),
        launch_ros.actions.Node(
            package="mapper_vision",
            executable="mapper_area1_node",
            name="mapper_area1",
            output="screen",
            parameters=[{"is_red": is_red}],
        ),
        launch_ros.actions.Node(
            package="mapper_vision",
            executable="mapper_area2_node",
            name="mapper_area2",
            output="screen",
            parameters=[{"is_red": is_red}],
        ),
        launch_ros.actions.Node(
            package="mapper_vision",
            executable="mapper_area3_node",
            name="mapper_area3",
            output="screen",
            parameters=[{"is_red": is_red}],
        ),
        launch_ros.actions.Node(
            package="mapper_vision",
            executable="mapper_vision_node",
            name="mapper_vision",
            output="screen",
            parameters=[{"is_red": is_red, "nav_mode": nav_mode}],
        ),
        launch_ros.actions.Node(
            package="navigation_control",
            executable="navigation_control_node",
            name="navigation_control",
            output="screen",
        ),
    ])

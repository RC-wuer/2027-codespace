#!/usr/bin/env python3
"""Launch gui_server WebSocket node on port 1200."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="gui_server",
            executable="gui_server_node",
            name="gui_server",
            output="screen",
            parameters=[{"port": 1200}],
        ),
    ])

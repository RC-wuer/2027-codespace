#!/usr/bin/env python3
"""Launch weapon_locater with params from /param/weapon_locater.yaml."""
from wuer_config import config_path, model_path as default_model_path

import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    yaml_path = config_path("weapon_locater.yaml")

    return LaunchDescription([
        Node(
            package="weapon_locater",
            executable="weapon_locater_node",
            name="weapon_locater",
            output="screen",
            parameters=[yaml_path],
        ),
    ])

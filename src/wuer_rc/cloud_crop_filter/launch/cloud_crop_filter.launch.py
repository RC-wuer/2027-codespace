from wuer_config import config_path, model_path as default_model_path
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from ament_index_python.packages import get_package_prefix


def generate_launch_description():
    exe = os.path.join(get_package_prefix("cloud_crop_filter"),
                       "bin", "cloud_crop_filter")
    params = config_path("cloud_crop_filter.yaml")

    return LaunchDescription([
        ExecuteProcess(
            cmd=[exe,
                 "--ros-args",
                 "--params-file", params,
                 ],
            name="cloud_crop_filter",
            output="screen",
        ),
    ])

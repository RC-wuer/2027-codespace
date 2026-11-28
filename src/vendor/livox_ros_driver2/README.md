# Livox ROS Driver2

Source snapshot of [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2),
commit `21445540f0d100dc86a7e6df312dd70bbdb4afdf`.
Original source notices, LICENSE.txt and CHANGELOG.md are retained.

This project builds the ROS 2 Humble branch directly with colcon; no manifest
copying or workspace-clearing build.sh is required. SDK source is kept at the
workspace's third_party/Livox-SDK2 and installed locally under deps/livox_sdk2.

Project MID360 network/ROS parameters belong to robocon_bringup/config/hardware.
Use `ros2 launch robocon_bringup lidar.launch.py` after hardware authorization.
`lidar_format:=custom` selects CustomMsg; `pointcloud2` selects PointCloud2.
The mapping entry pairs this setting with FAST-LIO automatically.

ROS 1 and other-model example launches/configurations remain recoverable from the
original backup/upstream commit, but are not active project resources. Driver
implementation and bundled RapidJSON remain intact.

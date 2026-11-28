# FAST-LIO ROS 2

Source snapshot of [Ericsii/FAST_LIO_ROS2](https://github.com/Ericsii/FAST_LIO_ROS2),
commit `2fffc570a25d0df172720bac034fbdb6a13d2162`.
The original authors' source notices and LICENSE are retained.

Project configuration lives in `robocon_bringup/config/localization/mid360.yaml`.
Use `ros2 launch robocon_bringup mapping.launch.py`; the old vendor launches and
example sensor configurations have been removed from this project distribution.

The algorithm publishes `odom -> base_link` (native base_link is the IMU origin), `/Odometry`, registered clouds and
the map. It does not load a prebuilt PCD for relocalization. Linear velocity is expressed in the child frame; angular velocity is not estimated here.
Use `navigation_mid360.launch.py` for a measured chassis origin; it selects
`body_frame:=mid360_imu` and routes estimates through the shared mounting adapter. `/map_save` requires explicit permission via
`pcd_save.pcd_save_en`, nonempty map data and a new output filename. Automatic scan
accumulation was already commented out upstream; the dead auto-save path was removed.

Local changes: C++17 build/dependency cleanup, configurable output directory,
opt-in diagnostic files with checked handles, checked map saving, resource removal.
See the workspace README and docs/third_party.md for operation and provenance.

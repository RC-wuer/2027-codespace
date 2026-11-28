# 功能包与直接声明依赖

2026-11-24，由当前 package.xml 生成，共 28 包。BR 为唯一底盘驱动；旧底层清理依据见 [br_transition.md](br_transition.md)。

| 包 | 源码位置 | 直接依赖（含构建/测试） |
| --- | --- | --- |
| chassis_driver_BR | `src/chassis_driver_BR` | ament_cmake, ament_index_python, diagnostic_msgs, geometry_msgs, launch, launch_ros, rclcpp, std_msgs |
| robocon_bringup | `src/robocon_bringup` | ament_cmake, ament_cmake_pytest, ament_index_python, chassis_driver_BR, fast_lio, gui_server, launch, launch_ros, livox_ros_driver2, nav2_bringup, nav2_lifecycle_manager, nav2_map_server, node_server, python3-pytest, python3-yaml, robocon_gazebo, robocon_nav, robot_navigation2, rviz2, tf2_ros, wuer_config |
| robocon_nav | `src/robocon_nav` | ament_index_python, launch, launch_ros, nav2_behaviors, nav2_bringup, nav2_bt_navigator, nav2_common, nav2_controller, nav2_lifecycle_manager, nav2_navfn_planner, nav2_planner, nav2_regulated_pure_pursuit_controller, nav2_smoother, nav2_velocity_smoother, nav2_waypoint_follower, python3-setuptools |
| r2027_robot_description | `src/simulation/r2027_robot_description` | ament_cmake, ament_index_python, controller_manager, gazebo_dev, gazebo_ros, gazebo_ros2_control, geometry_msgs, joint_state_broadcaster, launch, launch_ros, mecanum_drive_controller, nav_msgs, python3-pyqt5, rclcpp, robot_state_publisher, rviz2, tf2_msgs, tf_transformations, topic_tools, urdf, xacro |
| robocon_gazebo | `src/simulation/robocon_gazebo` | ament_cmake, ament_cmake_test, ament_index_python, gazebo_msgs, gazebo_plugins, gazebo_ros, launch, launch_ros, python3-tk, rclpy |
| fast_lio | `src/vendor/fast_lio` | ament_cmake, common_interfaces, eigen, geometry_msgs, libpcl-all-dev, livox_ros_driver2, nav_msgs, pcl_conversions, pcl_ros, rclcpp, rosidl_default_generators, rosidl_default_runtime, sensor_msgs, std_msgs, std_srvs, tf2, tf2_ros, visualization_msgs |
| livox_ros_driver2 | `src/vendor/livox_ros_driver2` | ament_cmake_auto, apr, builtin_interfaces, libpcl-all-dev, pcl_conversions, rcl_interfaces, rclcpp, rclcpp_components, rcutils, rosidl_default_generators, rosidl_default_runtime, sensor_msgs, std_msgs |
| cloud_crop_filter | `src/wuer_rc/cloud_crop_filter` | ament_index_python, python3-numpy, rclpy, sensor_msgs, sensor_msgs_py, tf2_ros, wuer_config |
| interfaces_vis | `src/wuer_rc/interfaces_vis` | ament_cmake, ament_lint_auto, ament_lint_common, rosidl_default_generators, rosidl_default_runtime, sensor_msgs, std_msgs |
| bridge | `src/wuer_rc/main/bridge` | ament_cmake, ament_lint_auto, ament_lint_common, geometry_msgs, interfaces_vis, rclcpp, rclcpp_components |
| gui_server | `src/wuer_rc/main/gui_server` | interfaces_vis, python3-setuptools, python3-websockets, python3-yaml, rclpy, std_srvs, wuer_config |
| light | `src/wuer_rc/main/light` | ament_cmake, interfaces_vis, rclcpp, rclcpp_components |
| main_node | `src/wuer_rc/main/main_node` | ament_cmake, ament_lint_auto, ament_lint_common, interfaces_vis, rclcpp, rclcpp_components, wuer_config |
| node_server | `src/wuer_rc/main/node_server` | ament_cmake, ament_index_cpp, ament_lint_auto, ament_lint_common, class_loader, interfaces_vis, rclcpp, rclcpp_components, wuer_config, yaml-cpp |
| pcd2pgm | `src/wuer_rc/pcd2pgm` | ament_cmake, ament_cmake_auto, ament_cmake_clang_format, ament_lint_auto, ament_lint_common, nav_msgs, pcl_conversions, pcl_ros, rclcpp, rclcpp_components |
| pointcloud_to_laserscan | `src/wuer_rc/pointcloud_to_laserscan` | ament_cmake_auto, ament_cmake_cppcheck, ament_cmake_cpplint, ament_cmake_flake8, ament_cmake_lint_cmake, ament_cmake_pep257, ament_cmake_uncrustify, ament_cmake_xmllint, ament_lint_auto, launch, launch_ros, message_filters, rclcpp, rclcpp_components, sensor_msgs, tf2, tf2_ros, tf2_sensor_msgs |
| robot_navigation2 | `src/wuer_rc/robot_navigation2` | ament_cmake, ament_index_python, ament_lint_auto, ament_lint_common, launch, launch_ros, nav2_behaviors, nav2_bt_navigator, nav2_common, nav2_controller, nav2_lifecycle_manager, nav2_map_server, nav2_planner, nav2_smoother, nav2_velocity_smoother, nav2_waypoint_follower |
| test_bridge | `src/wuer_rc/test/test_bridge` | ament_cmake, ament_lint_auto, ament_lint_common, geometry_msgs, interfaces_vis, rclcpp |
| test_py | `src/wuer_rc/test/test_py` | action_msgs, geometry_msgs, interfaces_vis, nav2_msgs, python3-numpy, python3-setuptools, rclpy, sensor_msgs, sensor_msgs_py, std_msgs, std_srvs, tf2_ros |
| tools | `src/wuer_rc/tools` | cv_bridge, interfaces_vis, python3-numpy, python3-opencv, python3-setuptools, python3-yaml, rclpy, std_srvs, tf2_ros, wuer_config |
| chest_locater | `src/wuer_rc/vision/chest_locater` | ament_cmake, ament_lint_auto, ament_lint_common, cv_bridge, geometry_msgs, interfaces_vis, libopencv-dev, nlohmann-json-dev, rclcpp, rclcpp_components, sensor_msgs, std_msgs, tf2_ros, wuer_config, yaml-cpp |
| kfs_locater | `src/wuer_rc/vision/kfs_locater` | ament_cmake, ament_lint_auto, ament_lint_common, cv_bridge, geometry_msgs, interfaces_vis, libopencv-dev, rclcpp, rclcpp_components, sensor_msgs, std_msgs, tf2_ros, wuer_config |
| mapper_vision | `src/wuer_rc/vision/mapper_vision` | ament_cmake, ament_lint_auto, ament_lint_common, interfaces_vis, rclcpp, rclcpp_components, std_srvs, wuer_config, yaml-cpp |
| navigation_control | `src/wuer_rc/vision/navigation_control` | ament_cmake, geometry_msgs, interfaces_vis, nav2_msgs, rclcpp, rclcpp_action, rclcpp_components, std_srvs, tf2_geometry_msgs, tf2_ros, wuer_config, yaml-cpp |
| simple_movement | `src/wuer_rc/vision/simple_movement` | ament_cmake, ament_lint_auto, ament_lint_common, geometry_msgs, interfaces_vis, rclcpp, rclcpp_components, std_srvs, tf2, tf2_geometry_msgs, tf2_ros |
| static_tf2 | `src/wuer_rc/vision/static_tf2` | ament_cmake, ament_lint_auto, ament_lint_common, geometry_msgs, interfaces_vis, libopencv-dev, rclcpp, rclcpp_components, tf2, tf2_geometry_msgs, tf2_ros, wuer_config |
| weapon_locater | `src/wuer_rc/vision/weapon_locater` | cv_bridge, interfaces_vis, python3-numpy, python3-opencv, python3-setuptools, python3-yaml, rclpy, sensor_msgs, wuer_config |
| wuer_config | `src/wuer_rc/wuer_config` | ament_cmake, ament_cmake_python, ament_index_cpp, ament_index_python |

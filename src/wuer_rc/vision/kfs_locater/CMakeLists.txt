cmake_minimum_required(VERSION 3.8)
project(kfs_locater)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(wuer_config REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(interfaces_vis REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(kfs_locater_component SHARED
  src/kfs_locater.cpp)

target_include_directories(kfs_locater_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(kfs_locater_component
  wuer_config
  rclcpp
  rclcpp_components
  OpenCV
  cv_bridge
  interfaces_vis
  tf2_ros
  geometry_msgs
  sensor_msgs
  std_msgs
)

rclcpp_components_register_node(
    kfs_locater_component
    PLUGIN "kfs_locater::KfsLocator"
    EXECUTABLE kfs_locater_node
)

ament_export_libraries(export_kfs_locater_component)

install(TARGETS kfs_locater_component
  EXPORT export_kfs_locater_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

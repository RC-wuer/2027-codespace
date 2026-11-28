cmake_minimum_required(VERSION 3.8)
project(static_tf2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(wuer_config REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(interfaces_vis REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(interfaces_vis REQUIRED)

add_library(static_tf2_component SHARED
  src/static_tf2.cpp)

target_include_directories(static_tf2_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(static_tf2_component
  wuer_config
  rclcpp
  rclcpp_components
  tf2
  tf2_ros
  tf2_geometry_msgs
  interfaces_vis
  geometry_msgs
  OpenCV
  interfaces_vis
)

rclcpp_components_register_node(
    static_tf2_component
    PLUGIN "static_tf2::StaticTF2"
    EXECUTABLE static_tf2
)

ament_export_libraries(export_static_tf2_component)


install(TARGETS static_tf2_component
  EXPORT export_static_tf2_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include DESTINATION include)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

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

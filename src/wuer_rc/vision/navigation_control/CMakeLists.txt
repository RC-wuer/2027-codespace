cmake_minimum_required(VERSION 3.8)
project(navigation_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(wuer_config REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(interfaces_vis REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(std_srvs REQUIRED)

add_library(navigation_control_component SHARED
  src/navigation_control.cpp)

target_include_directories(navigation_control_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(navigation_control_component
  wuer_config
  rclcpp
  rclcpp_action
  rclcpp_components
  nav2_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
  interfaces_vis
  std_srvs
  yaml-cpp
)
target_link_libraries(navigation_control_component yaml-cpp)

rclcpp_components_register_nodes(
    navigation_control_component
    "navigation_control::NavigationControl"
)

# Custom executable so we control the executor (MultiThreadedExecutor),
# required because navigate_callback blocks while action callbacks must
# still fire. Plugin registration above remains valid for composition.
add_executable(navigation_control_node src/main.cpp)
target_link_libraries(navigation_control_node navigation_control_component)
ament_target_dependencies(navigation_control_node
  wuer_config
  rclcpp
  rclcpp_action
  nav2_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
  interfaces_vis
)

ament_export_libraries(export_navigation_control_component)

install(TARGETS navigation_control_component navigation_control_node
  EXPORT export_navigation_control_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

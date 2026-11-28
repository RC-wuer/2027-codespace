cmake_minimum_required(VERSION 3.8)
project(light)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(interfaces_vis REQUIRED)

add_library(light_component SHARED src/light.cpp)

target_include_directories(light_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(light_component
  rclcpp
  rclcpp_components
  interfaces_vis
)

rclcpp_components_register_node(
  light_component
  PLUGIN "light::LightNode"
  EXECUTABLE light_node
)

ament_export_libraries(export_light_component)

install(TARGETS light_component light_node
  EXPORT export_light_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include DESTINATION include)

ament_package()

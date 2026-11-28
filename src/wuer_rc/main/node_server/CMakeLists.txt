cmake_minimum_required(VERSION 3.8)
project(node_server)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(wuer_config REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(class_loader REQUIRED)
find_package(interfaces_vis REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(node_server_component SHARED
  src/node_server.cpp)

target_include_directories(node_server_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(node_server_component
  wuer_config
  ament_index_cpp
  rclcpp
  rclcpp_components
  class_loader
  interfaces_vis
  yaml-cpp
)
target_link_libraries(node_server_component yaml-cpp)

rclcpp_components_register_nodes(
    node_server_component
    "node_server::NodeServer"
)

# 自定义 main: MT executor + try/catch 捕获 plugin 抛出的异常
add_executable(node_server_exec src/main.cpp)
target_link_libraries(node_server_exec node_server_component)
ament_target_dependencies(node_server_exec
  wuer_config
    ament_index_cpp rclcpp rclcpp_components class_loader interfaces_vis
)

install(TARGETS node_server_component node_server_exec
  EXPORT export_node_server_component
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

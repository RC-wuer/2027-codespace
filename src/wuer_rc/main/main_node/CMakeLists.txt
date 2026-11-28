cmake_minimum_required(VERSION 3.8)
project(main_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(wuer_config REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(interfaces_vis REQUIRED)

add_library(main_node_component SHARED
  src/main_node.cpp)

target_include_directories(main_node_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(main_node_component
  wuer_config
  rclcpp
  rclcpp_components
  interfaces_vis
)

rclcpp_components_register_node(
    main_node_component
    PLUGIN "main_node::MainNode"
    EXECUTABLE main_node_exec
)

install(TARGETS main_node_component main_node_exec
  EXPORT export_main_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

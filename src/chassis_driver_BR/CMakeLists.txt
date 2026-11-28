cmake_minimum_required(VERSION 3.8)
project(chassis_driver_BR)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

add_executable(chassis_driver_node src/chassis_driver_node.cpp)
target_compile_features(chassis_driver_node PRIVATE cxx_std_17)
ament_target_dependencies(chassis_driver_node
  rclcpp
  geometry_msgs
  std_msgs
  diagnostic_msgs)

install(TARGETS chassis_driver_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tools/frame_probe.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_reply_protocol test/test_reply_protocol.cpp)
  target_include_directories(test_reply_protocol PRIVATE src)
  target_compile_features(test_reply_protocol PRIVATE cxx_std_17)
  add_test(NAME br_reply_protocol COMMAND test_reply_protocol)
endif()

ament_package()

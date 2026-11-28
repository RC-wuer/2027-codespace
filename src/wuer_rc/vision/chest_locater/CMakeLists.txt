cmake_minimum_required(VERSION 3.8)
project(chest_locater)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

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
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)

add_library(chest_locater_component SHARED
  src/chest_locater.cpp)

target_include_directories(chest_locater_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(chest_locater_component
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

target_link_libraries(chest_locater_component
  yaml-cpp
  nlohmann_json::nlohmann_json
)

rclcpp_components_register_node(
    chest_locater_component
    PLUGIN "ChestLocater"
    EXECUTABLE chest_locater_node
)

add_executable(test_preprocess src/test_preprocess.cpp)
ament_target_dependencies(test_preprocess
  wuer_config
  OpenCV
)
target_link_libraries(test_preprocess Threads::Threads)

ament_export_libraries(export_chest_locater_component)

install(TARGETS chest_locater_component test_preprocess
  EXPORT export_chest_locater_component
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

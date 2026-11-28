cmake_minimum_required(VERSION 3.8)
project(mapper_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(wuer_config REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(interfaces_vis REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml-cpp REQUIRED)


add_library(mapper_vision_component SHARED
  src/mapper_vision.cpp)
add_library(mapper_area1_component SHARED
  src/mapper_area1.cpp)
add_library(mapper_area2_component SHARED
  src/mapper_area2.cpp)
add_library(mapper_area3_component SHARED
  src/mapper_area3.cpp)
add_library(mapper_main_component SHARED
  src/mapper_main.cpp)

target_include_directories(mapper_vision_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(mapper_area1_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(mapper_area2_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(mapper_area3_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(mapper_main_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(mapper_vision_component
  wuer_config
  rclcpp
  rclcpp_components
  interfaces_vis
  std_srvs
  yaml-cpp
)
target_link_libraries(mapper_vision_component yaml-cpp)
ament_target_dependencies(mapper_area1_component
  wuer_config
  rclcpp
  rclcpp_components
  interfaces_vis
  yaml-cpp
)
ament_target_dependencies(mapper_area2_component
  wuer_config
  rclcpp
  rclcpp_components
  interfaces_vis
  yaml-cpp
)
ament_target_dependencies(mapper_area3_component
  wuer_config
  rclcpp
  rclcpp_components
  interfaces_vis
  yaml-cpp
)
ament_target_dependencies(mapper_main_component
  wuer_config
  rclcpp
  rclcpp_components
  interfaces_vis
  yaml-cpp
)
target_link_libraries(mapper_main_component yaml-cpp)

rclcpp_components_register_node(
    mapper_vision_component
    PLUGIN "mapper_vision::MapperVision"
    EXECUTABLE mapper_vision_node
)
rclcpp_components_register_node(
    mapper_area1_component
    PLUGIN "mapper_vision::MapperArea1"
    EXECUTABLE mapper_area1_node
)
rclcpp_components_register_node(
    mapper_area2_component
    PLUGIN "mapper_vision::MapperArea2"
    EXECUTABLE mapper_area2_node
)
rclcpp_components_register_node(
    mapper_area3_component
    PLUGIN "mapper_vision::MapperArea3"
    EXECUTABLE mapper_area3_node
)
rclcpp_components_register_node(
    mapper_main_component
    PLUGIN "mapper_vision::MapperMain"
    EXECUTABLE mapper_main_node
)

ament_export_libraries(export_mapper_vision_component)
ament_export_libraries(export_mapper_area1_component)
ament_export_libraries(export_mapper_area2_component)
ament_export_libraries(export_mapper_area3_component)
ament_export_libraries(export_mapper_main_component)


install(TARGETS mapper_vision_component mapper_vision_node
  EXPORT export_mapper_vision_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS mapper_area1_component mapper_area1_node
  EXPORT export_mapper_area1_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS mapper_area2_component mapper_area2_node
  EXPORT export_mapper_area2_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS mapper_area3_component mapper_area3_node
  EXPORT export_mapper_area3_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS mapper_main_component mapper_main_node
  EXPORT export_mapper_main_component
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

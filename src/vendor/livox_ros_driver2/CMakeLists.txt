# Livox ROS Driver2, ROS 2 Humble build. Upstream notices remain in source files.
cmake_minimum_required(VERSION 3.16)
include(cmake/version.cmake)
project(livox_ros_driver2 VERSION ${LIVOX_ROS_DRIVER2_VERSION} LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_definitions(BUILDING_ROS2)
add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-parameter)
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(PCL REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(APR REQUIRED apr-1)
set(LIVOX_SDK_ROOT "$ENV{ROBOCON_ROOT}/deps/livox_sdk2" CACHE PATH "Livox SDK2 installation prefix")
find_library(LIVOX_LIDAR_SDK_LIBRARY NAMES livox_lidar_sdk_shared
  HINTS "${LIVOX_SDK_ROOT}/lib" REQUIRED)
find_path(LIVOX_LIDAR_SDK_INCLUDE_DIR NAMES livox_lidar_api.h
  HINTS "${LIVOX_SDK_ROOT}/include" REQUIRED)
set(LIVOX_INTERFACES livox_interfaces2)
rosidl_generate_interfaces(${LIVOX_INTERFACES}
  "msg/CustomPoint.msg" "msg/CustomMsg.msg"
  DEPENDENCIES builtin_interfaces std_msgs LIBRARY_NAME ${PROJECT_NAME})
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/livox_ros_driver2.cpp src/lddc.cpp src/driver_node.cpp src/lds.cpp src/lds_lidar.cpp
  src/comm/comm.cpp src/comm/ldq.cpp src/comm/semaphore.cpp
  src/comm/lidar_imu_data_queue.cpp src/comm/cache_index.cpp src/comm/pub_handler.cpp
  src/parse_cfg_file/parse_cfg_file.cpp src/parse_cfg_file/parse_livox_lidar_cfg.cpp
  src/call_back/lidar_common_callback.cpp src/call_back/livox_lidar_callback.cpp)
rosidl_get_typesupport_target(cpp_typesupport_target ${LIVOX_INTERFACES} rosidl_typesupport_cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  ${PCL_INCLUDE_DIRS} ${APR_INCLUDE_DIRS} ${LIVOX_LIDAR_SDK_INCLUDE_DIR} 3rdparty src)
target_link_libraries(${PROJECT_NAME} "${cpp_typesupport_target}"
  ${LIVOX_LIDAR_SDK_LIBRARY} ${PCL_LIBRARIES} ${APR_LIBRARIES})
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "livox_ros::DriverNode" EXECUTABLE ${PROJECT_NAME}_node)
ament_auto_package()

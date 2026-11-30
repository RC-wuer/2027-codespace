cmake_minimum_required(VERSION 3.8)
project(rb2027_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LevelState.msg"
  "msg/MissionState.msg"
  "msg/Station.msg"
  "msg/PauseState.msg"
  "srv/SetMission.srv"
  "srv/SetLevel.srv"
  "srv/SetPause.srv"
  "srv/ResetMission.srv"
  "srv/SetFootprint.srv"
  "action/Climb.action"
  "action/Dock.action"
  "action/Manipulate.action"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

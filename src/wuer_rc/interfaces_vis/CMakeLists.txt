cmake_minimum_required(VERSION 3.8)
project(interfaces_vis)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/KfsGeneralCallbackRequest.srv"
  "msg/RGBD.msg"
  "msg/Light.msg"
  "msg/Position.msg"
  "msg/VisControl.msg"
  "msg/StopControl.msg"
  "msg/MapperState.msg"
  "msg/ControlCallback.msg"
  "msg/MapArea1.msg"
  "msg/MapArea2.msg"
  "msg/MapArea3.msg"
  "msg/ToSTM32.msg"
  "msg/FromSTM32.msg"
  "msg/CamInfo.msg"
  "msg/DetailPoints.msg"
  "msg/DetailPointsMSG.msg"
  "msg/NodeState.msg"
  "msg/NodeStateList.msg"
  "msg/Pose2D.msg"
  "msg/WaypointList.msg"
  "srv/SetMap.srv"
  "srv/SetLight.srv"
  "srv/ErrorHandle.srv"
  "srv/PlaceToPoint.srv"
  "srv/NodeServer.srv"
  "srv/StartNav.srv"
  "srv/NavigateWaypoint.srv"
  "srv/ActionDone.srv"
  "srv/SetChannel.srv"
  "srv/SetVisControl.srv"
  "srv/SendControlCallback.srv"
  "srv/SetStopControl.srv"
  "srv/TriggerAction.srv"
  "srv/CancelNav.srv"
  "srv/SkipWaypoint.srv"
  "srv/CalibrateTF.srv"
  DEPENDENCIES sensor_msgs std_msgs
 )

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

# 安装手工常量头文件 (不属于 rosidl 生成的接口)
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

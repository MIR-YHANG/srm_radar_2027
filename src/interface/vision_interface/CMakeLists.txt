cmake_minimum_required(VERSION 3.8)
project(vision_interface)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DetectResult.msg"
  "msg/FlyPoints.msg"
  "msg/MatchInfo.msg"
  "msg/RadarCmd.msg"
  "msg/RadarToSentry.msg"
  "msg/SentryToRadar.msg"
  "msg/RadarWarn.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

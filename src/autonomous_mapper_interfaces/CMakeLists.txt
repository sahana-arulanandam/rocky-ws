cmake_minimum_required(VERSION 3.8)
project(autonomous_mapper_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ExploreMap.action"
  "msg/MissionStatus.msg"
  "msg/RoomInfo.msg"
  "srv/ReviewMap.srv"
  "srv/SaveNamedMap.srv"
  "srv/ListMapFiles.srv"
  "srv/GetMapChunk.srv"
  "srv/ConfirmTransfer.srv"
  DEPENDENCIES std_msgs geometry_msgs action_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()

cmake_minimum_required(VERSION 3.8)
project(offroad_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/EpisodeStatus.msg
  msg/MemberObservation.msg
  msg/Observation.msg
  msg/Person.msg
  msg/PersonArray.msg
  msg/PersonDetection.msg
  msg/PersonDetectionArray.msg
  msg/Plan.msg
  msg/SafetyFilter.msg
  msg/TeamEvent.msg
  DEPENDENCIES geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

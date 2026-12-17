cmake_minimum_required(VERSION 3.8)
project(offroad_control)

# Release unless a build type is given: the controller runs every 0.05 s of a simulation
# that goes about 17 times faster than real time.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(offroad_costmap REQUIRED)
find_package(offroad_lockstep REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_executable(controller_node src/controller_node.cpp)
target_include_directories(controller_node PRIVATE include)
ament_target_dependencies(controller_node
  geometry_msgs lifecycle_msgs nav2_core nav2_costmap_2d nav2_msgs nav2_util nav_msgs
  offroad_costmap offroad_lockstep pluginlib rclcpp rclcpp_lifecycle)

install(TARGETS controller_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_acceleration_limit test/test_acceleration_limit.cpp)
  target_include_directories(test_acceleration_limit PRIVATE include)
endif()

ament_package()

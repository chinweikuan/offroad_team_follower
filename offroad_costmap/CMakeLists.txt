cmake_minimum_required(VERSION 3.8)
project(offroad_costmap)

# Without a build type CMake adds no optimization flags, and the Eigen code here runs
# about 14 times slower: the terrain map then fell behind the simulation (ADR 0013,
# implementation note of 2026-12-08). Release unless a build type is given.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(offroad_lockstep REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

# The cost rules, without ROS, so they can be unit tested.
add_library(terrain_cost src/terrain_cost.cpp)
target_include_directories(terrain_cost PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(terrain_cost PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The Nav2 plugin.
add_library(terrain_costmap_layer SHARED src/terrain_costmap_layer.cpp)
target_link_libraries(terrain_costmap_layer terrain_cost)
ament_target_dependencies(terrain_costmap_layer
  grid_map_core grid_map_msgs grid_map_ros nav2_costmap_2d pluginlib rclcpp)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

# The observation's costmap in lockstep (ADR 0024), ticked by the coordinator.
add_executable(observation_costmap_node src/observation_costmap_node.cpp)
target_include_directories(observation_costmap_node PRIVATE include)
ament_target_dependencies(observation_costmap_node
  nav2_costmap_2d nav2_msgs offroad_lockstep rclcpp)

install(TARGETS terrain_cost terrain_costmap_layer
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS observation_costmap_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_terrain_cost test/test_terrain_cost.cpp)
  target_link_libraries(test_terrain_cost terrain_cost)
  # The plugin inside a Nav2 costmap, fed a terrain map with known cells.
  add_launch_test(test/test_costmap_layer.launch.py TIMEOUT 120)
endif()

ament_export_include_directories(include)
ament_export_dependencies(nav2_costmap_2d)
ament_package()

cmake_minimum_required(VERSION 3.8)
project(offroad_terrain)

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
find_package(Eigen3 REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(offroad_lockstep REQUIRED)
find_package(offroad_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)

# The computation, without ROS, so it can be unit tested.
add_library(terrain_mapper
  src/terrain_mapper.cpp src/slope_step.cpp src/obstacle_classifier.cpp)
target_include_directories(terrain_mapper PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(terrain_mapper grid_map_core Eigen3)

# The teacher's map from the DEM (ADR 0018), also without ROS.
add_library(dem_terrain_map src/dem_terrain_map.cpp src/npy.cpp)
target_link_libraries(dem_terrain_map terrain_mapper)

add_executable(terrain_map_node src/terrain_map_node.cpp)
target_link_libraries(terrain_map_node terrain_mapper)
ament_target_dependencies(terrain_map_node
  grid_map_msgs grid_map_ros offroad_lockstep rclcpp sensor_msgs tf2_eigen tf2_ros)

add_executable(teacher_terrain_map_node src/teacher_terrain_map_node.cpp)
target_link_libraries(teacher_terrain_map_node dem_terrain_map)
ament_target_dependencies(teacher_terrain_map_node
  grid_map_msgs grid_map_ros offroad_lockstep offroad_msgs rclcpp tf2_ros)

install(TARGETS terrain_mapper dem_terrain_map LIBRARY DESTINATION lib ARCHIVE DESTINATION lib)
install(TARGETS terrain_map_node teacher_terrain_map_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_terrain_mapper test/test_terrain_mapper.cpp)
  target_link_libraries(test_terrain_mapper terrain_mapper)
  ament_add_gtest(test_slope_step test/test_slope_step.cpp)
  target_link_libraries(test_slope_step terrain_mapper)
  ament_add_gtest(test_obstacle_classifier test/test_obstacle_classifier.cpp)
  target_link_libraries(test_obstacle_classifier terrain_mapper)
  ament_add_gtest(test_dem_terrain_map test/test_dem_terrain_map.cpp)
  target_link_libraries(test_dem_terrain_map dem_terrain_map)
  ament_add_gtest(test_npy test/test_npy.cpp)
  target_link_libraries(test_npy dem_terrain_map)
  ament_add_pytest_test(test_teacher_config test/test_teacher_config.py)
  # On the real terrain, the map's elevation must match the DEM it was made from.
  add_launch_test(test/test_terrain_accuracy.launch.py TIMEOUT 300)
  # A person in front of the robot is an obstacle, not terrain (known issue #4).
  add_launch_test(test/test_person_obstacle.launch.py TIMEOUT 300)
  # The teacher's map is the DEM and agrees with the map from point clouds (ADR 0018).
  add_launch_test(test/test_teacher_terrain_map.launch.py TIMEOUT 300)
endif()

ament_package()

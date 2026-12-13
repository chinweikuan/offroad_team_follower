cmake_minimum_required(VERSION 3.8)
project(offroad_description)

# Release unless a build type is given: SwerveDrive runs every simulation step.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)

# The stand-in's four-wheel steering (ADR 0020), a Gazebo system plugin.
add_library(offroad_swerve_drive SHARED src/swerve_drive.cpp)
target_include_directories(offroad_swerve_drive PRIVATE include)
target_link_libraries(offroad_swerve_drive
  gz-sim::gz-sim gz-plugin::register gz-transport::core gz-msgs::core)
install(TARGETS offroad_swerve_drive LIBRARY DESTINATION lib)
# Gazebo finds the plugin through GZ_SIM_SYSTEM_PLUGIN_PATH, set when the workspace is
# sourced.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

install(DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # This package's own tests run before its environment hook is sourced: Gazebo is told
  # where SwerveDrive is.
  set(plugin_path "GZ_SIM_SYSTEM_PLUGIN_PATH=${CMAKE_INSTALL_PREFIX}/lib")
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_swerve_kinematics test/test_swerve_kinematics.cpp)
  target_include_directories(test_swerve_kinematics PRIVATE include)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # Expands the xacro files and checks the geometry, without a simulator.
  ament_add_pytest_test(test_urdf test/test_urdf.py)
  # Spawns the robot in Gazebo and checks sensors, frames and driving.
  add_launch_test(test/test_sim.launch.py TIMEOUT 300 ENV ${plugin_path})
  # The robot must hold still on a 40 degree slope facing up, down and across it.
  add_launch_test(test/test_slope.launch.py TIMEOUT 300 ENV ${plugin_path})
  # The robot must turn as commanded across a 20 degree slope (ADR 0020).
  add_launch_test(test/test_turn_on_slope.launch.py TIMEOUT 300 ENV ${plugin_path})
endif()

ament_package()

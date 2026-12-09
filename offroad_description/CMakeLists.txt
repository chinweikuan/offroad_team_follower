cmake_minimum_required(VERSION 3.8)
project(offroad_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # Expands the xacro files and checks the geometry, without a simulator.
  ament_add_pytest_test(test_urdf test/test_urdf.py)
  # Spawns the robot in Gazebo and checks sensors, frames and driving.
  add_launch_test(test/test_sim.launch.py TIMEOUT 300)
  # The robot must hold still on a 40 degree slope facing up, down and across it.
  add_launch_test(test/test_slope.launch.py TIMEOUT 300)
endif()

ament_package()

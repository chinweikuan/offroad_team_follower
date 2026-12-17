cmake_minimum_required(VERSION 3.8)
project(offroad_lockstep)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# The C++ participant is header-only.
install(DIRECTORY include/ DESTINATION include)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/coordinator DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_schedule test/test_schedule.py)
  ament_add_pytest_test(test_participant test/test_participant.py TIMEOUT 120)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  ament_add_gtest(test_participant_cpp test/test_participant.cpp TIMEOUT 120)
  target_include_directories(test_participant_cpp PRIVATE include)
  ament_target_dependencies(test_participant_cpp rclcpp rosgraph_msgs std_msgs)
endif()

ament_export_include_directories(include)
ament_export_dependencies(rclcpp std_msgs)
ament_package()

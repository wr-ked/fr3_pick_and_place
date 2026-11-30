cmake_minimum_required(VERSION 3.8)
project(fr3_pick_and_place)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(franka_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(pick_and_place_node src/pick_and_place_node.cpp)
ament_target_dependencies(
  pick_and_place_node
  franka_msgs
  moveit_ros_planning_interface
  rclcpp
  rclcpp_action
  std_srvs
)

install(TARGETS pick_and_place_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/simulation_setup.py
  scripts/simulated_gripper.py
  scripts/myofranka_receptor_fr3.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

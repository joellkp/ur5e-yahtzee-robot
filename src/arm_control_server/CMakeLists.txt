cmake_minimum_required(VERSION 3.8)
project(arm_control_server)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(arm_control_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(joint_trajectory_controller REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(ur_msgs REQUIRED)

add_executable(arm_control_action_server
  src/main.cpp
  src/arm_control_server.cpp
  src/robot_motion.cpp
  src/dice_operations.cpp)
target_include_directories(arm_control_action_server PRIVATE include)
target_compile_features(arm_control_action_server PRIVATE cxx_std_17)
ament_target_dependencies(arm_control_action_server arm_control_interface geometry_msgs
  joint_trajectory_controller trajectory_msgs moveit_core moveit_msgs moveit_ros_planning_interface rcl_interfaces
  rclcpp rclcpp_action shape_msgs urdf ur_msgs)
target_link_libraries(arm_control_action_server Eigen3::Eigen)
install(TARGETS arm_control_action_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
ament_package()

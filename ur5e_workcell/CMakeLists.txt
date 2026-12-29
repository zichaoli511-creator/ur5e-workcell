cmake_minimum_required(VERSION 3.16)
project(ur5e_workcell)

find_package(ament_cmake REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(shape_msgs REQUIRED)

add_executable(run_cycle src/run_cycle.cpp)
target_compile_features(run_cycle PRIVATE cxx_std_17)
ament_target_dependencies(run_cycle
  controller_manager_msgs geometry_msgs moveit_ros_planning_interface moveit_msgs rclcpp shape_msgs)

install(TARGETS run_cycle DESTINATION lib/${PROJECT_NAME})
ament_package()

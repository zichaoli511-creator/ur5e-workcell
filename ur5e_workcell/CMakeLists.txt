cmake_minimum_required(VERSION 3.8)
project(ur5e_workcell)

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(shape_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "action/RunWorkcell.action")

add_executable(run_cycle src/run_cycle.cpp src/workcell_action.cpp)
target_compile_features(run_cycle PRIVATE cxx_std_17)
ament_target_dependencies(run_cycle
  control_msgs controller_manager_msgs geometry_msgs moveit_ros_planning_interface
  moveit_msgs rclcpp rclcpp_action shape_msgs)
rosidl_get_typesupport_target(action_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(run_cycle "${action_typesupport}")

install(TARGETS run_cycle DESTINATION lib/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()

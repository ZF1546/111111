cmake_minimum_required(VERSION 3.8)
project(art7by_arm_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/JointSpacePlan.srv"
  "srv/CartesianSpacePlan.srv"
  DEPENDENCIES trajectory_msgs geometry_msgs
)

add_executable(planning_interface_node
  src/planning_interface_node.cpp
)

target_include_directories(planning_interface_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(planning_interface_node
  rclcpp
  rclcpp_action
  sensor_msgs
  trajectory_msgs
  control_msgs
  moveit_ros_planning_interface
  moveit_core
  tf2
  tf2_geometry_msgs
  geometry_msgs
)

rosidl_target_interfaces(planning_interface_node
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

install(TARGETS planning_interface_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(FILES
  srv/JointSpacePlan.srv
  srv/CartesianSpacePlan.srv
  DESTINATION share/${PROJECT_NAME}/srv
)

ament_package()

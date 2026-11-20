cmake_minimum_required(VERSION 3.16)
project(ts_manipulation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ts_interfaces REQUIRED)

add_executable(manipulate_object_server src/manipulate_object_server.cpp)
ament_target_dependencies(manipulate_object_server
  rclcpp rclcpp_action moveit_ros_planning_interface control_msgs geometry_msgs std_msgs tf2 tf2_geometry_msgs
  ts_interfaces)

install(TARGETS manipulate_object_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()

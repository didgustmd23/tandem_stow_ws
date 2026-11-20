cmake_minimum_required(VERSION 3.16)
project(ts_docking)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ts_interfaces REQUIRED)

add_executable(precision_dock_server src/precision_dock_server.cpp)
ament_target_dependencies(precision_dock_server
  rclcpp rclcpp_action geometry_msgs sensor_msgs tf2 tf2_ros tf2_geometry_msgs ts_interfaces)

install(TARGETS precision_dock_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
